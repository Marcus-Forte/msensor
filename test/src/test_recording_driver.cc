#include "msensor/file/file.hh"
#include "msensor/recorder/recording_camera.hh"
#include "msensor/recorder/recording_driver.hh"
#include "msensor/recorder/scan_recorder.hh"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <thread>
#include <unistd.h>
#include <variant>
#include <vector>

using namespace std::chrono_literals;

namespace {

using Entry = std::variant<msensor::Scan3DI, msensor::IMUData>;

msensor::Scan3DI makeScan(uint32_t seq, size_t points) {
  msensor::Scan3DI scan;
  scan.header = {5'000'000ULL * seq + 1, seq};
  for (size_t i = 0; i < points; ++i) {
    const float f = static_cast<float>(seq) + static_cast<float>(i) * 0.001F;
    scan.points.push_back({f, -f, 2 * f, static_cast<float>(i % 200)});
  }
  return scan;
}

msensor::IMUData makeImu(uint32_t seq) {
  const float f = static_cast<float>(seq);
  return msensor::IMUData{
      {1'000'000ULL * seq + 2, seq}, f, f + 1, f + 2, -f, -f - 1, -f - 2};
}

/// A recording on disk, written through ScanRecorder, plus what it holds.
struct RecordingFixture {
  std::filesystem::path path;
  std::vector<Entry> entries;

  explicit RecordingFixture(const std::string &name) {
    path = std::filesystem::temp_directory_path() /
           ("msensor_driver_" + std::to_string(::getpid()) + "_" + name +
            ".pbscan");
    msensor::ScanRecorder recorder(std::make_shared<msensor::File>());
    recorder.start(path.string());
    uint32_t scan_seq = 0;
    for (uint32_t i = 0; i < 40; ++i) {
      if (i % 4 == 0) {
        auto scan = makeScan(scan_seq++, 300 + i);
        recorder.record(scan);
        entries.emplace_back(std::move(scan));
      }
      auto imu = makeImu(i);
      recorder.record(imu);
      entries.emplace_back(imu);
    }
  }
  ~RecordingFixture() { std::filesystem::remove(path); }
};

bool same(const Entry &a, const Entry &b) {
  if (a.index() != b.index()) {
    return false;
  }
  if (const auto *sa = std::get_if<msensor::Scan3DI>(&a)) {
    const auto &sb = std::get<msensor::Scan3DI>(b);
    return sa->header.timestamp == sb.header.timestamp &&
           sa->header.sequence_number == sb.header.sequence_number &&
           sa->points.size() == sb.points.size() &&
           (sa->points.empty() ||
            std::memcmp(sa->points.data(), sb.points.data(),
                        sa->points.size() * sizeof(msensor::Point3I)) == 0);
  }
  const auto &ia = std::get<msensor::IMUData>(a);
  const auto &ib = std::get<msensor::IMUData>(b);
  return ia.header.timestamp == ib.header.timestamp &&
         ia.header.sequence_number == ib.header.sequence_number &&
         std::memcmp(&ia.ax, &ib.ax, 6 * sizeof(float)) == 0;
}

/// Collects everything a driver emits, in emission order.
struct Sink {
  std::mutex m;
  std::condition_variable cv;
  std::vector<Entry> received;

  void attach(msensor::RecordingSensorDriver &driver) {
    driver.setScanCallback([this](msensor::Scan3DI scan) {
      std::lock_guard lock(m);
      received.emplace_back(std::move(scan));
      cv.notify_all();
    });
    driver.setImuCallback([this](msensor::IMUData imu) {
      std::lock_guard lock(m);
      received.emplace_back(imu);
      cv.notify_all();
    });
  }

  bool waitFor(size_t count, std::chrono::milliseconds timeout = 5s) {
    std::unique_lock lock(m);
    return cv.wait_for(lock, timeout, [&] { return received.size() >= count; });
  }
};

} // namespace

TEST(RecordingSensorDriver, UnpacedPlaybackEmitsEveryEntryInOrder) {
  RecordingFixture recording("in_order");
  msensor::RecordingSensorDriver driver(recording.path, 0.0);
  Sink sink;
  sink.attach(driver);
  driver.startSampling();
  ASSERT_TRUE(sink.waitFor(recording.entries.size()));
  for (int i = 0; i < 200 && !driver.isFinished(); ++i) {
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_TRUE(driver.isFinished());
  driver.stopSampling();

  std::lock_guard lock(sink.m);
  ASSERT_EQ(sink.received.size(), recording.entries.size());
  for (size_t i = 0; i < recording.entries.size(); ++i) {
    EXPECT_TRUE(same(sink.received[i], recording.entries[i])) << "entry " << i;
  }
}

TEST(RecordingSensorDriver, ResetReplaysFromTheStart) {
  RecordingFixture recording("reset");
  msensor::RecordingSensorDriver driver(recording.path, 0.0);
  Sink sink;
  sink.attach(driver);
  driver.startSampling();
  const size_t n = recording.entries.size();
  ASSERT_TRUE(sink.waitFor(n));
  for (int i = 0; i < 200 && !driver.isFinished(); ++i) {
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_TRUE(driver.isFinished());

  driver.requestReset(); // finished playback pauses; reset rewinds
  driver.setPaused(false);
  ASSERT_TRUE(sink.waitFor(2 * n));
  driver.stopSampling();
  std::lock_guard lock(sink.m);
  for (size_t i = 0; i < n; ++i) {
    EXPECT_TRUE(same(sink.received[n + i], recording.entries[i])) << i;
  }
}

// Clearing a callback must wait for an invocation that is already running:
// the gRPC reactor deletes itself right after clearing its callback.
TEST(RecordingSensorDriver, ClearingCallbackWaitsForRunningCallback) {
  RecordingFixture recording("clear");
  msensor::RecordingSensorDriver driver(recording.path, 0.0);
  std::atomic<bool> in_callback{false};
  std::atomic<bool> callback_done{false};
  std::atomic<int> calls{0};
  driver.setScanCallback([&](msensor::Scan3DI) {
    if (calls.fetch_add(1) == 0) {
      in_callback.store(true);
      std::this_thread::sleep_for(100ms);
      callback_done.store(true);
    }
  });
  driver.startSampling();
  while (!in_callback.load()) {
    std::this_thread::yield();
  }
  driver.setScanCallback({});
  EXPECT_TRUE(callback_done.load());
  const int calls_after_clear = calls.load();
  for (int i = 0; i < 200 && !driver.isFinished(); ++i) {
    std::this_thread::sleep_for(5ms);
  }
  driver.stopSampling();
  EXPECT_EQ(calls.load(), calls_after_clear);
}

TEST(RecordingSensorDriver, RejectsNegativeSpeed) {
  RecordingFixture recording("speed");
  EXPECT_THROW(msensor::RecordingSensorDriver(recording.path, -1.0),
               std::invalid_argument);
}

namespace {

sensors::CameraStreamReply makeFrame(uint64_t stamp_ns, uint32_t seq) {
  sensors::CameraStreamReply frame;
  frame.mutable_header()->set_timestamp(stamp_ns);
  frame.mutable_header()->set_sequence_number(seq);
  frame.set_width(4);
  frame.set_height(4);
  frame.set_encoding(sensors::CameraEncoding::MJPEG);
  frame.set_image_data("jpeg bytes " + std::to_string(seq));
  return frame;
}

msensor::IMUData imuAt(uint64_t stamp_ns, uint32_t seq) {
  auto imu = makeImu(seq);
  imu.header.timestamp = stamp_ns;
  return imu;
}

struct TempRecording {
  std::filesystem::path path;
  msensor::ScanRecorder recorder{std::make_shared<msensor::File>()};
  explicit TempRecording(const std::string &name)
      : path(std::filesystem::temp_directory_path() /
             ("msensor_driver_" + std::to_string(::getpid()) + "_" + name +
              ".pbscan")) {
    recorder.start(path.string());
  }
  ~TempRecording() { std::filesystem::remove(path); }
};

/// What was emitted: "imu"/"cam", the sequence number and when.
struct Trace {
  struct Item {
    bool camera;
    uint32_t seq;
    uint64_t stamp;
    std::string bytes;
    std::chrono::steady_clock::time_point at;
  };
  std::mutex m;
  std::condition_variable cv;
  std::vector<Item> items;

  void add(Item item) {
    item.at = std::chrono::steady_clock::now();
    std::lock_guard lock(m);
    items.push_back(std::move(item));
    cv.notify_all();
  }
  void attach(msensor::RecordingSensorDriver &driver) {
    driver.setImuCallback([this](msensor::IMUData imu) {
      add({false, imu.header.sequence_number, imu.header.timestamp, {}, {}});
    });
    driver.setRecordedFrameCallback([this](sensors::CameraStreamReply frame) {
      add({true,
           frame.header().sequence_number(),
           frame.header().timestamp(),
           frame.image_data(),
           {}});
    });
  }
  bool waitFor(size_t count, std::chrono::milliseconds limit = 5s) {
    std::unique_lock lock(m);
    return cv.wait_for(lock, limit, [&] { return items.size() >= count; });
  }
  std::chrono::milliseconds between(size_t a, size_t b) {
    std::lock_guard lock(m);
    return std::chrono::duration_cast<std::chrono::milliseconds>(items[b].at -
                                                                 items[a].at);
  }
};

} // namespace

TEST(RecordingSensorDriver, CameraFramesArePacedWithTheRestAndUnchanged) {
  TempRecording recording("camera");
  constexpr uint64_t kBase = 1'000'000'000'000ULL;
  recording.recorder.record(imuAt(kBase, 0));
  recording.recorder.record(makeFrame(kBase + 150'000'000, 7));
  recording.recorder.record(imuAt(kBase + 300'000'000, 1));

  msensor::RecordingSensorDriver driver(recording.path, 1.0);
  EXPECT_TRUE(driver.hasCameraFrames());
  Trace trace;
  trace.attach(driver);
  driver.startSampling();
  ASSERT_TRUE(trace.waitFor(3));
  driver.stopSampling();

  EXPECT_FALSE(trace.items[0].camera);
  EXPECT_TRUE(trace.items[1].camera);
  EXPECT_FALSE(trace.items[2].camera);
  EXPECT_EQ(trace.items[1].seq, 7U);
  EXPECT_EQ(trace.items[1].stamp, kBase + 150'000'000);
  EXPECT_EQ(trace.items[1].bytes, "jpeg bytes 7");
  EXPECT_GE(trace.between(0, 1), 140ms);
  EXPECT_GE(trace.between(0, 2), 290ms);
}

// The camera is stamped by the sensor host's clock, which need not be the
// LiDAR's: such a frame must neither stall the playback nor move its clock.
TEST(RecordingSensorDriver, CameraFramesOnAnotherClockDoNotStallPlayback) {
  for (const bool camera_ahead : {true, false}) {
    TempRecording recording(camera_ahead ? "ahead" : "behind");
    constexpr uint64_t kSensor = 1'000'000'000'000ULL;
    const uint64_t camera =
        camera_ahead ? kSensor + 3'600'000'000'000ULL : 5'000'000ULL;
    recording.recorder.record(makeFrame(camera, 0)); // before any origin
    recording.recorder.record(imuAt(kSensor, 0));
    recording.recorder.record(makeFrame(camera + 1, 1));
    recording.recorder.record(imuAt(kSensor + 100'000'000, 1));

    msensor::RecordingSensorDriver driver(recording.path, 1.0);
    Trace trace;
    trace.attach(driver);
    driver.startSampling();
    ASSERT_TRUE(trace.waitFor(4, 3s)) << camera_ahead;
    driver.stopSampling();
    EXPECT_TRUE(trace.items[0].camera);
    EXPECT_TRUE(trace.items[2].camera);
    EXPECT_EQ(trace.items[2].stamp, camera + 1);
    EXPECT_GE(trace.between(1, 3), 90ms) << camera_ahead; // still paced
  }
}

namespace {
constexpr uint64_t kMs = 1'000'000ULL;

/// Plays a recording at 1x and returns when `count` items have arrived.
void playAll(const std::filesystem::path &path, Trace &trace, size_t count) {
  msensor::RecordingSensorDriver driver(path, 1.0);
  trace.attach(driver);
  driver.startSampling();
  EXPECT_TRUE(trace.waitFor(count, 10s));
  driver.stopSampling();
}
} // namespace

// A small offset is the hard case, because the frame's stamp looks plausible.
// The IMU must keep its own pace all the same.
TEST(RecordingSensorDriver, ACameraClockSlightlyAheadDoesNotDelayTheImu) {
  for (const uint64_t ahead_ms : {40ULL, 600ULL}) {
    TempRecording recording("slightly_ahead_" + std::to_string(ahead_ms));
    constexpr uint64_t kSensor = 1'000'000'000'000ULL;
    uint32_t frames = 0;
    for (uint32_t i = 0; i <= 30; ++i) {
      recording.recorder.record(imuAt(kSensor + i * 10 * kMs, i));
      if (i % 5 == 0) {
        recording.recorder.record(
            makeFrame(kSensor + (i * 10 + ahead_ms) * kMs, frames++));
      }
    }
    Trace trace;
    playAll(recording.path, trace, 31 + frames);
    // The last IMU sample is due after 300 ms; were the frames waited for, it
    // would come ahead_ms later.
    const auto took = trace.between(0, trace.items.size() - 2);
    EXPECT_FALSE(trace.items[trace.items.size() - 2].camera);
    EXPECT_GE(took, 290ms) << ahead_ms;
    EXPECT_LT(took, 600ms) << ahead_ms;
  }
}

// The LiDAR starts after the camera: the frames before it are not a burst.
TEST(RecordingSensorDriver, FramesBeforeTheFirstSensorEntryArePaced) {
  constexpr uint64_t kSensor = 1'000'000'000'000ULL;
  // The same clock, and a camera far behind and far ahead of the LiDAR's.
  for (const uint64_t camera :
       {kSensor - 330 * kMs, uint64_t{5} * kMs, kSensor + 3'600'000 * kMs}) {
    TempRecording recording("leading");
    for (uint32_t i = 0; i < 4; ++i) {
      recording.recorder.record(makeFrame(camera + i * 100 * kMs, i));
    }
    recording.recorder.record(imuAt(kSensor, 0));
    recording.recorder.record(makeFrame(camera + 400 * kMs, 4));
    recording.recorder.record(imuAt(kSensor + 200 * kMs, 1));

    Trace trace;
    playAll(recording.path, trace, 7);
    for (size_t i = 0; i < 4; ++i) {
      EXPECT_TRUE(trace.items[i].camera);
    }
    EXPECT_GE(trace.between(0, 3), 290ms) << camera;
    EXPECT_GE(trace.between(3, 5), 90ms) << camera;  // the frames' own pace
    EXPECT_GE(trace.between(4, 6), 190ms) << camera; // and the IMU's
    EXPECT_LT(trace.between(0, 6), 2s) << camera;
  }
}

// The LiDAR and IMU stop for a while, or for good: the camera goes on.
TEST(RecordingSensorDriver, FramesInAndAfterASensorPauseArePaced) {
  constexpr uint64_t kSensor = 1'000'000'000'000ULL;
  for (const uint64_t camera : {kSensor, kSensor + 3'600'000 * kMs}) {
    TempRecording recording("pause");
    recording.recorder.record(imuAt(kSensor, 0));
    for (uint32_t i = 0; i < 4; ++i) { // more than 1 s after the IMU sample
      recording.recorder.record(makeFrame(camera + (1100 + i * 100) * kMs, i));
    }
    recording.recorder.record(imuAt(kSensor + 1500 * kMs, 1));
    for (uint32_t i = 4; i < 7; ++i) {
      recording.recorder.record(makeFrame(camera + (1100 + i * 100) * kMs, i));
    }
    Trace trace;
    playAll(recording.path, trace, 9);
    EXPECT_GE(trace.between(1, 4), 290ms) << camera;
    EXPECT_FALSE(trace.items[5].camera);
    EXPECT_GE(trace.between(0, 5), 1490ms) << camera;
    EXPECT_LT(trace.between(0, 5), 3s) << camera;
    EXPECT_GE(trace.between(6, 8), 190ms) << camera;
  }
}

TEST(RecordingSensorDriver, ARecordingOfFramesOnlyIsPacedByThem) {
  TempRecording recording("frames_only");
  recording.recorder.record(makeFrame(1'000'000'000, 0));
  recording.recorder.record(makeFrame(1'200'000'000, 1));
  msensor::RecordingSensorDriver driver(recording.path, 1.0);
  Trace trace;
  trace.attach(driver);
  driver.startSampling();
  ASSERT_TRUE(trace.waitFor(2));
  driver.stopSampling();
  EXPECT_GE(trace.between(0, 1), 190ms);
}

TEST(RecordingSensorDriver, AnEntryOfAnUnknownKindIsSkipped) {
  TempRecording recording("unknown");
  recording.recorder.record(imuAt(1'000, 0));
  {
    // Field 9 of RecordingEntry, which this build does not have.
    std::ofstream out(recording.path, std::ios::binary | std::ios::app);
    const std::uint64_t size = 5;
    out.write(reinterpret_cast<const char *>(&size), sizeof(size));
    out.write("\x4a\x03"
              "abc",
              5);
  }
  recording.recorder.stop();

  msensor::RecordingSensorDriver driver(recording.path, 0.0);
  EXPECT_FALSE(driver.hasCameraFrames());
  Trace trace;
  trace.attach(driver);
  driver.startSampling();
  for (int i = 0; i < 500 && !driver.isFinished(); ++i) {
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_TRUE(driver.isFinished());
  driver.stopSampling();
  ASSERT_EQ(trace.items.size(), 1U);
}

TEST(RecordingCamera, DeliversTheRecordedBytesAsJpegFrames) {
  TempRecording recording("adapter");
  recording.recorder.record(makeFrame(55, 3));
  auto raw = makeFrame(56, 4);
  raw.set_encoding(sensors::CameraEncoding::RGB8); // not ours: skipped
  recording.recorder.record(raw);
  recording.recorder.record(makeFrame(57, 5));

  auto driver =
      std::make_shared<msensor::RecordingSensorDriver>(recording.path, 0.0);
  msensor::RecordingCamera camera(driver);
  std::vector<msensor::CameraFrame> frames;
  camera.setFrameCallback(
      [&](msensor::CameraFrame frame) { frames.push_back(std::move(frame)); });
  driver->startSampling();
  for (int i = 0; i < 500 && !driver->isFinished(); ++i) {
    std::this_thread::sleep_for(5ms);
  }
  driver->stopSampling();

  ASSERT_EQ(frames.size(), 2U);
  EXPECT_EQ(frames[0].header.timestamp, 55U);
  EXPECT_EQ(frames[0].header.sequence_number, 3U);
  EXPECT_EQ(std::string(frames[0].jpeg.begin(), frames[0].jpeg.end()),
            "jpeg bytes 3");
  EXPECT_EQ(frames[1].header.sequence_number, 5U);
}

namespace {
msensor::WheelOdometry odometryAt(uint64_t stamp_ns, uint32_t seq) {
  const double d = 0.1 * seq + 1.0 / 3.0; // not representable as a float
  return {{stamp_ns, seq}, d, -d, 7 * d, 0.1F * seq, -0.3F, 0.7F};
}

std::string rawValues(const msensor::WheelOdometry &o) {
  std::string bytes(reinterpret_cast<const char *>(&o.x), 3 * sizeof(double));
  return bytes.append(reinterpret_cast<const char *>(&o.vx),
                      3 * sizeof(float));
}

/// Attaches `trace` to the wheel odometry; an item carries the raw values.
void traceOdometry(msensor::RecordingSensorDriver &driver, Trace &trace) {
  driver.setWheelOdometryCallback([&trace](msensor::WheelOdometry o) {
    trace.add({false, o.header.sequence_number, o.header.timestamp,
               rawValues(o), {}});
  });
}
} // namespace

TEST(RecordingSensorDriver, WheelOdometryComesBackUnchangedAndInOrder) {
  TempRecording recording("odometry");
  constexpr uint32_t kCount = 50;
  for (uint32_t i = 0; i < kCount; ++i) {
    recording.recorder.record(imuAt(1000 + 10 * i, i));
    // Stamped before the IMU sample that precedes it, as arrival order allows.
    recording.recorder.record(odometryAt(995 + 10 * i, 100 + i));
  }
  msensor::RecordingSensorDriver driver(recording.path, 0.0);
  EXPECT_TRUE(driver.hasWheelOdometry());
  EXPECT_FALSE(driver.hasCameraFrames());
  Trace trace;
  trace.attach(driver);
  traceOdometry(driver, trace);
  driver.startSampling();
  ASSERT_TRUE(trace.waitFor(2 * kCount));
  driver.stopSampling();

  ASSERT_EQ(trace.items.size(), 2 * kCount);
  for (uint32_t i = 0; i < kCount; ++i) {
    EXPECT_EQ(trace.items[2 * i].seq, i);
    const auto expected = odometryAt(995 + 10 * i, 100 + i);
    const auto &got = trace.items[2 * i + 1];
    EXPECT_EQ(got.seq, expected.header.sequence_number);
    EXPECT_EQ(got.stamp, expected.header.timestamp);
    EXPECT_EQ(got.bytes, rawValues(expected));
  }
}

// Wheel odometry is on the pacing clock, like the IMU, and the camera's clock
// must not delay it.
TEST(RecordingSensorDriver, WheelOdometryIsPacedLikeTheImu) {
  TempRecording recording("odometry_pace");
  constexpr uint64_t kSensor = 1'000'000'000'000ULL;
  constexpr uint64_t kCamera = kSensor + 3'600'000 * kMs;
  recording.recorder.record(makeFrame(kCamera, 0));
  recording.recorder.record(odometryAt(kSensor, 0));
  recording.recorder.record(makeFrame(kCamera + 1, 1));
  recording.recorder.record(odometryAt(kSensor + 200 * kMs, 1));
  recording.recorder.record(imuAt(kSensor + 300 * kMs, 2));

  msensor::RecordingSensorDriver driver(recording.path, 1.0);
  Trace trace;
  trace.attach(driver);
  traceOdometry(driver, trace);
  driver.startSampling();
  ASSERT_TRUE(trace.waitFor(5, 5s));
  driver.stopSampling();
  EXPECT_GE(trace.between(1, 3), 190ms);
  EXPECT_GE(trace.between(1, 4), 290ms);
  EXPECT_LT(trace.between(0, 4), 2s);
}

TEST(RecordingSensorDriver, ARecordingWithoutWheelOdometryPlaysAsBefore) {
  RecordingFixture recording("no_odometry");
  msensor::RecordingSensorDriver driver(recording.path, 0.0);
  EXPECT_FALSE(driver.hasWheelOdometry());
  std::atomic<int> odometry{0};
  driver.setWheelOdometryCallback([&](msensor::WheelOdometry) { ++odometry; });
  Sink sink;
  sink.attach(driver);
  driver.startSampling();
  EXPECT_TRUE(sink.waitFor(recording.entries.size()));
  driver.stopSampling();
  EXPECT_EQ(sink.received.size(), recording.entries.size());
  EXPECT_EQ(odometry, 0);
}
