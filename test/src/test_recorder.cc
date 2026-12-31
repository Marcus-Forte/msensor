#include "IFileMock.hh"
#include "msensor/conversions/camera_conversions.hh"
#include "msensor/conversions/lidar_imu_conversions.hh"
#include "msensor/file/file.hh"
#include "msensor/log/log.hh"
#include "msensor/recorder/scan_player.hh"
#include "msensor/recorder/scan_recorder.hh"
#include "recording.pb.h"
#include <gtest/gtest.h>

#include <chrono>
#include <condition_variable>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <future>
#include <mutex>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

using namespace testing;
using namespace msensor;

class TestRecorder : public ::testing::Test {
public:
  void SetUp() override {
    file_mock_ = std::make_shared<testing::StrictMock<IFileMock>>();
    recorder_ = std::make_shared<ScanRecorder>(file_mock_);
  }

protected:
  /// What one recording asks of the file besides its writes.
  void expectRecording() {
    EXPECT_CALL(*file_mock_, open(testing::_));
    EXPECT_CALL(*file_mock_, sync()).Times(AtLeast(1));
    EXPECT_CALL(*file_mock_, close());
  }

  std::shared_ptr<testing::StrictMock<IFileMock>> file_mock_;
  std::shared_ptr<ScanRecorder> recorder_; // destroyed before the mock
};

TEST_F(TestRecorder, start) {
  expectRecording();

  recorder_->start();
}

namespace {
/// The entry is a native-endian uint64 byte count, then that many bytes, all in
/// one write.
void expectFramedEntry(const std::vector<std::string> &writes,
                       size_t payload_size) {
  ASSERT_EQ(writes.size(), 1U);
  ASSERT_EQ(writes[0].size(), sizeof(uint64_t) + payload_size);
  uint64_t prefix;
  std::memcpy(&prefix, writes[0].data(), sizeof(prefix));
  EXPECT_EQ(prefix, payload_size);
}

void captureWrites(IFileMock &mock, std::vector<std::string> &out) {
  EXPECT_CALL(mock, write(_, _))
      .WillRepeatedly([&out](const char *data, size_t size) {
        out.emplace_back(data, size);
      });
}
} // namespace

TEST_F(TestRecorder, record_scan) {
  expectRecording();
  std::vector<std::string> writes;
  captureWrites(*file_mock_, writes);
  auto scan = Scan3DI{};
  // Add points. Zeros may not be serialized.
  scan.points.emplace_back(1, 2, 3);
  scan.points.emplace_back(1, 2, 3);
  scan.header.timestamp = 10;

  recorder_->start();
  recorder_->record(scan);
  recorder_->stop();

  expectFramedEntry(writes, 40);
  sensors::RecordingEntry entry;
  ASSERT_TRUE(entry.ParseFromString(writes[0].substr(sizeof(uint64_t))));
  ASSERT_TRUE(entry.has_scan());
  EXPECT_EQ(entry.scan().header().timestamp(), 10U);
}

TEST_F(TestRecorder, record_imu) {
  expectRecording();
  std::vector<std::string> writes;
  captureWrites(*file_mock_, writes);
  const auto imu = IMUData{Header{10, 0},
                           1,
                           2,
                           3,
                           4,
                           5,
                           6}; // Add values. Zeros may not be serialized.

  recorder_->start();
  recorder_->record(imu);
  recorder_->stop();

  expectFramedEntry(writes, 36); // 1 imu
  sensors::RecordingEntry entry;
  ASSERT_TRUE(entry.ParseFromString(writes[0].substr(sizeof(uint64_t))));
  ASSERT_TRUE(entry.has_imu());
}

TEST_F(TestRecorder, records_nothing_before_start_or_after_stop) {
  // StrictMock: any call would fail the test.
  recorder_->record(Scan3DI{});
  recorder_->record(IMUData{});
  recorder_->stop();

  expectRecording();
  recorder_->start("unused.pbscan");
  recorder_->stop();
  recorder_->record(Scan3DI{});
  recorder_->record(IMUData{});
  recorder_->stop();
}

// --- The writer and sync threads, over a file that can hang and fail. -------

namespace {

using namespace std::chrono_literals;

/// Logs of one level, collected while it lives. Read them when no recorder
/// thread runs.
class Logged {
public:
  explicit Logged(msensor::log::Level wanted) {
    msensor::log::setSink(
        [this, wanted](msensor::log::Level level, std::string_view message) {
          if (level == wanted) {
            ++count;
            last = message;
          }
        });
  }
  ~Logged() { msensor::log::setSink({}); }
  int count = 0;
  std::string last;
};

class FakeFile : public IFile {
public:
  void open(const std::string &) override {}
  void write(const char *data, size_t size) override {
    std::unique_lock lock(mutex_);
    ++write_calls_;
    changed_.notify_all();
    changed_.wait(lock, [this] { return !write_hangs_; });
    if (write_calls_ == failing_write_) {
      throw std::runtime_error("No space left on device");
    }
    sensors::RecordingEntry entry;
    ASSERT_TRUE(entry.ParseFromArray(data + sizeof(std::uint64_t),
                                     static_cast<int>(size - 8)));
    written_.push_back(entry.imu().header().sequence_number());
    events_.push_back("write");
  }
  void sync() override {
    std::unique_lock lock(mutex_);
    events_.push_back("sync");
    ++syncs_;
    changed_.notify_all();
    changed_.wait(lock, [this] { return !sync_hangs_; });
    if (sync_fails_) {
      throw std::runtime_error("Input/output error");
    }
  }
  void close() override {
    const std::lock_guard lock(mutex_);
    events_.push_back("close");
  }

  void hangWrites(bool hang) { set(write_hangs_, hang); }
  void hangSyncs(bool hang) { set(sync_hangs_, hang); }
  void failSyncs() { set(sync_fails_, true); }
  void failWrite(int call) { set(failing_write_, call); }
  void release() {
    hangWrites(false);
    hangSyncs(false);
  }

  /// Waits up to 5 s for the given number of calls.
  bool awaitWrites(int calls) { return await(write_calls_, calls); }
  bool awaitSyncs(int calls) { return await(syncs_, calls); }

  int writeCalls() { return get(write_calls_); }
  int syncs() { return get(syncs_); }
  /// Sequence numbers of the IMU samples written.
  std::vector<std::uint32_t> written() { return get(written_); }
  std::vector<std::string> events() { return get(events_); }

private:
  template <class T> void set(T &member, T value) {
    {
      const std::lock_guard lock(mutex_);
      member = value;
    }
    changed_.notify_all();
  }
  template <class T> T get(const T &member) {
    const std::lock_guard lock(mutex_);
    return member;
  }
  bool await(const int &counter, int calls) {
    std::unique_lock lock(mutex_);
    return changed_.wait_for(lock, 5s, [&] { return counter >= calls; });
  }

  std::mutex mutex_;
  std::condition_variable changed_;
  bool write_hangs_ = false;
  bool sync_hangs_ = false;
  bool sync_fails_ = false;
  int failing_write_ = 0; ///< which call, 0: none
  int write_calls_ = 0;
  int syncs_ = 0;
  std::vector<std::uint32_t> written_;
  std::vector<std::string> events_;
};

/// A recorder over a FakeFile. The file is released at the end, or a failing
/// test would hang.
struct FakeRecording {
  explicit FakeRecording(size_t depth = ScanRecorder::kQueueDepth)
      : recorder(file, depth) {}
  ~FakeRecording() { file->release(); }
  void record(std::uint32_t seq) {
    recorder.record(IMUData{Header{1, seq}, 1, 2, 3, 4, 5, 6});
  }
  std::shared_ptr<FakeFile> file = std::make_shared<FakeFile>();
  ScanRecorder recorder;
};

std::vector<std::uint32_t> sequence(std::uint32_t first, std::uint32_t end) {
  std::vector<std::uint32_t> out;
  for (std::uint32_t i = first; i < end; ++i) {
    out.push_back(i);
  }
  return out;
}

} // namespace

TEST(ScanRecorderThreads, StopWritesEverythingQueuedInTheOrderRecorded) {
  FakeRecording recording;
  recording.file->hangWrites(true);
  recording.recorder.start("fake");
  std::thread first([&] {
    for (std::uint32_t i = 0; i < 100; ++i) {
      recording.record(i);
    }
  });
  std::thread second([&] {
    for (std::uint32_t i = 1000; i < 1100; ++i) {
      recording.record(i);
    }
  });
  first.join();
  second.join();
  recording.file->hangWrites(false);
  recording.recorder.stop();

  std::vector<std::uint32_t> of_first;
  std::vector<std::uint32_t> of_second;
  for (const auto seq : recording.file->written()) {
    (seq < 1000 ? of_first : of_second).push_back(seq);
  }
  EXPECT_EQ(of_first, sequence(0, 100));
  EXPECT_EQ(of_second, sequence(1000, 1100));
  EXPECT_EQ(recording.recorder.lost(), 0U);
}

TEST(ScanRecorderThreads, RecordDoesNotWaitAndAFullQueueLosesTheOldest) {
  FakeRecording recording(/*depth=*/4);
  recording.file->hangWrites(true);
  recording.recorder.start("fake");
  recording.record(0);
  ASSERT_TRUE(recording.file->awaitWrites(1)); // the writer holds it
  auto recorded = std::async(std::launch::async, [&] {
    for (std::uint32_t i = 1; i <= 10; ++i) {
      recording.record(i);
    }
  });
  const bool returned = recorded.wait_for(5s) == std::future_status::ready;
  EXPECT_TRUE(returned);
  EXPECT_EQ(recording.recorder.lost(), 6U);
  recording.file->hangWrites(false);
  recording.recorder.stop();
  EXPECT_EQ(recording.file->written(),
            (std::vector<std::uint32_t>{0, 7, 8, 9, 10}));
}

TEST(ScanRecorderThreads, AWriteErrorEndsTheRecordingWithItsReason) {
  Logged errors(msensor::log::Level::error);
  FakeRecording recording;
  recording.file->hangWrites(true);
  recording.file->failWrite(3);
  recording.recorder.start("full.pbscan");
  for (std::uint32_t i = 0; i < 5; ++i) {
    recording.record(i);
  }
  EXPECT_EQ(recording.recorder.error(), "");
  recording.file->hangWrites(false);
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (recording.recorder.error().empty() &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_EQ(recording.recorder.error(), "No space left on device");
  recording.record(5);
  recording.recorder.stop();

  EXPECT_EQ(recording.file->writeCalls(), 3);
  EXPECT_EQ(recording.file->written(), sequence(0, 2));
  EXPECT_EQ(errors.count, 1);
  EXPECT_NE(errors.last.find("full.pbscan: No space left on device"),
            std::string::npos)
      << errors.last;
}

TEST(ScanRecorderThreads, SyncsAtOnceAndThenAboutOnceASecond) {
  FakeRecording recording;
  const auto started = std::chrono::steady_clock::now();
  recording.recorder.start("fake");
  ASSERT_TRUE(recording.file->awaitSyncs(1));
  const auto first = std::chrono::steady_clock::now();
  EXPECT_LT(first - started, 500ms);
  ASSERT_TRUE(recording.file->awaitSyncs(2));
  EXPECT_GT(std::chrono::steady_clock::now() - first, 900ms);
}

TEST(ScanRecorderThreads,
     WritingGoesOnWhileASyncHangsAndTheLastSyncFollowsTheLastWrite) {
  FakeRecording recording;
  recording.file->hangSyncs(true);
  recording.recorder.start("fake");
  ASSERT_TRUE(recording.file->awaitSyncs(1));
  for (std::uint32_t i = 0; i < 3; ++i) {
    recording.record(i);
  }
  EXPECT_TRUE(recording.file->awaitWrites(3));

  auto stopped =
      std::async(std::launch::async, [&] { recording.recorder.stop(); });
  EXPECT_EQ(stopped.wait_for(200ms), std::future_status::timeout);
  recording.file->hangSyncs(false);
  ASSERT_EQ(stopped.wait_for(5s), std::future_status::ready);
  EXPECT_EQ(recording.file->events(),
            (std::vector<std::string>{"sync", "write", "write", "write", "sync",
                                      "close"}));
}

TEST(ScanRecorderThreads, StopDoesNotWaitForThePauseToEnd) {
  FakeRecording recording;
  recording.recorder.start("fake");
  ASSERT_TRUE(recording.file->awaitSyncs(1));
  std::this_thread::sleep_for(100ms);
  const auto started = std::chrono::steady_clock::now();
  recording.recorder.stop();
  EXPECT_LT(std::chrono::steady_clock::now() - started, 500ms);
}

TEST(ScanRecorderThreads, AFailingSyncIsOneWarningAndTheRecordingGoesOn) {
  Logged warnings(msensor::log::Level::warn);
  FakeRecording recording;
  recording.file->failSyncs();
  recording.recorder.start("fake.pbscan");
  ASSERT_TRUE(recording.file->awaitSyncs(1));
  std::this_thread::sleep_for(1300ms); // longer than the pause
  recording.record(1);
  recording.recorder.stop();
  EXPECT_EQ(recording.file->syncs(), 1);
  EXPECT_EQ(recording.file->written(), sequence(1, 2));
  EXPECT_EQ(recording.recorder.error(), "");
  EXPECT_EQ(warnings.count, 1);
  EXPECT_NE(warnings.last.find("fake.pbscan: Input/output error; a power cut"),
            std::string::npos)
      << warnings.last;
}

TEST(ScanRecorderThreads, StartAfterStopStartsOver) {
  Logged errors(msensor::log::Level::error);
  FakeRecording recording(/*depth=*/1);
  recording.file->hangWrites(true);
  recording.file->failWrite(2);
  recording.recorder.start("fake");
  recording.record(0);
  ASSERT_TRUE(recording.file->awaitWrites(1));
  recording.record(1);
  recording.record(2); // 1 is lost
  recording.file->hangWrites(false);
  recording.recorder.stop(); // the write of 2 fails
  EXPECT_EQ(recording.recorder.lost(), 1U);
  EXPECT_EQ(recording.recorder.error(), "No space left on device");

  recording.recorder.start("fake");
  EXPECT_EQ(recording.recorder.lost(), 0U);
  EXPECT_EQ(recording.recorder.error(), "");
  recording.record(3);
  recording.recorder.stop();
  EXPECT_EQ(recording.file->written(), (std::vector<std::uint32_t>{0, 3}));
}

// --- Recordings on disk: ScanRecorder + File written, ScanPlayer read. ---

namespace {

class ScratchDir {
public:
  ScratchDir() {
    path_ = std::filesystem::temp_directory_path() /
            ("msensor_test_" + std::to_string(::getpid()) + "_" +
             ::testing::UnitTest::GetInstance()->current_test_info()->name());
    std::filesystem::remove_all(path_);
    std::filesystem::create_directories(path_);
  }
  ~ScratchDir() { std::filesystem::remove_all(path_); }
  std::filesystem::path operator/(const std::string &name) const {
    return path_ / name;
  }

private:
  std::filesystem::path path_;
};

Scan3DI makeScan(uint32_t seq, size_t points) {
  Scan3DI scan;
  scan.header = Header{1'000'000ULL * seq + 7, seq};
  for (size_t i = 0; i < points; ++i) {
    const float f = static_cast<float>(seq * 1000 + i);
    scan.points.push_back(
        {f * 0.5F, -f, f * 0.25F, static_cast<float>(i % 256)});
  }
  return scan;
}

IMUData makeImu(uint32_t seq) {
  const float f = static_cast<float>(seq);
  return IMUData{
      Header{1'000'000ULL * seq + 3, seq}, f, -f, 9.81F, f / 2, 0.0F, -f / 4};
}

void expectSameScan(const Scan3DI &a, const Scan3DI &b) {
  EXPECT_EQ(a.header.timestamp, b.header.timestamp);
  EXPECT_EQ(a.header.sequence_number, b.header.sequence_number);
  ASSERT_EQ(a.points.size(), b.points.size());
  if (!a.points.empty()) { // memcmp(nullptr, ...) is undefined
    EXPECT_EQ(std::memcmp(a.points.data(), b.points.data(),
                          a.points.size() * sizeof(Point3I)),
              0);
  }
}

void expectSameImu(const IMUData &a, const IMUData &b) {
  EXPECT_EQ(a.header.timestamp, b.header.timestamp);
  EXPECT_EQ(a.header.sequence_number, b.header.sequence_number);
  EXPECT_EQ(std::memcmp(&a.ax, &b.ax, 6 * sizeof(float)), 0);
}

size_t openFileDescriptors() {
  size_t count = 0;
  for ([[maybe_unused]] const auto &entry :
       std::filesystem::directory_iterator("/proc/self/fd")) {
    ++count;
  }
  return count;
}

bool isMapped(const std::filesystem::path &file) {
  std::ifstream maps("/proc/self/maps");
  std::string line;
  while (std::getline(maps, line)) {
    if (line.find(file.string()) != std::string::npos) {
      return true;
    }
  }
  return false;
}

} // namespace

TEST(FileTest, WriteHonoursSize) {
  ScratchDir dir;
  const auto path = dir / "bytes.bin";
  {
    File file;
    file.open(path.string());
    file.write("abcdefghijk", 3);
    file.write("XY", 2);
    file.close();
  }
  std::ifstream in(path, std::ios::binary);
  const std::string content((std::istreambuf_iterator<char>(in)), {});
  EXPECT_EQ(content, "abcXY");
}

TEST(FileTest, WriteToAFullDeviceSaysSo) {
  if (!std::filesystem::exists("/dev/full")) {
    GTEST_SKIP() << "/dev/full not available";
  }
  File file;
  file.open("/dev/full");
  try {
    file.write("x", 1);
    FAIL() << "no error";
  } catch (const std::runtime_error &error) {
    EXPECT_STREQ(error.what(), "No space left on device");
  }
}

TEST(FileTest, OpenFailureThrows) {
  File file;
  EXPECT_THROW(file.open("/nonexistent-dir/x/y.pbscan"), std::runtime_error);
}

TEST(RecordingRoundTrip, ScansAndImuComeBackInOrder) {
  ScratchDir dir;
  const auto path = dir / "round_trip.pbscan";
  std::vector<Scan3DI> scans;
  std::vector<IMUData> imus;
  {
    ScanRecorder recorder(std::make_shared<File>());
    recorder.start(path.string());
    EXPECT_EQ(recorder.getFilename(), path.string());
    // Interleave entry kinds and sizes, including empty scans, so the reused
    // messages and buffer are exercised in every transition.
    for (uint32_t i = 0; i < 30; ++i) {
      if (i % 3 != 1) {
        scans.push_back(makeScan(i, (i * 37) % 2000));
        recorder.record(scans.back());
      }
      imus.push_back(makeImu(i));
      recorder.record(imus.back());
    }
    recorder.stop();
  }

  ScanPlayer player(path);
  size_t scan_index = 0;
  size_t imu_index = 0;
  for (uint32_t i = 0; i < 30; ++i) {
    if (i % 3 != 1) {
      ASSERT_TRUE(player.next());
      ASSERT_TRUE(player.getLastEntry().has_scan());
      expectSameScan(fromProtobuf(player.getLastEntry().scan()),
                     scans[scan_index++]);
    }
    ASSERT_TRUE(player.next());
    ASSERT_TRUE(player.getLastEntry().has_imu());
    expectSameImu(fromProtobuf(player.getLastEntry().imu()), imus[imu_index++]);
  }
  EXPECT_FALSE(player.next());

  // reset() replays from the first entry.
  player.reset();
  ASSERT_TRUE(player.next());
  expectSameScan(fromProtobuf(player.getLastEntry().scan()), scans.front());
}

TEST(RecordingRoundTrip, EntryFramingIsSizePrefixedProtobuf) {
  ScratchDir dir;
  const auto path = dir / "framing.pbscan";
  const auto imu = makeImu(5);
  {
    ScanRecorder recorder(std::make_shared<File>());
    recorder.start(path.string());
    recorder.record(imu);
  }
  std::ifstream in(path, std::ios::binary);
  const std::string content((std::istreambuf_iterator<char>(in)), {});
  ASSERT_GE(content.size(), sizeof(uint64_t));
  uint64_t size;
  std::memcpy(&size, content.data(), sizeof(size));
  ASSERT_EQ(size, content.size() - sizeof(uint64_t));
  sensors::RecordingEntry entry;
  ASSERT_TRUE(entry.ParseFromString(content.substr(sizeof(uint64_t))));
  ASSERT_TRUE(entry.has_imu());
  expectSameImu(fromProtobuf(entry.imu()), imu);
}

// The LiDAR and IMU reader threads of remote_recorder record concurrently.
TEST(RecordingRoundTrip, ConcurrentRecordersInterleaveWholeEntries) {
  ScratchDir dir;
  const auto path = dir / "concurrent.pbscan";
  constexpr uint32_t kScans = 60;
  constexpr uint32_t kImus = 600;
  {
    ScanRecorder recorder(std::make_shared<File>());
    recorder.start(path.string());
    std::thread lidar([&] {
      for (uint32_t i = 0; i < kScans; ++i) {
        recorder.record(makeScan(i, 500 + i));
      }
    });
    std::thread imu([&] {
      for (uint32_t i = 0; i < kImus; ++i) {
        recorder.record(makeImu(i));
      }
    });
    lidar.join();
    imu.join();
    recorder.stop();
  }

  ScanPlayer player(path);
  uint32_t next_scan = 0;
  uint32_t next_imu = 0;
  while (player.next()) {
    const auto &entry = player.getLastEntry();
    if (entry.has_scan()) {
      expectSameScan(fromProtobuf(entry.scan()),
                     makeScan(next_scan, 500 + next_scan));
      ++next_scan;
    } else {
      ASSERT_TRUE(entry.has_imu());
      expectSameImu(fromProtobuf(entry.imu()), makeImu(next_imu));
      ++next_imu;
    }
  }
  EXPECT_EQ(next_scan, kScans);
  EXPECT_EQ(next_imu, kImus);
}

TEST(ScanPlayerTest, EmptyRecordingHasNoEntries) {
  ScratchDir dir;
  const auto path = dir / "empty.pbscan";
  std::ofstream(path).close();
  ScanPlayer player(path);
  EXPECT_FALSE(player.next());
}

TEST(ScanPlayerTest, MissingFileThrows) {
  EXPECT_THROW(ScanPlayer("/nonexistent/recording.pbscan"), std::runtime_error);
}

TEST(ScanPlayerTest, ReleasesMappingAndDescriptor) {
  ScratchDir dir;
  const auto path = dir / "lifetime.pbscan";
  {
    ScanRecorder recorder(std::make_shared<File>());
    recorder.start(path.string());
    recorder.record(makeScan(1, 1000));
  }
  const size_t fds_before = openFileDescriptors();
  for (int i = 0; i < 20; ++i) {
    ScanPlayer player(path);
    ASSERT_TRUE(player.next());
    EXPECT_TRUE(isMapped(path));
  }
  EXPECT_EQ(openFileDescriptors(), fds_before);
  EXPECT_FALSE(isMapped(path));
}

namespace {
/// Appends one framed entry of raw bytes, as a newer writer might.
void appendRawEntry(const std::filesystem::path &path,
                    const std::string &payload) {
  std::ofstream out(path, std::ios::binary | std::ios::app);
  const std::uint64_t size = payload.size();
  out.write(reinterpret_cast<const char *>(&size), sizeof(size));
  out.write(payload.data(), static_cast<std::streamsize>(payload.size()));
}

/// Field 9, length-delimited, "abc": a kind RecordingEntry does not have.
const std::string kUnknownEntry{"\x4a\x03"
                                "abc",
                                5};
} // namespace

TEST(CameraRecording, FrameRoundTripsThroughRecorderAndPlayer) {
  const auto path =
      std::filesystem::temp_directory_path() /
      ("msensor_camera_" + std::to_string(::getpid()) + ".pbscan");
  sensors::CameraStreamReply frame;
  frame.mutable_header()->set_timestamp(123456789012ULL);
  frame.mutable_header()->set_sequence_number(42);
  frame.set_width(640);
  frame.set_height(480);
  frame.set_encoding(sensors::CameraEncoding::MJPEG);
  frame.set_image_data(std::string("\xff\xd8\x00\x01\xff\xd9", 6));
  {
    ScanRecorder recorder(std::make_shared<File>());
    recorder.record(frame); // ignored: not started
    recorder.start(path.string());
    recorder.record(IMUData{});
    recorder.record(frame);
  }
  ScanPlayer player(path);
  EXPECT_TRUE(player.contains(sensors::RecordingEntry::kCamera));
  EXPECT_TRUE(player.contains(sensors::RecordingEntry::kImu));
  EXPECT_FALSE(player.contains(sensors::RecordingEntry::kScan));
  ASSERT_TRUE(player.next());
  ASSERT_TRUE(player.getLastEntry().has_imu());
  ASSERT_TRUE(player.next());
  ASSERT_TRUE(player.getLastEntry().has_camera());
  EXPECT_EQ(player.getLastEntry().camera().SerializeAsString(),
            frame.SerializeAsString());
  EXPECT_FALSE(player.next());
  std::filesystem::remove(path);
}

// A frame a client received is stored as the message its server streamed.
TEST(CameraRecording, AFrameIsStoredLikeItsMessage) {
  const auto path =
      std::filesystem::temp_directory_path() /
      ("msensor_camera_frame_" + std::to_string(::getpid()) + ".pbscan");
  // A JPEG up to its frame header, so the message has a size: 640 x 480.
  const CameraFrame frame{
      {123456789012ULL, 42},
      {0xFF, 0xD8, 0xFF, 0xC0, 0x00, 0x07, 0x08, 0x01, 0xE0, 0x02, 0x80}};
  const CameraFrame empty{{123456789013ULL, 43}, {}};
  {
    ScanRecorder recorder(std::make_shared<File>());
    recorder.record(frame); // ignored: not started
    recorder.start(path.string());
    recorder.record(frame);
    recorder.record(empty);
  }
  ScanPlayer player(path);
  for (const CameraFrame &recorded : {frame, empty}) {
    sensors::CameraStreamReply streamed;
    toProtobuf(recorded, streamed);
    ASSERT_TRUE(player.next());
    ASSERT_TRUE(player.getLastEntry().has_camera());
    EXPECT_EQ(player.getLastEntry().camera().SerializeAsString(),
              streamed.SerializeAsString());
  }
  EXPECT_FALSE(player.next());
  std::filesystem::remove(path);
}

TEST(CameraRecording, AnEntryOfAnUnknownKindIsReadAsEmptyAndSkippable) {
  const auto path =
      std::filesystem::temp_directory_path() /
      ("msensor_unknown_" + std::to_string(::getpid()) + ".pbscan");
  std::filesystem::remove(path);
  appendRawEntry(path, kUnknownEntry);
  sensors::RecordingEntry imu;
  imu.mutable_imu()->set_ax(1.0F);
  appendRawEntry(path, imu.SerializeAsString());

  ScanPlayer player(path);
  EXPECT_FALSE(player.contains(sensors::RecordingEntry::kCamera));
  EXPECT_TRUE(player.contains(sensors::RecordingEntry::kImu));
  ASSERT_TRUE(player.next());
  EXPECT_EQ(player.getLastEntry().entry_case(),
            sensors::RecordingEntry::ENTRY_NOT_SET);
  ASSERT_TRUE(player.next());
  EXPECT_TRUE(player.getLastEntry().has_imu());
  EXPECT_FALSE(player.next());

  // A damaged tail ends the walk.
  std::ofstream(path, std::ios::binary | std::ios::app) << "xyz";
  ScanPlayer damaged(path);
  EXPECT_FALSE(damaged.contains(sensors::RecordingEntry::kCamera));
  std::filesystem::remove(path);
}

TEST(CameraRecording, NextSensorStampLooksPastFramesWithoutMovingThePlayer) {
  ScratchDir dir;
  const auto path = dir / "ahead.pbscan";
  const auto frame = [](uint64_t stamp) {
    sensors::CameraStreamReply out;
    out.mutable_header()->set_timestamp(stamp);
    return out;
  };
  auto scan = makeScan(1, 5);
  scan.header.timestamp = 20;
  auto imu = makeImu(1);
  imu.header.timestamp = 40;
  {
    ScanRecorder recorder(std::make_shared<File>());
    recorder.start(path.string());
    recorder.record(frame(10));
    recorder.record(frame(11));
    recorder.record(scan);
    recorder.record(imu);
    recorder.record(frame(50));
  }
  ScanPlayer player(path);
  EXPECT_EQ(player.nextSensorStamp(), 20U);
  for (int round = 0; round < 2; ++round) {
    for (const uint64_t stamp : {10U, 11U}) {
      ASSERT_TRUE(player.next());
      EXPECT_EQ(player.nextSensorStamp(), 20U);
      EXPECT_EQ(player.getLastEntry().camera().header().timestamp(), stamp);
    }
    ASSERT_TRUE(player.next());
    EXPECT_TRUE(player.getLastEntry().has_scan());
    EXPECT_EQ(player.nextSensorStamp(), 40U);
    ASSERT_TRUE(player.next());
    EXPECT_TRUE(player.getLastEntry().has_imu());
    EXPECT_FALSE(player.nextSensorStamp().has_value());
    ASSERT_TRUE(player.next());
    EXPECT_FALSE(player.nextSensorStamp().has_value());
    EXPECT_FALSE(player.next());
    player.reset(); // the second round starts over
  }

  // A file cut inside the scan: nothing to look ahead to.
  std::filesystem::resize_file(path, std::filesystem::file_size(path) / 3);
  ScanPlayer damaged(path);
  EXPECT_FALSE(damaged.nextSensorStamp().has_value());
}

// --- Recordings that are not whole, as a power cut leaves them. -------------

namespace {

/// A recording of an IMU sample, a scan, a camera frame and an IMU sample, and
/// where each entry ends.
struct SmallRecording {
  std::string bytes;
  std::vector<size_t> ends;
};

SmallRecording smallRecording(const std::filesystem::path &path) {
  {
    ScanRecorder recorder(std::make_shared<File>());
    recorder.start(path.string());
    sensors::CameraStreamReply frame;
    frame.mutable_header()->set_timestamp(5);
    frame.set_image_data("jpeg");
    recorder.record(makeImu(1));
    recorder.record(makeScan(2, 4));
    recorder.record(frame);
    recorder.record(makeImu(3));
  }
  std::ifstream in(path, std::ios::binary);
  SmallRecording out{{std::istreambuf_iterator<char>(in), {}}, {}};
  for (size_t at = 0; at < out.bytes.size();) {
    std::uint64_t size = 0;
    std::memcpy(&size, out.bytes.data() + at, sizeof(size));
    at += sizeof(size) + size;
    out.ends.push_back(at);
  }
  return out;
}

void writeFile(const std::filesystem::path &path, const std::string &bytes) {
  std::ofstream(path, std::ios::binary | std::ios::trunc) << bytes;
}

size_t countEntries(ScanPlayer &player) {
  size_t entries = 0;
  while (player.next()) {
    ++entries;
  }
  return entries;
}

/// The entries read and the warnings logged when `bytes` are played twice.
void expectRead(const std::filesystem::path &path, const std::string &bytes,
                size_t entries, int warnings) {
  writeFile(path, bytes);
  Logged logged(msensor::log::Level::warn);
  ScanPlayer player(path);
  EXPECT_EQ(countEntries(player), entries);
  EXPECT_FALSE(player.next()); // and stays at the end
  player.reset();
  EXPECT_EQ(countEntries(player), entries);
  EXPECT_EQ(logged.count, warnings) << logged.last;
}

} // namespace

TEST(ScanPlayerTest, ARecordingCutAnywhereIsReadUpToItsLastWholeEntry) {
  ScratchDir dir;
  const auto whole = smallRecording(dir / "whole.pbscan");
  ASSERT_EQ(whole.ends.size(), 4U);
  const auto path = dir / "cut.pbscan";
  for (size_t length = 0; length <= whole.bytes.size(); ++length) {
    SCOPED_TRACE(length);
    const std::string cut = whole.bytes.substr(0, length);
    if (length > 0 && length < whole.ends.front()) {
      writeFile(path, cut);
      ScanPlayer player(path);
      EXPECT_THROW(player.next(), std::runtime_error);
      continue;
    }
    size_t entries = 0;
    while (entries < whole.ends.size() && whole.ends[entries] <= length) {
      ++entries;
    }
    const bool at_an_end = length == 0 || length == whole.ends[entries - 1];
    expectRead(path, cut, entries, at_an_end ? 0 : 1);
  }
}

TEST(ScanPlayerTest, TheWarningNamesTheFileAndTheBytesLeftOut) {
  ScratchDir dir;
  const auto whole = smallRecording(dir / "whole.pbscan");
  const auto path = dir / "cut.pbscan";
  const std::string cut = whole.bytes.substr(0, whole.ends[1] + 3);
  writeFile(path, cut);
  Logged logged(msensor::log::Level::warn);
  ScanPlayer player(path);
  EXPECT_EQ(countEntries(player), 2U);
  EXPECT_NE(logged.last.find(path.string()), std::string::npos) << logged.last;
  EXPECT_NE(logged.last.find("last 3 of " + std::to_string(cut.size())),
            std::string::npos)
      << logged.last;
}

TEST(ScanPlayerTest, ZerosEndTheRecording) {
  ScratchDir dir;
  const auto whole = smallRecording(dir / "whole.pbscan");
  const auto path = dir / "zeros.pbscan";
  const size_t first = whole.ends[0];
  const size_t second = whole.ends[1];

  // From within the scan to the end of the file.
  std::string bytes = whole.bytes;
  const size_t inside = (first + second) / 2;
  bytes.replace(inside, std::string::npos, bytes.size() - inside, '\0');
  expectRead(path, bytes, 1, 1);

  // From the end of an entry on, also no multiple of 8 of them.
  for (const size_t zeros : {3U, 8U, 13U, 4096U}) {
    SCOPED_TRACE(zeros);
    expectRead(path, whole.bytes.substr(0, second) + std::string(zeros, '\0'),
               2, 1);
  }

  // A hole with whole entries behind it: nothing is looked for behind it.
  bytes = whole.bytes;
  bytes.replace(first, second - first, second - first, '\0');
  expectRead(path, bytes, 1, 1);
  EXPECT_FALSE(ScanPlayer(path).contains(sensors::RecordingEntry::kCamera));
}

TEST(ScanPlayerTest, AnEntryThatDoesNotParseEndsTheRecording) {
  ScratchDir dir;
  const auto whole = smallRecording(dir / "whole.pbscan");
  const auto path = dir / "garbled.pbscan";
  std::string bytes = whole.bytes;
  const size_t payload = whole.ends[0] + sizeof(std::uint64_t);
  bytes.replace(payload, whole.ends[1] - payload, whole.ends[1] - payload,
                '\xff');
  expectRead(path, bytes, 1, 1);

  // Once next() is there, the walks stop there too.
  Logged logged(msensor::log::Level::warn);
  ScanPlayer player(path);
  EXPECT_EQ(countEntries(player), 1U);
  EXPECT_FALSE(player.contains(sensors::RecordingEntry::kCamera));
  player.reset();
  EXPECT_TRUE(player.contains(sensors::RecordingEntry::kImu));
  EXPECT_FALSE(player.contains(sensors::RecordingEntry::kCamera));
  ASSERT_TRUE(player.next());
  EXPECT_FALSE(player.nextSensorStamp().has_value());
}

TEST(ScanPlayerTest, AFileThatIsNoRecordingThrows) {
  ScratchDir dir;
  const auto path = dir / "pointer.pbscan";
  writeFile(path, "version https://git-lfs.github.com/spec/v1\n"
                  "oid sha256:0123456789abcdef\nsize 123\n");
  ScanPlayer player(path);
  EXPECT_THROW(player.next(), std::runtime_error);
  EXPECT_THROW(player.next(), std::runtime_error);
  EXPECT_FALSE(player.contains(sensors::RecordingEntry::kScan));
}
