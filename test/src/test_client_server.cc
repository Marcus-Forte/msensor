#include "camera.grpc.pb.h"
#include "imu.grpc.pb.h"
#include "lidar.grpc.pb.h"
#include "msensor/bus/sensor_bus.hh"
#include "msensor/camera/sim_camera.hh"
#include "msensor/file/file.hh"
#include "msensor/imu/sim_imu.hh"
#include "msensor/interface/CallbackSlot.hh"
#include "msensor/lidar/sim_lidar.hh"
#include "msensor/recorder/recording_camera.hh"
#include "msensor/recorder/scan_player.hh"
#include "msensor/recorder/scan_recorder.hh"
#include "msensor_server.hh"
#include "recording.pb.h"
#include "sensors_remote_client.hh"
#include <atomic>
#include <condition_variable>
#include <cstring>
#include <filesystem>
#include <functional>
#include <gmock/gmock.h>
#include <grpcpp/grpcpp.h>
#include <gtest/gtest.h>
#include <mutex>
#include <set>
#include <stdexcept>
#include <thread>
#include <unistd.h>
#include <vector>

using namespace std::chrono_literals;

namespace {

/// Polls until `condition` holds; false if it does not within `limit`.
bool eventually(const std::function<bool()> &condition,
                std::chrono::milliseconds limit = 5s) {
  const auto deadline = std::chrono::steady_clock::now() + limit;
  while (!condition()) {
    if (std::chrono::steady_clock::now() > deadline) {
      return false;
    }
    std::this_thread::sleep_for(10ms);
  }
  return true;
}

/// Collects the warnings logged while it lives.
class WarningLog {
public:
  WarningLog() {
    msensor::log::setSink(
        [this](msensor::log::Level level, std::string_view text) {
          if (level == msensor::log::Level::warn) {
            std::lock_guard lock(m_);
            warnings_.emplace_back(text);
          }
        });
  }
  ~WarningLog() { msensor::log::setSink({}); }

  std::vector<std::string> get() const {
    std::lock_guard lock(m_);
    return warnings_;
  }

private:
  mutable std::mutex m_;
  std::vector<std::string> warnings_;
};

} // namespace

class TestClientServer : public ::testing::Test {
public:
  void SetUp() override {
    lidar = std::make_shared<msensor::SimLidar>(true);
    imu = std::make_shared<msensor::SimImu>();
    server = std::make_shared<msensor::SensorsServer>(
        msensor::Sensors{.imu = imu, .lidar = lidar});
  }

  void TearDown() override {
    server->stop();
    lidar->stopSampling();
    imu->stopSampling();
  }

protected:
  std::shared_ptr<msensor::SimLidar> lidar;
  std::shared_ptr<msensor::SimImu> imu;
  std::shared_ptr<msensor::SensorsServer> server;
};

TEST_F(TestClientServer, StreamsScansAndImuToClient) {
  std::mutex m;
  std::condition_variable cv;
  msensor::Scan3DI scan;
  msensor::IMUData imu_sample;
  bool got_scan = false;
  bool got_imu = false;

  // After the variables its callbacks use, so it stops before they are gone.
  msensor::SensorsRemoteClient client("localhost:50051");
  client.setScanCallback([&](const msensor::Scan3DI &sample) {
    std::lock_guard lock(m);
    scan = sample;
    got_scan = true;
    cv.notify_all();
  });
  client.setImuCallback([&](const msensor::IMUData &sample) {
    std::lock_guard lock(m);
    imu_sample = sample;
    got_imu = true;
    cv.notify_all();
  });

  server->start();
  lidar->startSampling();
  imu->startSampling();
  client.start();

  {
    std::unique_lock lock(m);
    ASSERT_TRUE(cv.wait_for(lock, 5s, [&] { return got_scan && got_imu; }));
  }
  EXPECT_EQ(scan.points.size(), 2000u);
  EXPECT_GT(scan.header.timestamp, 0u);
}

TEST_F(TestClientServer, SecondClientIsServedToo) {
  server->start();
  lidar->startSampling();

  auto channel = grpc::CreateChannel("localhost:50051",
                                     grpc::InsecureChannelCredentials());
  auto stub = sensors::LidarService::NewStub(channel);
  const sensors::LidarStreamRequest request;

  grpc::ClientContext first_context;
  auto first = stub->getLidarScan(&first_context, request);
  grpc::ClientContext second_context;
  auto second = stub->getLidarScan(&second_context, request);
  sensors::PointCloud3 a, b;
  EXPECT_TRUE(first->Read(&a));
  EXPECT_TRUE(second->Read(&b));
  EXPECT_EQ(a.x_size(), 2000);
  EXPECT_EQ(b.x_size(), 2000);

  first_context.TryCancel();
  second_context.TryCancel();
  first->Finish();
  second->Finish();
}

TEST(SensorsServerTest, ClientBeyondTheLimitIsRejectedAndASlotFreesUp) {
  const std::string address = "127.0.0.1:50078";
  auto lidar = std::make_shared<msensor::SimLidar>(true);
  lidar->startSampling();
  msensor::SensorsServer server(
      msensor::Sensors{.lidar = lidar},
      {.listen_address = address, .max_clients_per_stream = 2});
  server.start();
  auto stub = sensors::LidarService::NewStub(
      grpc::CreateChannel(address, grpc::InsecureChannelCredentials()));
  const sensors::LidarStreamRequest request;
  sensors::PointCloud3 msg;

  grpc::ClientContext c1, c2, c3;
  auto s1 = stub->getLidarScan(&c1, request);
  auto s2 = stub->getLidarScan(&c2, request);
  ASSERT_TRUE(s1->Read(&msg));
  ASSERT_TRUE(s2->Read(&msg));

  auto s3 = stub->getLidarScan(&c3, request);
  EXPECT_FALSE(s3->Read(&msg));
  EXPECT_EQ(s3->Finish().error_code(), grpc::StatusCode::RESOURCE_EXHAUSTED);

  // When one client leaves, its slot is free again.
  c1.TryCancel();
  s1->Finish();
  bool served = false;
  for (int attempt = 0; attempt < 50 && !served; ++attempt) {
    grpc::ClientContext retry;
    auto s = stub->getLidarScan(&retry, request);
    served = s->Read(&msg);
    retry.TryCancel();
    s->Finish();
    if (!served) {
      std::this_thread::sleep_for(50ms);
    }
  }
  EXPECT_TRUE(served);

  c2.TryCancel();
  s2->Finish();
  server.stop();
  lidar->stopSampling();
}

TEST(SensorsServerTest, ClientLimitIsPerStream) {
  const std::string address = "127.0.0.1:50079";
  auto lidar = std::make_shared<msensor::SimLidar>(true);
  auto imu = std::make_shared<msensor::SimImu>();
  lidar->startSampling();
  imu->startSampling();
  msensor::SensorsServer server(
      msensor::Sensors{.imu = imu, .lidar = lidar},
      {.listen_address = address, .max_clients_per_stream = 1});
  server.start();
  auto channel =
      grpc::CreateChannel(address, grpc::InsecureChannelCredentials());
  auto lidar_stub = sensors::LidarService::NewStub(channel);
  auto imu_stub = sensors::ImuService::NewStub(channel);

  grpc::ClientContext lc, ic;
  auto ls = lidar_stub->getLidarScan(&lc, sensors::LidarStreamRequest{});
  auto is = imu_stub->getImuData(&ic, sensors::ImuStreamRequest{});
  sensors::PointCloud3 cloud;
  sensors::IMUData sample;
  EXPECT_TRUE(ls->Read(&cloud));
  EXPECT_TRUE(is->Read(&sample)); // a full LiDAR stream does not block the IMU
  lc.TryCancel();
  ic.TryCancel();
  ls->Finish();
  is->Finish();
  server.stop();
  lidar->stopSampling();
  imu->stopSampling();
}

// A bus shared with another consumer: the server serves a client while a
// second, in-process subscriber reads the same samples.
TEST(SensorsServerTest, SharedBusServesClientsAndOtherSubscribers) {
  const std::string address = "127.0.0.1:50080";
  auto imu = std::make_shared<msensor::SimImu>();
  auto bus = std::make_shared<msensor::SensorBus>(msensor::Sensors{.imu = imu});
  auto local = bus->imu()->subscribe(1000);
  msensor::SensorsServer server({.listen_address = address}, bus);
  server.start();
  imu->startSampling();

  msensor::SensorsRemoteClient client(address);
  std::mutex m;
  std::condition_variable cv;
  int received = 0;
  client.setImuCallback([&](const msensor::IMUData &) {
    std::lock_guard lock(m);
    ++received;
    cv.notify_all();
  });
  client.start();
  {
    std::unique_lock lock(m);
    EXPECT_TRUE(cv.wait_for(lock, 5s, [&] { return received >= 5; }));
  }
  EXPECT_GE(local->size(), 5U);
  client.stop();
  server.stop();
  imu->stopSampling();
}

// The texts are part of the protocol: clients tell a missing sensor from an
// unreachable server by them (see stream_status.hh).
TEST(SensorsServerTest, NullSharedBusServesUnavailable) {
  const std::string address = "127.0.0.1:50081";
  msensor::SensorsServer server({.listen_address = address}, nullptr);
  server.start();
  const auto channel =
      grpc::CreateChannel(address, grpc::InsecureChannelCredentials());

  const auto expect_unavailable = [](auto &&reader, auto message,
                                     const std::string &text) {
    EXPECT_FALSE(reader->Read(&message));
    const grpc::Status status = reader->Finish();
    EXPECT_EQ(status.error_code(), grpc::StatusCode::UNAVAILABLE);
    EXPECT_EQ(status.error_message(), text);
  };
  grpc::ClientContext lidar, imu, camera;
  expect_unavailable(
      sensors::LidarService::NewStub(channel)->getLidarScan(&lidar, {}),
      sensors::PointCloud3{}, "Lidar not available");
  expect_unavailable(
      sensors::ImuService::NewStub(channel)->getImuData(&imu, {}),
      sensors::IMUData{}, "IMU not available");
  expect_unavailable(
      sensors::CameraService::NewStub(channel)->getCameraFrame(&camera, {}),
      sensors::CameraStreamReply{}, "Camera not available");
  server.stop();
}

// The client asks again every second, but says only once what is missing.
TEST_F(TestClientServer, MissingSensorsAreReportedOnceEach) {
  auto empty_server =
      std::make_shared<msensor::SensorsServer>(msensor::Sensors{});
  empty_server->start();
  const WarningLog log;
  msensor::SensorsRemoteClient c("localhost:50051", {.camera = true});
  c.start();
  EXPECT_TRUE(eventually([&] { return log.get().size() >= 3; }));
  std::this_thread::sleep_for(1200ms); // the client asks once more
  c.stop();
  empty_server->stop();
  using testing::HasSubstr;
  EXPECT_THAT(log.get(), testing::UnorderedElementsAre(HasSubstr("no lidar"),
                                                       HasSubstr("no imu"),
                                                       HasSubstr("no camera")));
}

namespace {

/// Emits exactly the samples a test pushes, like a driver's sampling thread.
class FeedSensor : public msensor::ILidar,
                   public msensor::IImu,
                   public msensor::ICamera {
public:
  void init() override {}
  void startSampling() override {}
  void stopSampling() override {}
  void setScanCallback(ScanCallback callback) override {
    scans_.setCallback(std::move(callback));
  }
  void setImuCallback(ImuCallback callback) override {
    imus_.setCallback(std::move(callback));
  }
  void setFrameCallback(FrameCallback callback) override {
    frames_.setCallback(std::move(callback));
  }
  bool isOpened() const override { return true; }
  void release() override {}
  bool hasScanConsumer() const { return scans_.hasCallback(); }
  bool hasImuConsumer() const { return imus_.hasCallback(); }
  bool hasFrameConsumer() const { return frames_.hasCallback(); }
  void push(msensor::Scan3DI scan) { scans_.emit(std::move(scan)); }
  void push(msensor::IMUData imu) { imus_.emit(std::move(imu)); }
  void push(msensor::CameraFrame frame) { frames_.emit(std::move(frame)); }

private:
  msensor::CallbackSlot<msensor::Scan3DI> scans_;
  msensor::CallbackSlot<msensor::IMUData> imus_;
  msensor::CallbackSlot<msensor::CameraFrame> frames_;
};

msensor::Scan3DI makeScan(uint32_t seq, size_t points) {
  msensor::Scan3DI scan;
  scan.header = {1'000'000'000ULL + seq, seq};
  for (size_t i = 0; i < points; ++i) {
    const float f = static_cast<float>(i) * 0.01F + static_cast<float>(seq);
    scan.points.push_back({f, -f, f * 0.5F, static_cast<float>(i % 256)});
  }
  return scan;
}

msensor::IMUData makeImu(uint32_t seq) {
  msensor::IMUData imu{};
  imu.header = {1'000'000'000ULL + seq, seq};
  return imu;
}

/// Bytes that are no JPEG, which nothing between two ends looks at.
msensor::CameraFrame makeFrame(uint32_t seq, size_t bytes) {
  msensor::CameraFrame frame{{1'000'000'000ULL + seq, seq}, {}};
  frame.jpeg.resize(bytes);
  for (size_t i = 0; i < bytes; ++i) {
    frame.jpeg[i] = static_cast<std::uint8_t>(i + i / 256 + seq);
  }
  return frame;
}

} // namespace

// Scans pass the server's conversion, the wire and the client's conversion
// without any change: the client sees bit-identical points.
TEST(ClientServerContent, ScansArriveBitExact) {
  const std::string address = "127.0.0.1:50071";
  auto feed = std::make_shared<FeedSensor>();
  msensor::SensorsServer server({.lidar = feed}, {.listen_address = address});
  server.start();
  msensor::SensorsRemoteClient client(address);

  std::mutex m;
  std::condition_variable cv;
  std::vector<msensor::Scan3DI> received;
  client.setScanCallback([&](msensor::Scan3DI scan) {
    std::lock_guard lock(m);
    received.push_back(std::move(scan));
    cv.notify_all();
  });
  client.start();
  for (int i = 0; i < 500 && !feed->hasScanConsumer(); ++i) {
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_TRUE(feed->hasScanConsumer());

  // Odd sizes exercise the scalar tails of the vectorised conversions.
  const std::vector<size_t> sizes{1, 7, 9600, 333, 0, 100003};
  for (uint32_t i = 0; i < sizes.size(); ++i) {
    const auto scan = makeScan(i, sizes[i]);
    feed->push(scan); // one at a time: latest-wins would drop queued scans
    std::unique_lock lock(m);
    ASSERT_TRUE(cv.wait_for(lock, 5s, [&] { return received.size() > i; }));
    const auto &got = received[i];
    EXPECT_EQ(got.header.timestamp, scan.header.timestamp);
    EXPECT_EQ(got.header.sequence_number, scan.header.sequence_number);
    ASSERT_EQ(got.points.size(), scan.points.size());
    if (!scan.points.empty()) { // memcmp(nullptr, ...) is undefined
      EXPECT_EQ(std::memcmp(got.points.data(), scan.points.data(),
                            scan.points.size() * sizeof(msensor::Point3I)),
                0)
          << "scan " << i;
    }
  }
  client.stop();
  server.stop();
}

// So do camera frames, also those above gRPC's default limit of 4 MiB.
TEST(ClientServerContent, FramesArriveUnchanged) {
  const std::string address = "127.0.0.1:50088";
  auto feed = std::make_shared<FeedSensor>();
  msensor::SensorsServer server({.camera = feed}, {.listen_address = address});
  server.start();
  std::mutex m;
  std::vector<msensor::CameraFrame> received;
  msensor::SensorsRemoteClient client(
      address, {.lidar = false, .imu = false, .camera = true});
  client.setFrameCallback([&](msensor::CameraFrame frame) {
    std::lock_guard lock(m);
    received.push_back(std::move(frame));
  });
  client.start();
  ASSERT_TRUE(eventually([&] { return feed->hasFrameConsumer(); }));
  EXPECT_FALSE(client.lastFrameAge().has_value());

  const std::vector<size_t> sizes{1, 100'000, 5 * 1024 * 1024};
  for (uint32_t i = 0; i < sizes.size(); ++i) {
    const auto frame = makeFrame(i, sizes[i]);
    feed->push(frame);
    ASSERT_TRUE(eventually([&] {
      std::lock_guard lock(m);
      return received.size() > i;
    }));
    std::lock_guard lock(m);
    EXPECT_EQ(received[i].header.timestamp, frame.header.timestamp);
    EXPECT_EQ(received[i].header.sequence_number, frame.header.sequence_number);
    EXPECT_TRUE(received[i].jpeg == frame.jpeg) << "frame " << i;
  }
  EXPECT_TRUE(client.lastFrameAge().has_value());
  EXPECT_EQ(client.lostFrames(), 0U);
  client.stop();
  server.stop();
}

namespace {

/// Emits a back-to-back burst of `burst` IMU samples numbered 0..burst-1 once
/// the client's stream is attached, while the client asks for `queue_size`.
/// Returns the sequence numbers received (bounded wait for the last one).
std::vector<uint32_t> imuBurst(const std::string &address, uint32_t queue_size,
                               uint32_t burst) {
  auto feed = std::make_shared<FeedSensor>();
  msensor::SensorsServer server({.imu = feed}, {.listen_address = address});
  server.start();
  msensor::SensorsRemoteClient client(address, {.imu_queue_size = queue_size});

  std::mutex m;
  std::condition_variable cv;
  std::vector<uint32_t> seqs;
  client.setImuCallback([&](const msensor::IMUData &imu) {
    std::lock_guard lock(m);
    seqs.push_back(imu.header.sequence_number);
    cv.notify_all();
  });
  client.start();
  for (int i = 0; i < 500 && !feed->hasImuConsumer(); ++i) {
    std::this_thread::sleep_for(10ms); // polling for the stream to attach
  }
  EXPECT_TRUE(feed->hasImuConsumer());

  for (uint32_t i = 0; i < burst; ++i) {
    msensor::IMUData imu{};
    imu.header = {1'000'000'000ULL + i, i};
    feed->push(imu);
  }
  {
    // The newest sample is always delivered, so wait for it.
    std::unique_lock lock(m);
    EXPECT_TRUE(cv.wait_for(
        lock, 10s, [&] { return !seqs.empty() && seqs.back() == burst - 1; }));
  }
  client.stop();
  server.stop();
  std::lock_guard lock(m);
  return seqs;
}

} // namespace

// The request's max_queued_samples reaches the reactor: a burst far faster
// than the wire is received whole and in order when the queue is deep enough.
TEST(ClientServerContent, ImuBurstArrivesCompleteWithADeepQueue) {
  constexpr uint32_t kBurst = 400;
  const auto seqs = imuBurst("127.0.0.1:50077", kBurst, kBurst);
  ASSERT_EQ(seqs.size(), kBurst);
  for (uint32_t i = 0; i < kBurst; ++i) {
    ASSERT_EQ(seqs[i], i);
  }
}

TEST(SensorsServerTest, WaitBlocksUntilStop) {
  msensor::SensorsServer server({}, {.listen_address = "127.0.0.1:50072"});
  server.start();
  std::atomic<bool> returned{false};
  std::thread waiter([&] {
    server.wait();
    returned.store(true);
  });
  std::this_thread::sleep_for(100ms);
  EXPECT_FALSE(returned.load());
  server.stop();
  waiter.join();
  EXPECT_TRUE(returned.load());
}

TEST(SensorsServerTest, StartThrowsWhenTheAddressCannotBeBound) {
  msensor::SensorsServer server(
      {}, {.listen_address = "203.0.113.1:50073"}); // not a local address
  EXPECT_THROW(server.start(), std::runtime_error);
  server.stop(); // still safe
}

TEST(SensorsServerTest, ServesASingleSensor) {
  const std::string address = "127.0.0.1:50074";
  auto lidar = std::make_shared<msensor::SimLidar>(true);
  lidar->startSampling();
  msensor::SensorsServer server({.lidar = lidar}, {.listen_address = address});
  server.start();
  msensor::SensorsRemoteClient client(address);

  std::mutex m;
  std::condition_variable cv;
  bool got_scan = false;
  client.setScanCallback([&](const msensor::Scan3DI &) {
    std::lock_guard lock(m);
    got_scan = true;
    cv.notify_all();
  });
  client.start();
  {
    std::unique_lock lock(m);
    EXPECT_TRUE(cv.wait_for(lock, 5s, [&] { return got_scan; }));
  }
  client.stop();
  server.stop();
  lidar->stopSampling();
}

namespace {

/// Serves a SimCamera at the given JPEG quality and returns the size of the
/// first frame's image_data received over a real stream.
size_t firstFrameBytes(const std::string &address, int quality) {
  auto camera = std::make_shared<msensor::SimCamera>(quality);
  camera->startSampling();
  msensor::SensorsServer server({.camera = camera},
                                {.listen_address = address});
  server.start();

  auto stub = sensors::CameraService::NewStub(
      grpc::CreateChannel(address, grpc::InsecureChannelCredentials()));
  grpc::ClientContext context;
  context.set_deadline(std::chrono::system_clock::now() + 10s);
  sensors::CameraStreamRequest request;
  auto reader = stub->getCameraFrame(&context, request);
  sensors::CameraStreamReply reply;
  size_t bytes = 0;
  if (reader->Read(&reply)) {
    bytes = reply.image_data().size();
  }
  context.TryCancel();
  reader->Finish();
  server.stop();
  camera->stopSampling();
  return bytes;
}

} // namespace

TEST(SensorsServerTest, CameraJpegQualityShrinksEncodedFrames) {
  const size_t low = firstFrameBytes("127.0.0.1:50075", 10);
  const size_t high = firstFrameBytes("127.0.0.1:50076", 95);
  EXPECT_GT(low, 0u);
  EXPECT_GT(high, 0u);
  EXPECT_LT(low, high);
}

namespace {

/// Pushes the sequence numbers one by one and waits for each to reach the
/// client, so the client's queue never decides what arrives.
void pushImuSequence(FeedSensor &feed, std::mutex &m,
                     std::condition_variable &cv,
                     const std::vector<uint32_t> &delivered,
                     std::initializer_list<uint32_t> numbers) {
  size_t expected;
  {
    std::lock_guard lock(m);
    expected = delivered.size();
  }
  for (const uint32_t seq : numbers) {
    msensor::IMUData imu{};
    imu.header = {1'000'000'000ULL + seq, seq};
    feed.push(imu);
    ++expected;
    std::unique_lock lock(m);
    ASSERT_TRUE(
        cv.wait_for(lock, 5s, [&] { return delivered.size() >= expected; }));
  }
}

} // namespace

// The client counts gaps in the sequence numbers of each stream and still
// delivers every sample, in order.
TEST(SensorsServerTest,
     ClientCountsSequenceGapsPerStreamAndDeliversEverything) {
  const std::string address = "127.0.0.1:50082";
  auto feed = std::make_shared<FeedSensor>();
  msensor::SensorsServer server({.imu = feed, .lidar = feed},
                                {.listen_address = address});
  server.start();
  msensor::SensorsRemoteClient mutable_client(
      address, {.scan_queue_size = 64, .imu_queue_size = 64});
  const msensor::SensorsRemoteClient &client = mutable_client; // const getters

  std::mutex m;
  std::condition_variable cv;
  std::vector<uint32_t> imus, scans;
  mutable_client.setImuCallback([&](const msensor::IMUData &imu) {
    std::lock_guard lock(m);
    imus.push_back(imu.header.sequence_number);
    cv.notify_all();
  });
  mutable_client.setScanCallback([&](const msensor::Scan3DI &scan) {
    std::lock_guard lock(m);
    scans.push_back(scan.header.sequence_number);
    cv.notify_all();
  });
  EXPECT_EQ(client.lostScans(), 0U);
  EXPECT_EQ(client.lostImuSamples(), 0U);
  mutable_client.start();
  for (int i = 0;
       i < 500 && !(feed->hasImuConsumer() && feed->hasScanConsumer()); ++i) {
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_TRUE(feed->hasImuConsumer());
  ASSERT_TRUE(feed->hasScanConsumer());

  // First number (100) means nothing; 100 -> 103 loses 2; 103 -> 104 nothing;
  // 104 -> 0xFFFFFFFE is too big a leap to tell from a restart; then the wrap
  // 0xFFFFFFFF -> 0 loses nothing and 0 -> 3 loses 2; 3 -> 1 is a restart;
  // 1 -> 5 loses 3.
  const std::vector<uint32_t> sent{100, 103, 104, 0xFFFFFFFEU, 0xFFFFFFFFU, 0,
                                   3,   1,   5};
  for (size_t i = 0; i < sent.size(); ++i) {
    msensor::IMUData imu{};
    imu.header = {1'000'000'000ULL + sent[i], sent[i]};
    feed->push(imu);
    std::unique_lock lock(m);
    ASSERT_TRUE(cv.wait_for(lock, 5s, [&] { return imus.size() > i; }));
  }
  for (const uint32_t seq :
       {7U, 8U, 12U}) { // the scan stream has its own count
    auto scan = makeScan(seq, 3);
    feed->push(scan);
    std::unique_lock lock(m);
    const size_t want = scans.size() + 1;
    ASSERT_TRUE(cv.wait_for(lock, 5s, [&] { return scans.size() >= want; }));
  }

  EXPECT_EQ(client.lostImuSamples(), 2U + 2U + 3U);
  EXPECT_EQ(client.lostScans(), 3U);
  {
    std::lock_guard lock(m);
    EXPECT_EQ(imus, sent); // counting changed nothing about delivery
    EXPECT_EQ(scans, (std::vector<uint32_t>{7, 8, 12}));
  }
  mutable_client.stop();
  server.stop();
}

// A reconnect starts a new stream: its first number is not compared with the
// last number of the previous connection.
TEST(SensorsServerTest, ReconnectStartsANewSequenceStream) {
  const std::string address = "127.0.0.1:50083";
  msensor::SensorsRemoteClient client(address, {.imu_queue_size = 64});
  std::mutex m;
  std::condition_variable cv;
  std::vector<uint32_t> imus;
  client.setImuCallback([&](const msensor::IMUData &imu) {
    std::lock_guard lock(m);
    imus.push_back(imu.header.sequence_number);
    cv.notify_all();
  });
  client.start();

  const auto session = [&](std::initializer_list<uint32_t> numbers) {
    auto feed = std::make_shared<FeedSensor>();
    msensor::SensorsServer server({.imu = feed}, {.listen_address = address});
    server.start();
    // The client reconnects after a second.
    for (int i = 0; i < 600 && !feed->hasImuConsumer(); ++i) {
      std::this_thread::sleep_for(10ms);
    }
    ASSERT_TRUE(feed->hasImuConsumer());
    pushImuSequence(*feed, m, cv, imus, numbers);
    server.stop();
  };
  session({10, 11, 12});
  EXPECT_EQ(client.lostImuSamples(), 0U);
  // Without a reset, 12 -> 500 would count 487 samples.
  session({500, 501, 503});
  EXPECT_EQ(client.lostImuSamples(), 1U);
  client.stop();
  EXPECT_EQ(imus, (std::vector<uint32_t>{10, 11, 12, 500, 501, 503}));
}

// linkUp() tells a connected but silent server (a paused playback) from a dead
// one, and the sample ages tell silence from a stream that delivers.
TEST(SensorsServerTest, ClientReportsLinkAndSampleAges) {
  const std::string address = "127.0.0.1:50085";
  const auto wait_for = [](auto &&condition, std::chrono::milliseconds limit) {
    for (auto waited = 0ms; waited < limit; waited += 10ms) {
      if (condition()) {
        return true;
      }
      std::this_thread::sleep_for(10ms);
    }
    return condition();
  };

  msensor::SensorsRemoteClient client(address, {.imu_queue_size = 64});
  EXPECT_EQ(client.address(), address);
  EXPECT_FALSE(client.linkUp());
  EXPECT_FALSE(client.lastScanAge().has_value());
  EXPECT_FALSE(client.lastImuAge().has_value());

  std::atomic<int> scans{0};
  std::atomic<int> imus{0};
  client.setScanCallback([&](const msensor::Scan3DI &) { ++scans; });
  client.setImuCallback([&](const msensor::IMUData &) { ++imus; });
  client.start();
  // No server yet: still down, no samples.
  std::this_thread::sleep_for(200ms);
  EXPECT_FALSE(client.linkUp());

  auto feed = std::make_shared<FeedSensor>();
  {
    msensor::SensorsServer server({.imu = feed, .lidar = feed},
                                  {.listen_address = address});
    server.start();

    // Connected, but the server sends nothing: link up, no ages.
    ASSERT_TRUE(wait_for([&] { return client.linkUp(); }, 6000ms));
    EXPECT_FALSE(client.lastScanAge().has_value());
    EXPECT_FALSE(client.lastImuAge().has_value());

    ASSERT_TRUE(wait_for(
        [&] { return feed->hasScanConsumer() && feed->hasImuConsumer(); },
        6000ms));
    feed->push(makeScan(0, 4));
    msensor::IMUData imu{};
    imu.header = {1'000'000'000ULL, 0};
    feed->push(imu);
    ASSERT_TRUE(wait_for([&] { return scans == 1 && imus == 1; }, 5000ms));

    ASSERT_TRUE(client.lastScanAge().has_value());
    ASSERT_TRUE(client.lastImuAge().has_value());
    EXPECT_LT(*client.lastScanAge(), 2000ms);
    EXPECT_LT(*client.lastImuAge(), 2000ms);

    // The ages grow while the server is silent.
    std::this_thread::sleep_for(300ms);
    EXPECT_GE(*client.lastScanAge(), 250ms);
    EXPECT_GE(*client.lastImuAge(), 250ms);
    EXPECT_TRUE(client.linkUp());
    server.stop();
  }

  // The server is gone: the link goes down; the last sample times stay.
  EXPECT_TRUE(wait_for([&] { return !client.linkUp(); }, 6000ms));
  EXPECT_TRUE(client.lastScanAge().has_value());
  client.stop();
}

namespace {

/// A recording with three frames (or none) between IMU samples.
std::filesystem::path writeCameraRecording(bool frames) {
  const auto path = std::filesystem::temp_directory_path() /
                    ("msensor_grpc_camera_" + std::to_string(::getpid()) +
                     (frames ? "_on" : "_off") + ".pbscan");
  msensor::ScanRecorder recorder(std::make_shared<msensor::File>());
  recorder.start(path.string());
  for (uint32_t i = 0; i < 3; ++i) {
    msensor::IMUData imu{};
    imu.header = {1'000'000'000ULL + i * 100'000'000ULL, i};
    recorder.record(imu);
    if (frames) {
      sensors::CameraStreamReply frame;
      frame.mutable_header()->set_timestamp(imu.header.timestamp + 1'000'000);
      // A gap after the first: one frame "lost".
      frame.mutable_header()->set_sequence_number(i == 0 ? 0 : i + 1);
      frame.set_encoding(sensors::CameraEncoding::MJPEG);
      frame.set_image_data("frame " + std::to_string(i));
      recorder.record(frame);
    }
  }
  return path;
}

} // namespace

TEST(SensorsServerTest, PlaybackServesTheRecordedFramesToACameraClient) {
  const std::string address = "127.0.0.1:50086";
  const auto path = writeCameraRecording(true);
  auto driver =
      std::make_shared<msensor::RecordingSensorDriver>(path, 1.0, true);
  auto camera = std::make_shared<msensor::RecordingCamera>(driver);
  msensor::SensorsServer server(
      {.camera = camera, .imu = driver, .lidar = nullptr},
      {.listen_address = address});
  server.start();
  driver->startSampling(); // paused until the client is there

  msensor::SensorsRemoteClient client(
      address,
      {.frame_queue_size = 8, .lidar = false, .imu = false, .camera = true});
  std::mutex m;
  std::condition_variable cv;
  std::vector<msensor::CameraFrame> got;
  client.setFrameCallback([&](msensor::CameraFrame frame) {
    std::lock_guard lock(m);
    got.push_back(std::move(frame));
    cv.notify_all();
  });
  client.start();
  // Nothing tells when the server has subscribed the client: give the local
  // connection ample time before playing.
  std::this_thread::sleep_for(500ms);
  driver->setPaused(false);
  {
    std::unique_lock lock(m);
    ASSERT_TRUE(cv.wait_for(lock, 10s, [&] { return got.size() >= 3; }));
  }
  client.stop();
  driver->stopSampling();
  server.stop();

  ASSERT_EQ(got.size(), 3U);
  for (uint32_t i = 0; i < 3; ++i) {
    EXPECT_EQ(std::string(got[i].jpeg.begin(), got[i].jpeg.end()),
              "frame " + std::to_string(i));
    EXPECT_EQ(got[i].header.timestamp, 1'001'000'000ULL + i * 100'000'000ULL);
    EXPECT_EQ(got[i].header.sequence_number, i == 0 ? 0 : i + 1);
  }
  EXPECT_EQ(client.lostFrames(), 1U);
  std::filesystem::remove(path);
}

TEST(SensorsServerTest, PlaybackWithoutFramesHasNoCamera) {
  const std::string address = "127.0.0.1:50087";
  const auto path = writeCameraRecording(false);
  auto driver =
      std::make_shared<msensor::RecordingSensorDriver>(path, 0.0, true);
  EXPECT_FALSE(driver->hasCameraFrames());
  msensor::SensorsServer server(
      {.camera = nullptr, .imu = driver, .lidar = nullptr},
      {.listen_address = address});
  server.start();

  auto stub = sensors::CameraService::NewStub(
      grpc::CreateChannel(address, grpc::InsecureChannelCredentials()));
  grpc::ClientContext context;
  context.set_deadline(std::chrono::system_clock::now() + 10s);
  auto reader = stub->getCameraFrame(&context, {});
  sensors::CameraStreamReply reply;
  EXPECT_FALSE(reader->Read(&reply));
  EXPECT_EQ(reader->Finish().error_code(), grpc::StatusCode::UNAVAILABLE);

  // The remote client says so once and keeps quiet; the IMU, which is there but
  // paused, is none of its business.
  const WarningLog log;
  msensor::SensorsRemoteClient client(address,
                                      {.lidar = false, .camera = true});
  client.start();
  std::this_thread::sleep_for(2500ms);
  client.stop();
  EXPECT_THAT(log.get(), testing::ElementsAre(testing::HasSubstr("no camera")));
  server.stop();
  std::filesystem::remove(path);
}

// The camera needs much bandwidth and keeps the server's camera running, so a
// client streams it only if asked to. Each stream is selected on its own.
TEST(SensorsServerTest, ClientOpensOnlyTheSelectedStreams) {
  const std::string address = "127.0.0.1:50084";
  auto feed = std::make_shared<FeedSensor>();
  msensor::SensorsServer server({.camera = feed, .imu = feed, .lidar = feed},
                                {.listen_address = address});
  server.start();
  {
    msensor::SensorsRemoteClient client(address);
    const WarningLog log;
    client.setFrameCallback([](const msensor::CameraFrame &) {});
    EXPECT_THAT(log.get(), testing::ElementsAre(testing::HasSubstr("camera")));
    client.start();
    ASSERT_TRUE(eventually(
        [&] { return feed->hasScanConsumer() && feed->hasImuConsumer(); }));
    std::this_thread::sleep_for(100ms);
    EXPECT_FALSE(feed->hasFrameConsumer());
    EXPECT_FALSE(client.isOpened());
  }
  ASSERT_TRUE(eventually(
      [&] { return !feed->hasScanConsumer() && !feed->hasImuConsumer(); }));
  {
    msensor::SensorsRemoteClient client(
        address, {.lidar = false, .imu = false, .camera = true});
    client.start();
    ASSERT_TRUE(eventually([&] { return feed->hasFrameConsumer(); }));
    std::this_thread::sleep_for(100ms);
    EXPECT_FALSE(feed->hasScanConsumer());
    EXPECT_FALSE(feed->hasImuConsumer());
    EXPECT_TRUE(client.isOpened());
  }
  server.stop();
}

// The streams share a connection but neither a thread nor their flow control:
// while the consumer of the frames is stuck, with far more of them on their way
// than gRPC buffers, the other streams go on.
TEST(SensorsServerTest, AStuckFrameConsumerDoesNotHoldUpTheOtherStreams) {
  const std::string address = "127.0.0.1:50089";
  auto feed = std::make_shared<FeedSensor>();
  msensor::SensorsServer server({.camera = feed, .imu = feed, .lidar = feed},
                                {.listen_address = address});
  server.start();
  std::atomic<bool> stuck{true};
  std::atomic<int> frames{0}, scans{0}, imus{0};
  msensor::SensorsRemoteClient client(address, {.scan_queue_size = 64,
                                                .imu_queue_size = 4000,
                                                .frame_queue_size = 8,
                                                .camera = true});
  client.setFrameCallback([&](const msensor::CameraFrame &) {
    ++frames;
    stuck.wait(true);
  });
  client.setScanCallback([&](const msensor::Scan3DI &) { ++scans; });
  client.setImuCallback([&](const msensor::IMUData &) { ++imus; });
  client.start();
  EXPECT_TRUE(eventually([&] {
    return feed->hasFrameConsumer() && feed->hasScanConsumer() &&
           feed->hasImuConsumer();
  }));

  for (uint32_t i = 0; i < 8; ++i) {
    feed->push(makeFrame(i, 4 * 1024 * 1024));
  }
  EXPECT_TRUE(eventually([&] { return frames == 1; }));
  std::this_thread::sleep_for(200ms); // until the frames back up
  for (uint32_t i = 0; i < 200; ++i) {
    feed->push(makeImu(i));
    if (i % 20 == 0) {
      feed->push(makeScan(i / 20, 9600));
    }
  }
  EXPECT_TRUE(eventually([&] { return imus == 200 && scans == 10; }));
  EXPECT_EQ(frames, 1);

  stuck = false; // before stop(), which waits for the callback
  stuck.notify_all();
  client.stop();
  server.stop();
}

// start() on a running client changes nothing, and a stopped one starts again.
TEST(SensorsServerTest, ClientCanBeRestarted) {
  const std::string address = "127.0.0.1:50090";
  auto feed = std::make_shared<FeedSensor>();
  msensor::SensorsServer server({.imu = feed}, {.listen_address = address});
  server.start();
  std::mutex m;
  std::condition_variable cv;
  std::vector<uint32_t> imus;
  msensor::SensorsRemoteClient client(address,
                                      {.imu_queue_size = 64, .lidar = false});
  client.setImuCallback([&](const msensor::IMUData &imu) {
    std::lock_guard lock(m);
    imus.push_back(imu.header.sequence_number);
    cv.notify_all();
  });
  client.stop(); // not started: no-op
  client.start();
  client.start();
  ASSERT_TRUE(eventually([&] { return feed->hasImuConsumer(); }));
  pushImuSequence(*feed, m, cv, imus, {0, 1, 2});

  client.stop();
  ASSERT_TRUE(eventually([&] { return !feed->hasImuConsumer(); }));
  client.start();
  ASSERT_TRUE(eventually([&] { return feed->hasImuConsumer(); }));
  pushImuSequence(*feed, m, cv, imus, {10, 11});
  client.stop();
  server.stop();
  EXPECT_EQ(imus, (std::vector<uint32_t>{0, 1, 2, 10, 11}));
  EXPECT_EQ(client.lostImuSamples(), 0U); // a restart is a new stream
}

namespace {

/// Notes the connection each call comes from, and ends the call.
class PeerLog {
public:
  grpc::Status note(const grpc::ServerContext &context) {
    std::lock_guard lock(m_);
    peers_.push_back(context.peer());
    return grpc::Status::OK;
  }
  std::vector<std::string> get() const {
    std::lock_guard lock(m_);
    return peers_;
  }

private:
  mutable std::mutex m_;
  std::vector<std::string> peers_;
};

struct LidarPeers : sensors::LidarService::Service {
  explicit LidarPeers(PeerLog &peers) : log(peers) {}
  grpc::Status
  getLidarScan(grpc::ServerContext *context,
               const sensors::LidarStreamRequest *,
               grpc::ServerWriter<sensors::PointCloud3> *) override {
    return log.note(*context);
  }
  PeerLog &log;
};

struct CameraPeers : sensors::CameraService::Service {
  explicit CameraPeers(PeerLog &peers) : log(peers) {}
  grpc::Status
  getCameraFrame(grpc::ServerContext *context,
                 const sensors::CameraStreamRequest *,
                 grpc::ServerWriter<sensors::CameraStreamReply> *) override {
    return log.note(*context);
  }
  PeerLog &log;
};

} // namespace

// The streams of one client share a connection; another client to the same
// server has its own, which a consumer can rely on to keep them apart.
TEST(SensorsServerTest, EachClientHasOneConnectionOfItsOwn) {
  const std::string address = "127.0.0.1:50091";
  PeerLog log;
  LidarPeers lidar(log);
  CameraPeers camera(log);
  grpc::ServerBuilder builder;
  builder.AddListeningPort(address, grpc::InsecureServerCredentials());
  builder.RegisterService(&lidar);
  builder.RegisterService(&camera);
  const auto server = builder.BuildAndStart();
  ASSERT_NE(server, nullptr);

  const msensor::RemoteClientOptions options{.imu = false, .camera = true};
  msensor::SensorsRemoteClient first(address, options);
  first.start();
  ASSERT_TRUE(eventually([&] { return log.get().size() >= 2; }));
  EXPECT_EQ(log.get()[0], log.get()[1]);

  msensor::SensorsRemoteClient second(address, options);
  second.start();
  EXPECT_TRUE(eventually([&] {
    const auto peers = log.get();
    return std::set<std::string>(peers.begin(), peers.end()).size() == 2;
  }));
  first.stop();
  second.stop();
  server->Shutdown();
}
