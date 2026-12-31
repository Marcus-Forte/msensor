#include "IFileMock.hh"
#include "msensor/conversions/camera_conversions.hh"
#include "msensor/conversions/lidar_imu_conversions.hh"
#include "msensor/file/file.hh"
#include "msensor/log/log.hh"
#include "msensor/recorder/scan_player.hh"
#include "msensor/recorder/scan_recorder.hh"
#include "recording.pb.h"
#include <gtest/gtest.h>

#include <cstring>
#include <filesystem>
#include <fstream>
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

    EXPECT_CALL(*file_mock_, close()); // from destructor
  }

protected:
  std::shared_ptr<ScanRecorder> recorder_;
  std::shared_ptr<testing::StrictMock<IFileMock>> file_mock_;
};

TEST_F(TestRecorder, start) {
  EXPECT_CALL(*file_mock_, open(testing::_));

  recorder_->start();
}

namespace {
/// Collects what a recorder writes: each write() call and the concatenation.
struct Captured {
  std::vector<std::string> writes;
  std::string all;
  int flushes = 0;
};

void captureWrites(IFileMock &mock, Captured &out) {
  EXPECT_CALL(mock, write(_, _))
      .WillRepeatedly([&out](const char *data, size_t size) {
        out.writes.emplace_back(data, size);
        out.all.append(data, size);
      });
  EXPECT_CALL(mock, flush()).WillRepeatedly([&out] { ++out.flushes; });
}

/// The entry is a native-endian uint64 byte count, then that many bytes.
void expectFramedEntry(const Captured &c, size_t payload_size) {
  ASSERT_EQ(c.writes.size(), 2U);
  ASSERT_EQ(c.writes[0].size(), sizeof(uint64_t));
  uint64_t prefix;
  std::memcpy(&prefix, c.writes[0].data(), sizeof(prefix));
  EXPECT_EQ(prefix, payload_size);
  EXPECT_EQ(c.writes[1].size(), payload_size);
  EXPECT_EQ(c.flushes, 1);
}
} // namespace

TEST_F(TestRecorder, record_scan) {
  EXPECT_CALL(*file_mock_, open(testing::_));
  Captured captured;
  captureWrites(*file_mock_, captured);
  auto scan = Scan3DI{};
  // Add points. Zeros may not be serialized.
  scan.points.emplace_back(1, 2, 3);
  scan.points.emplace_back(1, 2, 3);
  scan.header.timestamp = 10;

  recorder_->start();
  recorder_->record(scan);

  expectFramedEntry(captured, 40);
  sensors::RecordingEntry entry;
  ASSERT_TRUE(entry.ParseFromString(captured.writes[1]));
  ASSERT_TRUE(entry.has_scan());
  EXPECT_EQ(entry.scan().header().timestamp(), 10U);
}

TEST_F(TestRecorder, record_imu) {
  EXPECT_CALL(*file_mock_, open(testing::_));
  Captured captured;
  captureWrites(*file_mock_, captured);
  const auto imu = IMUData{Header{10, 0},
                           1,
                           2,
                           3,
                           4,
                           5,
                           6}; // Add values. Zeros may not be serialized.

  recorder_->start();
  recorder_->record(imu);

  expectFramedEntry(captured, 36); // 1 imu
  sensors::RecordingEntry entry;
  ASSERT_TRUE(entry.ParseFromString(captured.writes[1]));
  ASSERT_TRUE(entry.has_imu());
}

TEST_F(TestRecorder, write_failure_surfaces_from_record) {
  EXPECT_CALL(*file_mock_, open(testing::_));
  EXPECT_CALL(*file_mock_, write(_, _))
      .WillOnce(Throw(std::runtime_error("disk full")));
  recorder_->start();
  EXPECT_THROW(recorder_->record(IMUData{Header{10, 0}, 1, 2, 3, 4, 5, 6}),
               std::runtime_error);
}

TEST_F(TestRecorder, flush_failure_surfaces_from_record) {
  EXPECT_CALL(*file_mock_, open(testing::_));
  EXPECT_CALL(*file_mock_, write(_, _)).Times(2);
  EXPECT_CALL(*file_mock_, flush())
      .WillOnce(Throw(std::runtime_error("disk full")));
  recorder_->start();
  EXPECT_THROW(recorder_->record(IMUData{Header{10, 0}, 1, 2, 3, 4, 5, 6}),
               std::runtime_error);
}
TEST_F(TestRecorder, records_nothing_before_start_or_after_stop) {
  // StrictMock: any write()/flush() call would fail the test.
  recorder_->record(Scan3DI{});
  recorder_->record(IMUData{});

  EXPECT_CALL(*file_mock_, open(testing::_));
  // From stop(); the fixture expects the destructor's close().
  EXPECT_CALL(*file_mock_, close()).RetiresOnSaturation();
  recorder_->start("unused.pbscan");
  recorder_->stop();
  recorder_->record(Scan3DI{});
  recorder_->record(IMUData{});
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

TEST(FileTest, WriteAndFlushToFullDeviceThrow) {
  if (!std::filesystem::exists("/dev/full")) {
    GTEST_SKIP() << "/dev/full not available";
  }
  File file;
  file.open("/dev/full");
  // Buffered: the failure may show on write() or only on flush().
  EXPECT_THROW(
      {
        file.write("x", 1);
        file.flush();
      },
      std::runtime_error);
  // The stream stays failed.
  EXPECT_THROW(file.write("x", 1), std::runtime_error);
  EXPECT_THROW(file.flush(), std::runtime_error);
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

/// Counts the warnings logged while it lives.
class Warnings {
public:
  Warnings() {
    msensor::log::setSink(
        [this](msensor::log::Level level, std::string_view message) {
          if (level == msensor::log::Level::warn) {
            ++count;
            last = message;
          }
        });
  }
  ~Warnings() { msensor::log::setSink({}); }
  int count = 0;
  std::string last;
};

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
  Warnings logged;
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
  Warnings logged;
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
  Warnings logged;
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
