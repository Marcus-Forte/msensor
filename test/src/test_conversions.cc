#include "msensor/conversions/camera_conversions.hh"
#include "msensor/conversions/lidar_imu_conversions.hh"
#include "msensor/conversions/wheel_odometry_conversions.hh"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace {

msensor::Scan3DI makeScan(size_t points, uint32_t seed) {
  std::mt19937 gen(seed);
  std::uniform_real_distribution<float> coord(-50.0F, 50.0F);
  std::uniform_int_distribution<int> reflectivity(0, 255);
  msensor::Scan3DI scan;
  scan.header.timestamp = 1'700'000'000'000'000'000ULL + seed;
  scan.header.sequence_number = seed;
  scan.points.resize(points);
  for (auto &p : scan.points) {
    p.x = coord(gen);
    p.y = coord(gen);
    p.z = coord(gen);
    p.intensity = static_cast<float>(reflectivity(gen));
  }
  return scan;
}

/// Bitwise equality, so -0.0 vs 0.0 or NaN payloads would be caught too.
void expectSameScan(const msensor::Scan3DI &expected,
                    const msensor::Scan3DI &actual) {
  EXPECT_EQ(actual.header.timestamp, expected.header.timestamp);
  EXPECT_EQ(actual.header.sequence_number, expected.header.sequence_number);
  ASSERT_EQ(actual.points.size(), expected.points.size());
  if (!expected.points.empty()) { // memcmp(nullptr, ...) is undefined
    EXPECT_EQ(std::memcmp(actual.points.data(), expected.points.data(),
                          expected.points.size() * sizeof(msensor::Point3I)),
              0);
  }
}

void expectColumns(const msensor::Scan3DI &scan,
                   const sensors::PointCloud3 &msg) {
  EXPECT_EQ(msg.header().timestamp(), scan.header.timestamp);
  EXPECT_EQ(msg.header().sequence_number(), scan.header.sequence_number);
  ASSERT_EQ(msg.x_size(), static_cast<int>(scan.points.size()));
  ASSERT_EQ(msg.y_size(), msg.x_size());
  ASSERT_EQ(msg.z_size(), msg.x_size());
  ASSERT_EQ(msg.intensity_size(), msg.x_size());
  EXPECT_EQ(msg.r_size(), 0);
  EXPECT_EQ(msg.g_size(), 0);
  EXPECT_EQ(msg.b_size(), 0);
  for (int i = 0; i < msg.x_size(); ++i) {
    const auto &p = scan.points[static_cast<size_t>(i)];
    ASSERT_EQ(msg.x(i), p.x) << "point " << i;
    ASSERT_EQ(msg.y(i), p.y) << "point " << i;
    ASSERT_EQ(msg.z(i), p.z) << "point " << i;
    ASSERT_EQ(msg.intensity(i), static_cast<uint32_t>(p.intensity))
        << "point " << i;
  }
}

} // namespace

// Sizes cover the empty scan, the scalar tail of the vectorised loop (sizes
// that are not a multiple of the vector width), one Mid360 scan (100 packets
// of 96 points) and a dense cloud.
class ScanConversion : public ::testing::TestWithParam<size_t> {};

TEST_P(ScanConversion, ToProtobufFillsEveryColumn) {
  const auto scan = makeScan(GetParam(), 7);
  sensors::PointCloud3 msg;
  msensor::toProtobuf(scan, msg);
  expectColumns(scan, msg);
}

TEST_P(ScanConversion, RoundTripIsBitExact) {
  const auto scan = makeScan(GetParam(), 11);
  sensors::PointCloud3 msg;
  msensor::toProtobuf(scan, msg);
  expectSameScan(scan, msensor::fromProtobuf(msg));
}

TEST_P(ScanConversion, RoundTripSurvivesSerialization) {
  const auto scan = makeScan(GetParam(), 13);
  sensors::PointCloud3 msg;
  msensor::toProtobuf(scan, msg);
  sensors::PointCloud3 parsed;
  ASSERT_TRUE(parsed.ParseFromString(msg.SerializeAsString()));
  expectSameScan(scan, msensor::fromProtobuf(parsed));
}

INSTANTIATE_TEST_SUITE_P(Sizes, ScanConversion,
                         ::testing::Values(0, 1, 2, 3, 4, 5, 7, 8, 15, 17, 2000,
                                           9600, 100003));

TEST(ScanConversionReuse, ReusedMessageHoldsOnlyTheLatestScan) {
  sensors::PointCloud3 msg;
  const auto big = makeScan(9600, 1);
  const auto small = makeScan(5, 2);
  const auto empty = makeScan(0, 3);

  msensor::toProtobuf(big, msg);
  expectColumns(big, msg);
  msensor::toProtobuf(small, msg);
  expectColumns(small, msg);
  msensor::toProtobuf(empty, msg);
  expectColumns(empty, msg);
  msensor::toProtobuf(big, msg);
  expectColumns(big, msg);
}

TEST(ScanConversionReuse, StaleColorAndHeaderFieldsAreCleared) {
  sensors::PointCloud3 msg;
  msg.add_r(1.0F);
  msg.add_g(2.0F);
  msg.add_b(3.0F);
  msg.mutable_header()->set_timestamp(99);
  const auto scan = makeScan(3, 4);
  msensor::toProtobuf(scan, msg);
  expectColumns(scan, msg);
}

TEST(ScanConversionValues, IntensityIsTruncatedToAnInteger) {
  msensor::Scan3DI scan;
  scan.points.push_back({1.5F, -2.25F, 0.0F, 7.9F});
  scan.points.push_back({-0.0F, 3.0F, 1e-30F, 255.0F});
  sensors::PointCloud3 msg;
  msensor::toProtobuf(scan, msg);
  ASSERT_EQ(msg.intensity_size(), 2);
  EXPECT_EQ(msg.intensity(0), 7U);
  EXPECT_EQ(msg.intensity(1), 255U);
  EXPECT_EQ(msg.x(0), 1.5F);
  EXPECT_EQ(msg.y(0), -2.25F);
  EXPECT_TRUE(std::signbit(msg.x(1)));
  EXPECT_EQ(msg.z(1), 1e-30F);
}

TEST(ScanConversionValues, MismatchedColumnsGiveAnEmptyScan) {
  sensors::PointCloud3 msg;
  msg.add_x(1.0F);
  msg.add_y(2.0F);
  msg.add_z(3.0F); // no intensity
  EXPECT_TRUE(msensor::fromProtobuf(msg).points.empty());
}

TEST(ImuConversion, RoundTripIsExact) {
  const msensor::IMUData imu{msensor::Header{123456789012345ULL, 42},
                             0.5F,
                             -9.81F,
                             1e-7F,
                             -0.0F,
                             3.25F,
                             -1.0F};
  sensors::IMUData msg;
  msg.set_ax(100.0F); // stale value must not survive
  msensor::toProtobuf(imu, msg);
  const auto back = msensor::fromProtobuf(msg);
  EXPECT_EQ(back.header.timestamp, imu.header.timestamp);
  EXPECT_EQ(back.header.sequence_number, imu.header.sequence_number);
  EXPECT_EQ(std::memcmp(&back.ax, &imu.ax, 6 * sizeof(float)), 0);
}

namespace {
/// The smallest JPEG header with a frame size: SOI, an APP0 segment and SOF0.
std::vector<uint8_t> jpegHeader(uint16_t width, uint16_t height) {
  const auto hi = [](uint16_t v) { return static_cast<uint8_t>(v >> 8); };
  const auto lo = [](uint16_t v) { return static_cast<uint8_t>(v & 0xFF); };
  return {0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x04, 'x', 'y',
          0xFF, 0xC0, 0x00, 0x0B, 0x08,
          hi(height), lo(height), hi(width), lo(width),
          0x01, 0x01, 0x11, 0x00};
}

msensor::CameraFrame jpegFrame(std::vector<uint8_t> bytes, uint32_t seq) {
  return {{2000U + seq, seq}, std::move(bytes)};
}
} // namespace

TEST(CameraConversion, JpegBytesPassThroughUnchangedWithTheirSize) {
  const auto bytes = jpegHeader(1536, 864);
  sensors::CameraStreamReply reply;
  msensor::toProtobuf(jpegFrame(bytes, 7), reply);
  EXPECT_EQ(reply.encoding(), sensors::CameraEncoding::MJPEG);
  EXPECT_EQ(reply.width(), 1536U);
  EXPECT_EQ(reply.height(), 864U);
  EXPECT_EQ(reply.header().timestamp(), 2007U);
  EXPECT_EQ(reply.header().sequence_number(), 7U);
  EXPECT_EQ(reply.image_data(), std::string(bytes.begin(), bytes.end()));
}

TEST(CameraConversion, InvalidJpegBytesPassThroughWithoutSize) {
  const std::vector<std::vector<uint8_t>> cases = {
      {0x00},
      {0xFF, 0xD8},                          // SOI only
      {0xFF, 0xD8, 0xFF},                    // truncated marker
      {0xFF, 0xD8, 0xFF, 0xE0, 0x00},        // truncated length
      {0xFF, 0xD8, 0xFF, 0xE0, 0xFF, 0xFF},  // segment runs past the end
      {0xFF, 0xD8, 0xFF, 0xC0, 0x00, 0x11, 0x08, 0x00}, // truncated SOF
      {0xFF, 0xD8, 0xFF, 0xC0, 0x00, 0x01},  // bogus SOF length
      {0xFF, 0xD8, 0xFF, 0xC4, 0x00, 0x04, 0x00, 0x00}, // DHT is not a SOF
      {'n', 'o', 't', ' ', 'a', ' ', 'j', 'p', 'e', 'g'},
  };
  for (const auto &bytes : cases) {
    sensors::CameraStreamReply reply;
    msensor::toProtobuf(jpegFrame(bytes, 1), reply);
    EXPECT_EQ(reply.encoding(), sensors::CameraEncoding::MJPEG);
    EXPECT_EQ(reply.image_data(), std::string(bytes.begin(), bytes.end()));
    EXPECT_EQ(reply.width(), 0U);
    EXPECT_EQ(reply.height(), 0U);
  }
}

TEST(CameraConversion, FrameWithoutBytesSendsNoStaleImage) {
  sensors::CameraStreamReply reply;
  msensor::toProtobuf(jpegFrame(jpegHeader(32, 16), 1), reply);
  ASSERT_FALSE(reply.image_data().empty());

  msensor::toProtobuf(jpegFrame({}, 9), reply);
  EXPECT_EQ(reply.encoding(), sensors::CameraEncoding::UNKNOWN);
  EXPECT_TRUE(reply.image_data().empty());
  EXPECT_EQ(reply.width(), 0U);
  EXPECT_EQ(reply.header().sequence_number(), 9U);
}

// Through the wire bytes and back, bit for bit: the doubles must not pass
// through a float, and a reused message must not keep old values.
TEST(WheelOdometryConversion, RoundTripIsBitExact) {
  const std::vector<msensor::WheelOdometry> samples{
      {{1'700'000'000'123'456'789ULL, 0xFFFFFFFFU},
       1234.000000001,
       -0.1,
       1.0e4 / 3.0, // many turns: yaw is not wrapped
       0.1F,
       -0.2F,
       0.3F},
      {{1, 1}, std::numeric_limits<double>::denorm_min(), -0.0,
       std::numeric_limits<double>::max(), -0.0F,
       std::numeric_limits<float>::denorm_min(), 0.0F},
      {}, // all zero
  };
  sensors::WheelOdometry msg; // reused
  for (const auto &in : samples) {
    msensor::toProtobuf(in, msg);
    sensors::WheelOdometry received;
    ASSERT_TRUE(received.ParseFromString(msg.SerializeAsString()));
    const msensor::WheelOdometry out = msensor::fromProtobuf(received);
    EXPECT_EQ(out.header.timestamp, in.header.timestamp);
    EXPECT_EQ(out.header.sequence_number, in.header.sequence_number);
    EXPECT_EQ(std::memcmp(&out.x, &in.x, 3 * sizeof(double)), 0);
    EXPECT_EQ(std::memcmp(&out.vx, &in.vx, 3 * sizeof(float)), 0);
  }
}
