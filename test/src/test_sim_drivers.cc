#include "msensor/camera/sim_camera.hh"
#include "msensor/lidar/sim_lidar.hh"
#include "msensor/wheel_odometry/sim_wheel_odometry.hh"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <mutex>
#include <numbers>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

namespace {

/// First `count` sequence numbers a fresh SimCamera produces.
std::vector<uint32_t> firstCameraSequenceNumbers(size_t count) {
  msensor::SimCamera camera;
  std::mutex m;
  std::condition_variable cv;
  std::vector<uint32_t> seqs;
  camera.setFrameCallback([&](msensor::CameraFrame frame) {
    std::lock_guard lock(m);
    if (seqs.size() < count) {
      seqs.push_back(frame.header.sequence_number);
    }
    cv.notify_all();
  });
  camera.startSampling();
  {
    std::unique_lock lock(m);
    EXPECT_TRUE(cv.wait_for(lock, 5s, [&] { return seqs.size() >= count; }));
  }
  camera.stopSampling();
  return seqs;
}

/// Starts `driver` with no consumer, waits several periods, installs a
/// callback via `setCallback` and returns the first `count` samples delivered
/// (as `value(sample)`).
template <class Driver, class Sample, class SetCb, class Value>
auto collectAfterIdle(Driver &driver, size_t count, SetCb setCallback,
                      Value value) {
  std::mutex m;
  std::condition_variable cv;
  std::vector<decltype(value(std::declval<const Sample &>()))> out;
  driver.startSampling();
  std::this_thread::sleep_for(300ms); // many periods with no consumer
  setCallback([&](Sample sample) {
    std::lock_guard lock(m);
    if (out.size() < count) {
      out.push_back(value(sample));
    }
    cv.notify_all();
  });
  {
    std::unique_lock lock(m);
    EXPECT_TRUE(cv.wait_for(lock, 30s, [&] { return out.size() >= count; }));
  }
  setCallback({});
  driver.stopSampling();
  return out;
}

} // namespace

TEST(SimCamera, NoFramesProducedWithoutConsumer) {
  msensor::SimCamera camera;
  const auto seqs = collectAfterIdle<msensor::SimCamera, msensor::CameraFrame>(
      camera, 3,
      [&](msensor::SimCamera::FrameCallback cb) {
        camera.setFrameCallback(std::move(cb));
      },
      [](const msensor::CameraFrame &f) { return f.header.sequence_number; });
  EXPECT_EQ(seqs, (std::vector<uint32_t>{0, 1, 2}));
}

TEST(SimCamera, FramesAreIndependentCopies) {
  msensor::SimCamera camera;
  std::mutex m;
  std::condition_variable cv;
  std::vector<msensor::CameraFrame> frames;
  camera.setFrameCallback([&](msensor::CameraFrame f) {
    std::lock_guard lock(m);
    if (frames.size() < 2) {
      frames.push_back(std::move(f));
    }
    cv.notify_all();
  });
  camera.startSampling();
  {
    std::unique_lock lock(m);
    ASSERT_TRUE(cv.wait_for(lock, 30s, [&] { return frames.size() >= 2; }));
  }
  camera.setFrameCallback({});
  camera.stopSampling();
  EXPECT_FALSE(frames[0].jpeg.empty());
  EXPECT_NE(frames[0].jpeg.data(), frames[1].jpeg.data());
  EXPECT_EQ(frames[0].jpeg, frames[1].jpeg);
}

TEST(SimLidar, NoScansProducedWithoutConsumer) {
  msensor::SimLidar lidar(false);
  const auto seqs = collectAfterIdle<msensor::SimLidar, msensor::Scan3DI>(
      lidar, 3,
      [&](msensor::ILidar::ScanCallback cb) {
        lidar.setScanCallback(std::move(cb));
      },
      [](const msensor::Scan3DI &s) { return s.header.sequence_number; });
  EXPECT_EQ(seqs, (std::vector<uint32_t>{0, 1, 2}));
}

TEST(SimLidar, SteadyScansAreIdentical) {
  msensor::SimLidar lidar(true);
  const auto scans = collectAfterIdle<msensor::SimLidar, msensor::Scan3DI>(
      lidar, 3,
      [&](msensor::ILidar::ScanCallback cb) {
        lidar.setScanCallback(std::move(cb));
      },
      [](const msensor::Scan3DI &s) { return s; });
  ASSERT_EQ(scans.size(), 3U);
  EXPECT_EQ(scans[0].header.sequence_number, 0U);
  EXPECT_EQ(scans[2].header.sequence_number, 2U);
  ASSERT_FALSE(scans[0].points.empty());
  for (size_t i = 1; i < scans.size(); ++i) {
    ASSERT_EQ(scans[i].points.size(), scans[0].points.size());
    EXPECT_EQ(std::memcmp(scans[i].points.data(), scans[0].points.data(),
                          scans[0].points.size() * sizeof(msensor::Point3I)),
              0);
  }
}

// Sequence numbers are per instance (they used to be a function-local static
// shared by every camera).
TEST(SimCamera, SequenceNumbersStartAtZeroForEachInstance) {
  EXPECT_EQ(firstCameraSequenceNumbers(2), (std::vector<uint32_t>{0, 1}));
  EXPECT_EQ(firstCameraSequenceNumbers(2), (std::vector<uint32_t>{0, 1}));
}

namespace {
/// Checks that moving with `a`'s velocity for the time between the stamps
/// leads from the pose of `a` to that of `b` (exact for constant velocity).
void expectPoseFollowsVelocity(const msensor::WheelOdometry &a,
                               const msensor::WheelOdometry &b, double dt) {
  const double turn = a.yaw_rate * dt;
  ASSERT_NE(turn, 0.0);
  // The body-frame motion of a constant twist, rotated into the odometry frame.
  const double s = std::sin(turn) / a.yaw_rate;
  const double c = (1.0 - std::cos(turn)) / a.yaw_rate;
  const double forward = s * a.vx - c * a.vy;
  const double left = c * a.vx + s * a.vy;
  EXPECT_NEAR(b.x, a.x + std::cos(a.yaw) * forward - std::sin(a.yaw) * left,
              1e-9);
  EXPECT_NEAR(b.y, a.y + std::sin(a.yaw) * forward + std::cos(a.yaw) * left,
              1e-9);
  EXPECT_NEAR(b.yaw, a.yaw + turn, 1e-9);
}
} // namespace

TEST(SimWheelOdometry, PoseAgreesWithTheIntegratedVelocity) {
  msensor::SimWheelOdometry odometry;
  const auto samples =
      collectAfterIdle<msensor::SimWheelOdometry, msensor::WheelOdometry>(
          odometry, 20,
          [&](msensor::IWheelOdometry::WheelOdometryCallback cb) {
            odometry.setWheelOdometryCallback(std::move(cb));
          },
          [](const msensor::WheelOdometry &o) { return o; });
  ASSERT_EQ(samples.size(), 20U);
  for (uint32_t i = 0; i < samples.size(); ++i) {
    // Nothing was produced, or numbered, while nobody listened.
    EXPECT_EQ(samples[i].header.sequence_number, i);
  }
  for (size_t i = 1; i < samples.size(); ++i) {
    const auto &a = samples[i - 1];
    const auto &b = samples[i];
    ASSERT_GT(b.header.timestamp, a.header.timestamp);
    expectPoseFollowsVelocity(
        a, b,
        static_cast<double>(b.header.timestamp - a.header.timestamp) * 1e-9);
  }
}

TEST(SimWheelOdometry, YawIsNotWrapped) {
  constexpr uint64_t kStep = 1'000'000'000ULL;
  auto previous = msensor::SimWheelOdometry::motionAt(0);
  EXPECT_EQ(previous.x, 0.0);
  EXPECT_EQ(previous.y, 0.0);
  EXPECT_EQ(previous.yaw, 0.0);
  for (uint64_t i = 1; i <= 60; ++i) { // more than two circles
    const auto next = msensor::SimWheelOdometry::motionAt(i * kStep);
    expectPoseFollowsVelocity(previous, next, 1.0);
    previous = next;
  }
  EXPECT_GT(previous.yaw, 4 * std::numbers::pi);
}
