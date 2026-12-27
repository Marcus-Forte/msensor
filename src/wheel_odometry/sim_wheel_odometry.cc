#include "msensor/wheel_odometry/sim_wheel_odometry.hh"
#include "msensor/timing/timing.hh"
#include <chrono>
#include <cmath>
#include <utility>

namespace msensor {

namespace {
constexpr auto kPeriod = std::chrono::milliseconds(20); // 50 Hz.
}

SimWheelOdometry::SimWheelOdometry() : start_ns_(timing::getNowNs()) {}

void SimWheelOdometry::startSampling() {
  sampler_.startPeriodic(kPeriod, [this] {
    if (!callback_.hasCallback()) {
      return; // no consumer: no sample and no sequence number
    }
    const uint64_t now = timing::getNowNs();
    WheelOdometry sample = motionAt(now - start_ns_);
    sample.header = Header{now, sequence_number_++};
    callback_.emit(sample);
  });
}

void SimWheelOdometry::stopSampling() { sampler_.stop(); }

void SimWheelOdometry::setWheelOdometryCallback(
    WheelOdometryCallback callback) {
  callback_.setCallback(std::move(callback));
}

WheelOdometry SimWheelOdometry::motionAt(uint64_t elapsed_ns) {
  constexpr double kRadius = double{kSpeed} / double{kYawRate};

  WheelOdometry out;
  out.header = Header{0, 0};
  out.yaw = double{kYawRate} * static_cast<double>(elapsed_ns) * 1e-9;
  out.x = kRadius * std::sin(out.yaw);
  out.y = kRadius * (1.0 - std::cos(out.yaw));
  out.vx = kSpeed;
  out.vy = 0.0F; // it always points along its path
  out.yaw_rate = kYawRate;
  return out;
}

} // namespace msensor
