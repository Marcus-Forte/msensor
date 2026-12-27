#pragma once

#include <cstdint>

#include "msensor/interface/CallbackSlot.hh"
#include "msensor/interface/IWheelOdometry.hh"
#include "msensor/interface/SamplingThread.hh"

namespace msensor {
/**
 * @brief Wheel odometry simulator publishing at 50 Hz.
 *
 * The robot drives a circle to the left at constant speed, from the origin
 * along x, starting when the simulator is constructed. It keeps driving while
 * sampling is stopped or nobody listens, so the pose never jumps.
 */
class SimWheelOdometry : public IWheelOdometry {
public:
  static constexpr float kSpeed = 0.5F;    ///< m/s
  static constexpr float kYawRate = 0.25F; ///< rad/s; a circle of 2 m radius

  SimWheelOdometry();
  void startSampling() override;
  void stopSampling() override;
  /// Register the single sample consumer.
  void setWheelOdometryCallback(WheelOdometryCallback callback) override;

  /// Pose and velocity after driving for `elapsed_ns`; the header is zero.
  static WheelOdometry motionAt(uint64_t elapsed_ns);

private:
  const uint64_t start_ns_;
  uint32_t sequence_number_ = 0;
  CallbackSlot<WheelOdometry> callback_;
  SamplingThread
      sampler_; // last: joined before the members above are destroyed
};

} // namespace msensor
