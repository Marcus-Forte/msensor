#pragma once

#include <functional>

#include "msensor/interface/Header.hh"

namespace msensor {

/**
 * @brief Planar wheel odometry: where the wheels say the robot's base is, and
 * how it moves. Axes: x forward, y left, yaw counter-clockwise.
 *
 * The pose is integrated from the wheels alone since the source started. It
 * drifts, but it only jumps when the source restarts, so the motion between two
 * samples stays right when samples between them are lost.
 */
struct WheelOdometry {
  Header header{0, 0};   ///< Its timestamp is when the wheels were measured,
                         ///< on the clock of the LiDAR and the IMU
                         ///< (docs/arch.md, "Clocks").
  double x = 0.0;        ///< Position in the odometry frame (m).
  double y = 0.0;        ///< Position in the odometry frame (m).
  double yaw = 0.0;      ///< Heading in the odometry frame (rad). Continuous:
                         ///< not wrapped at +-pi.
  float vx = 0.0F;       ///< Forward velocity in the base frame (m/s).
  float vy = 0.0F;       ///< Leftward velocity in the base frame (m/s).
  float yaw_rate = 0.0F; ///< Turn rate (rad/s).
};

/**
 * @brief Interface for wheel odometry providers.
 */
class IWheelOdometry {
public:
  /// Callback invoked for every produced sample.
  using WheelOdometryCallback = std::function<void(WheelOdometry)>;

  virtual ~IWheelOdometry() = default;

  /**
   * @brief Start publishing odometry samples.
   */
  virtual void startSampling() = 0;
  /**
   * @brief Stop publishing odometry samples.
   */
  virtual void stopSampling() = 0;

  /**
   * @brief Register the single consumer of odometry samples.
   *
   * Same contract as IImu::setImuCallback(): it runs on the driver's sampling
   * thread, an empty callback clears it, and when this returns no invocation
   * of the previous callback is still running.
   */
  virtual void setWheelOdometryCallback(WheelOdometryCallback callback) = 0;
};

} // namespace msensor
