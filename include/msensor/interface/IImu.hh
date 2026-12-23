#pragma once

#include <functional>
#include <stdint.h>

#include "msensor/interface/Header.hh"

namespace msensor {

/**
 * @brief IMU sample containing accelerometer and gyroscope data.
 */
struct IMUData {
  Header header;
  float ax; ///< Specific force on X (g, not m/s^2).
  float ay; ///< Specific force on Y (g, not m/s^2).
  float az; ///< Specific force on Z (g, not m/s^2).
  float gx; ///< Angular velocity around X (rad/s).
  float gy; ///< Angular velocity around Y (rad/s).
  float gz; ///< Angular velocity around Z (rad/s).
};

/**
 * @brief Interface for IMU data providers.
 */
class IImu {
public:
  /// Callback invoked for every produced sample.
  using ImuCallback = std::function<void(IMUData)>;

  virtual ~IImu() = default;

  /**
   * @brief Start publishing IMU samples.
   */
  virtual void startSampling() = 0;
  /**
   * @brief Stop publishing IMU samples.
   */
  virtual void stopSampling() = 0;

  /**
   * @brief Register the single consumer of IMU samples.
   *
   * The callback runs on the driver's sampling thread and receives ownership
   * of each sample. Passing an empty callback clears it. There is at most one
   * consumer per stream. When this returns, no invocation of the previous
   * callback is still running (implementations use CallbackSlot), so its
   * owner may then be destroyed.
   */
  virtual void setImuCallback(ImuCallback callback) = 0;
};

} // namespace msensor
