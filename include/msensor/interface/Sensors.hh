#pragma once

#include <memory>

#include "msensor/interface/ICamera.hh"
#include "msensor/interface/IImu.hh"
#include "msensor/interface/ILidar.hh"
#include "msensor/interface/IWheelOdometry.hh"

namespace msensor {

/// A set of sensors, e.g. what a SensorsServer publishes; a null member means
/// that sensor is not available.
struct Sensors {
  std::shared_ptr<ICamera> camera;
  std::shared_ptr<IImu> imu;
  std::shared_ptr<ILidar> lidar;
  std::shared_ptr<IWheelOdometry> wheel_odometry;
};

} // namespace msensor
