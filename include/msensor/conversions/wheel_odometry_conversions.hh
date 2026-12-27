#pragma once

#include "msensor/interface/IWheelOdometry.hh"
#include "wheel_odometry.pb.h"

namespace msensor {

/**
 * @brief Convert a gRPC wheel odometry message into an msensor sample.
 */
WheelOdometry fromProtobuf(const sensors::WheelOdometry &msg);

/**
 * @brief Convert an msensor wheel odometry sample into a reusable gRPC message.
 */
void toProtobuf(const WheelOdometry &odometry, sensors::WheelOdometry &msg);

} // namespace msensor
