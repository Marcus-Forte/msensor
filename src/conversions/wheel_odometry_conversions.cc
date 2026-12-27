#include "msensor/conversions/wheel_odometry_conversions.hh"

namespace msensor {

WheelOdometry fromProtobuf(const sensors::WheelOdometry &msg) {
  WheelOdometry odometry;
  odometry.header.timestamp = msg.header().timestamp();
  odometry.header.sequence_number = msg.header().sequence_number();
  odometry.x = msg.x();
  odometry.y = msg.y();
  odometry.yaw = msg.yaw();
  odometry.vx = msg.vx();
  odometry.vy = msg.vy();
  odometry.yaw_rate = msg.yaw_rate();
  return odometry;
}

void toProtobuf(const WheelOdometry &odometry, sensors::WheelOdometry &msg) {
  msg.Clear();
  msg.mutable_header()->set_timestamp(odometry.header.timestamp);
  msg.mutable_header()->set_sequence_number(odometry.header.sequence_number);
  msg.set_x(odometry.x);
  msg.set_y(odometry.y);
  msg.set_yaw(odometry.yaw);
  msg.set_vx(odometry.vx);
  msg.set_vy(odometry.vy);
  msg.set_yaw_rate(odometry.yaw_rate);
}

} // namespace msensor
