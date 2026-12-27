# Conversions between the sensor types and their protobuf messages.
add_library(msensor_conversions lidar_imu_conversions.cc camera_conversions.cc
  wheel_odometry_conversions.cc)
add_library(msensor::conversions ALIAS msensor_conversions)
target_link_libraries(msensor_conversions PUBLIC
  msensor::interface msensor::lidar_proto msensor::imu_proto msensor::camera_proto
  msensor::wheel_odometry_proto)
