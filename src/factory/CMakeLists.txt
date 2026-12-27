add_library(msensor_mid360_factory mid360_factory.cc)
add_library(msensor::mid360_factory ALIAS msensor_mid360_factory)
target_link_libraries(msensor_mid360_factory PUBLIC msensor::config msensor::mid360)

if(MSENSOR_BUILD_PUBLISHER)
  add_library(msensor_sensor_factory sensor_factory.cc)
  add_library(msensor::sensor_factory ALIAS msensor_sensor_factory)
  target_link_libraries(msensor_sensor_factory
    PUBLIC msensor::config msensor::interface
    PRIVATE msensor::icm20948 msensor::mid360_factory msensor::rp_lidar
            msensor::opencv_camera msensor::sim_imu
            msensor::sim_lidar msensor::sim_camera msensor::sim_wheel_odometry)
endif()
