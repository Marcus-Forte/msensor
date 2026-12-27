# Receives the streams of a msensor server.
add_library(msensor_client
sensors_remote_client.cc
remote_camera_client.cc)
add_library(msensor::client ALIAS msensor_client)
target_link_libraries(msensor_client PUBLIC
  msensor::interface msensor::sensors_grpc PRIVATE msensor::conversions)
target_include_directories(msensor_client PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

# Serves sensors.
add_library(msensor_server
msensor_server.cc
lidar_service.cc
imu_service.cc
camera_service.cc
wheel_odometry_service.cc
shutdown_signal.cc)
add_library(msensor::server ALIAS msensor_server)
target_link_libraries(msensor_server PUBLIC
  msensor::interface msensor::bus msensor::sensors_grpc
  PRIVATE msensor::conversions)
target_include_directories(msensor_server PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
