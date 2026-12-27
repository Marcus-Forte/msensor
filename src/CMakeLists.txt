add_subdirectory(apps)
add_subdirectory(file)
add_subdirectory(config)
add_subdirectory(factory)
add_subdirectory(conversions)
add_subdirectory(timing)
add_subdirectory(lidar)
add_subdirectory(imu)
add_subdirectory(wheel_odometry)
add_subdirectory(recorder)
if(MSENSOR_BUILD_PUBLISHER)
  add_subdirectory(camera)
endif()

# What a consumer of sensor data needs: the sensor types, the gRPC client and
# the recordings. Drivers (msensor::mid360_factory, ...) and msensor::server are
# linked by name.
add_library(${PROJECT_NAME} INTERFACE)
target_link_libraries(${PROJECT_NAME} INTERFACE msensor::interface msensor::timing
  msensor::client msensor::scan_recorder msensor::sensors_proto)

add_library(msensor::msensor ALIAS ${PROJECT_NAME})
