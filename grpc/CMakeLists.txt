# Receives the streams of a msensor server.
add_library(msensor_client
remote_sensors.cc
server_connection.cc)
add_library(msensor::client ALIAS msensor_client)
target_link_libraries(msensor_client PUBLIC
  msensor::interface msensor::sensors_grpc PRIVATE msensor::conversions)
target_include_directories(msensor_client PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

# Serves sensors.
add_library(msensor_server
msensor_server.cc
sensor_services.cc
shutdown_signal.cc)
add_library(msensor::server ALIAS msensor_server)
target_link_libraries(msensor_server PUBLIC
  msensor::interface msensor::bus msensor::sensors_grpc
  PRIVATE msensor::conversions)
target_include_directories(msensor_server PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
