# Interface libraries.
#
# One header-only target serves every sensor interface.
add_library(msensor_interface INTERFACE)
target_include_directories(msensor_interface INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(msensor_interface INTERFACE msensor::timing)

add_library(msensor::interface ALIAS msensor_interface)

# In-process sensor bus (Topic, Subscription, SensorBus). Header-only.
find_package(Threads REQUIRED)
add_library(msensor_bus INTERFACE)
target_include_directories(msensor_bus INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(msensor_bus INTERFACE msensor::interface Threads::Threads)

add_library(msensor::bus ALIAS msensor_bus)
