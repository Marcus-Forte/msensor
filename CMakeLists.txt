cmake_minimum_required(VERSION 3.20)
project(msensor)

string(COMPARE EQUAL "${CMAKE_SOURCE_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}" _msensor_top_level)

# The sensor host's side: sensor_publisher with the drivers only it uses (the
# cameras, RPLidar and ICM20948), and msensor's tests. A project that only
# consumes msensor needs neither these nor OpenCV, libi2c and the RPLidar SDK.
option(MSENSOR_BUILD_PUBLISHER "Build sensor_publisher and all its drivers"
       ${_msensor_top_level})
option(MSENSOR_INSTALL_PLAYBACK_PUBLISHER "Install playback_publisher"
       ${_msensor_top_level})

# Only override project-level defaults when building standalone
if(_msensor_top_level)
  set(CMAKE_CXX_STANDARD 23)
  set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
endif()

if(MSENSOR_BUILD_PUBLISHER)
  find_package(OpenCV 4.10 REQUIRED)
endif()
find_package(jsoncpp CONFIG REQUIRED)

list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)
include(findGRPC)
include(generate_proto)

option (FORMAT_CODE "Format code" OFF)
if(FORMAT_CODE)
  include(format)
endif()

add_subdirectory(include)
add_subdirectory(third_party)
add_subdirectory(proto)
add_subdirectory(grpc)
add_subdirectory(src)

if(MSENSOR_BUILD_PUBLISHER)
  install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/config/mid360_config.json
                ${CMAKE_CURRENT_SOURCE_DIR}/config/publisher_config.json
                ${CMAKE_CURRENT_SOURCE_DIR}/config/sim_config.json
  DESTINATION ${CMAKE_INSTALL_SYSCONFDIR})
endif()

include(CTest)
if(_msensor_top_level AND MSENSOR_BUILD_PUBLISHER AND BUILD_TESTING)
add_subdirectory(test)
endif()
