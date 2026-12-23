# Applications

# Records a server's streams to a .pbscan file.
add_executable(remote_recorder remote_recorder.cc)
target_link_libraries(remote_recorder msensor::client msensor::scan_recorder)

# Replays a recorded .pbscan over gRPC as a sensor source.
add_executable(playback_publisher playback_publisher.cc)
target_link_libraries(playback_publisher msensor::server msensor::scan_recorder)

include(GNUInstallDirs)
set(msensor_install_targets remote_recorder)
if(MSENSOR_INSTALL_PLAYBACK_PUBLISHER)
    list(APPEND msensor_install_targets playback_publisher)
endif()

# Serves the sensors its config selects.
if(MSENSOR_BUILD_PUBLISHER)
    add_executable(sensor_publisher sensor_publisher.cc)
    target_link_libraries(sensor_publisher msensor::server msensor::sensor_factory msensor::config)
    list(APPEND msensor_install_targets sensor_publisher)
endif()

install(TARGETS ${msensor_install_targets}
DESTINATION ${CMAKE_INSTALL_BINDIR} RUNTIME_DEPENDENCY_SET runtime_targets)

# Import runtime dependencies while excluding system libraries from /lib and
# /usr/lib.
install(RUNTIME_DEPENDENCY_SET runtime_targets
    PRE_INCLUDE_REGEXES "."
    POST_EXCLUDE_REGEXES "^/lib/.*" "^/usr/lib/.*"
    DESTINATION ${CMAKE_INSTALL_LIBDIR})
