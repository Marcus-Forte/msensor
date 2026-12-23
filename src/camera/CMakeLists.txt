# The camera drivers and the JPEG encoder they share: the only code that uses
# OpenCV.
add_library(msensor_jpeg jpeg.cc)
add_library(msensor::jpeg ALIAS msensor_jpeg)
target_link_libraries(msensor_jpeg PUBLIC msensor::interface ${OpenCV_LIBS})
target_include_directories(msensor_jpeg PUBLIC ${OpenCV_INCLUDE_DIRS})

# GLOBAL: the targets that link the static driver are in other directories.
find_package(PkgConfig REQUIRED)
pkg_check_modules(GSTREAMER REQUIRED IMPORTED_TARGET GLOBAL
  gstreamer-1.0 gstreamer-app-1.0 gstreamer-video-1.0)

add_library(msensor_opencv_camera opencv_camera.cc gst_capture.cc)
add_library(msensor::opencv_camera ALIAS msensor_opencv_camera)
target_link_libraries(msensor_opencv_camera PUBLIC msensor::interface msensor::jpeg
  PRIVATE msensor::timing PkgConfig::GSTREAMER)

add_library(msensor_sim_camera sim_camera.cc)
add_library(msensor::sim_camera ALIAS msensor_sim_camera)
target_link_libraries(msensor_sim_camera PUBLIC msensor::interface PRIVATE msensor::jpeg)
