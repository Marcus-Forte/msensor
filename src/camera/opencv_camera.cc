#include "msensor/camera/opencv_camera.hh"

#include <chrono>

#include "msensor/camera/jpeg.hh"
#include "msensor/log/log.hh"
#include "msensor/timing/timing.hh"

namespace msensor {

namespace {
constexpr auto kFailBackoff = std::chrono::milliseconds(100);

OpenCvCameraOptions checked(OpenCvCameraOptions options) {
  checkedJpegQuality(options.jpeg_quality);
  return options;
}
} // namespace

OpenCvCamera::OpenCvCamera(std::string &&pipeline, OpenCvCameraOptions options)
    : options_(checked(options)) {
  m_capture.open(pipeline, cv::CAP_GSTREAMER);
}

OpenCvCamera::OpenCvCamera(int device_id, OpenCvCameraOptions options)
    : options_(checked(options)) {
  m_capture.open(device_id);
}

OpenCvCamera::~OpenCvCamera() {
  stopSampling();
  release();
}

void OpenCvCamera::startSampling() {
  sampler_.startFreeRunning([this]() -> std::chrono::nanoseconds {
    if (!callback_.hasCallback()) {
      // No consumer: keep the pipeline draining, but do not decode, copy or
      // allocate, and do not consume a sequence number.
      const bool ok = isOpened() && m_capture.grab();
      return ok ? std::chrono::nanoseconds::zero() : kFailBackoff;
    }
    CameraFrame frame;
    if (!capture(frame)) {
      return kFailBackoff;
    }
    if (!frame.jpeg.empty()) {
      callback_.emit(std::move(frame));
    }
    return std::chrono::nanoseconds::zero();
  });
}

void OpenCvCamera::stopSampling() {
  sampler_.stop();
}

void OpenCvCamera::setFrameCallback(FrameCallback callback) {
  callback_.setCallback(std::move(callback));
}

bool OpenCvCamera::capture(CameraFrame &frame) {
  if (!isOpened()) {
    return false;
  }
  cv::Mat image;
  if (!m_capture.read(image)) {
    return false;
  }
  // Stamp before encoding, which takes several milliseconds.
  frame.header = {timing::getNowNs(), sequence_number_++};
  frame.jpeg = options_.jpeg_source ? copyJpeg(image)
                                    : encodeJpeg(image, options_.jpeg_quality);
  const bool failed = frame.jpeg.empty();
  if (failed && !encode_failed_) {
    log::error("Camera: cannot encode a {}x{} frame (OpenCV type {}); skipping "
               "frames until one can be.",
               image.cols, image.rows, image.type());
  }
  encode_failed_ = failed;
  return true;
}

bool OpenCvCamera::isOpened() const { return m_capture.isOpened(); }

void OpenCvCamera::release() {
  if (m_capture.isOpened()) {
    m_capture.release();
  }
}

} // namespace msensor
