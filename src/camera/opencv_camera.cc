#include "msensor/camera/opencv_camera.hh"

#include <chrono>

#include "gst_capture.hh"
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
    : options_(checked(options)),
      gst_capture_(std::make_unique<GstCapture>(pipeline)) {}

OpenCvCamera::OpenCvCamera(int device_id, OpenCvCameraOptions options)
    : options_(checked(options)) {
  m_capture.open(device_id);
}

OpenCvCamera::~OpenCvCamera() { release(); }

void OpenCvCamera::startSampling() {
  sampler_.startFreeRunning([this]() -> std::chrono::nanoseconds {
    if (!callback_.hasCallback()) {
      // No consumer: keep the pipeline draining, but do not decode, copy or
      // allocate, and do not consume a sequence number.
      const bool ok =
          gst_capture_ ? gst_capture_->skip() : isOpened() && m_capture.grab();
      return ok ? std::chrono::nanoseconds::zero() : failBackoff();
    }
    CameraFrame frame;
    if (!capture(frame)) {
      return failBackoff();
    }
    if (!frame.jpeg.empty()) {
      callback_.emit(std::move(frame));
    }
    return std::chrono::nanoseconds::zero();
  });
}

void OpenCvCamera::stopSampling() { sampler_.stop(); }

void OpenCvCamera::setFrameCallback(FrameCallback callback) {
  callback_.setCallback(std::move(callback));
}

std::chrono::nanoseconds OpenCvCamera::failBackoff() const {
  // A running pipeline has already been waited for: its next frame may be due.
  return gst_capture_ && gst_capture_->isRunning()
             ? std::chrono::nanoseconds::zero()
             : kFailBackoff;
}

bool OpenCvCamera::capture(CameraFrame &frame) {
  cv::Mat image;
  uint64_t timestamp = 0;
  if (gst_capture_) {
    GstCapture::Frame captured;
    if (!gst_capture_->read(captured)) {
      return false;
    }
    image = std::move(captured.image);
    timestamp = captured.timestamp;
  } else {
    if (!isOpened() || !m_capture.read(image)) {
      return false;
    }
    // Stamp before encoding, which takes several milliseconds.
    timestamp = timing::getWallClockNs();
  }
  frame.header = {timestamp, sequence_number_++};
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

bool OpenCvCamera::isOpened() const {
  return gst_capture_ ? gst_capture_->isOpened() : m_capture.isOpened();
}

void OpenCvCamera::release() {
  sampler_.stop(); // the capture thread uses what is released here
  gst_capture_.reset();
  if (m_capture.isOpened()) {
    m_capture.release();
  }
}

} // namespace msensor
