#include "msensor/recorder/recording_camera.hh"

#include <cstdint>
#include <stdexcept>
#include <utility>

namespace msensor {

RecordingCamera::RecordingCamera(std::shared_ptr<RecordingSensorDriver> driver)
    : driver_(std::move(driver)) {
  if (!driver_) {
    throw std::invalid_argument("RecordingCamera needs a driver.");
  }
}

RecordingCamera::~RecordingCamera() { release(); }

void RecordingCamera::setFrameCallback(FrameCallback callback) {
  if (!callback) {
    driver_->setRecordedFrameCallback({});
    return;
  }
  driver_->setRecordedFrameCallback([callback = std::move(callback)](
                                        sensors::CameraStreamReply reply) {
    std::string &bytes = *reply.mutable_image_data();
    if (reply.encoding() != sensors::CameraEncoding::MJPEG || bytes.empty()) {
      return;
    }
    CameraFrame frame;
    frame.header = {reply.header().timestamp(),
                    reply.header().sequence_number()};
    frame.encoding = CameraFrameEncoding::Jpeg;
    // The frame outlives the message: copy the bytes into the Mat.
    frame.mat =
        cv::Mat(1, static_cast<int>(bytes.size()), CV_8UC1, bytes.data())
            .clone();
    callback(std::move(frame));
  });
}

void RecordingCamera::release() { driver_->setRecordedFrameCallback({}); }

} // namespace msensor
