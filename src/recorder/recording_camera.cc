#include "msensor/recorder/recording_camera.hh"
#include "msensor/conversions/camera_conversions.hh"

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
  driver_->setRecordedFrameCallback(
      [callback =
           std::move(callback)](const sensors::CameraStreamReply &reply) {
        CameraFrame frame = fromProtobuf(reply);
        if (!frame.jpeg.empty()) {
          callback(std::move(frame));
        }
      });
}

void RecordingCamera::release() { driver_->setRecordedFrameCallback({}); }

} // namespace msensor
