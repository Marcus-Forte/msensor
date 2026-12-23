#include "msensor/recorder/recording_camera.hh"

#include <stdexcept>
#include <string>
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
    const std::string &bytes = reply.image_data();
    if (reply.encoding() != sensors::CameraEncoding::MJPEG || bytes.empty()) {
      return;
    }
    callback({{reply.header().timestamp(), reply.header().sequence_number()},
              {bytes.begin(), bytes.end()}});
  });
}

void RecordingCamera::release() { driver_->setRecordedFrameCallback({}); }

} // namespace msensor
