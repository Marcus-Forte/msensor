#pragma once

#include <memory>

#include "msensor/interface/ICamera.hh"
#include "msensor/recorder/recording_driver.hh"

namespace msensor {

/**
 * @brief The camera frames of a recording as an ICamera.
 *
 * Each frame is a CameraFrameEncoding::Jpeg frame holding the recorded bytes,
 * with the recorded header, so a CameraService serves both unchanged. A frame
 * that is not MJPEG (no recorder of msensor writes one) or is empty is skipped.
 *
 * Playback belongs to the RecordingSensorDriver (start, pause, speed, rewind),
 * which the frames share with the LiDAR and IMU: startSampling() and
 * stopSampling() do nothing here.
 */
class RecordingCamera : public ICamera {
public:
  /// `driver` must not be null.
  explicit RecordingCamera(std::shared_ptr<RecordingSensorDriver> driver);
  ~RecordingCamera() override;

  void startSampling() override {}
  void stopSampling() override {}
  void setFrameCallback(FrameCallback callback) override;
  bool isOpened() const override { return true; }
  void release() override;

private:
  std::shared_ptr<RecordingSensorDriver> driver_;
};

} // namespace msensor
