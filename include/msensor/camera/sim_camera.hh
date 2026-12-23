#pragma once

#include <cstdint>
#include <vector>

#include "msensor/interface/CallbackSlot.hh"
#include "msensor/interface/ICamera.hh"
#include "msensor/interface/SamplingThread.hh"

namespace msensor {

/**
 * @brief Simulated camera: the same synthetic 640x480 image at ~30 FPS.
 */
class SimCamera : public ICamera {
public:
  /// @param jpeg_quality JPEG quality [0-100]; throws std::invalid_argument if
  /// it is outside that range.
  explicit SimCamera(int jpeg_quality = 85);

  /// Start the synthetic capture loop (~30 FPS).
  void startSampling() override;
  /// Stop the capture loop.
  void stopSampling() override;
  /// Register the single frame consumer.
  void setFrameCallback(FrameCallback callback) override;

  bool isOpened() const override;
  void release() override;

private:
  const std::vector<std::uint8_t> jpeg_; // encoded once; frames get a copy
  uint32_t sequence_number_ = 0;         // capture thread only
  CallbackSlot<CameraFrame> callback_;
  SamplingThread sampler_; // last: joined before the members above are destroyed
};

} // namespace msensor
