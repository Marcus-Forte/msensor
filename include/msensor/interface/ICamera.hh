#pragma once

#include <cstdint>
#include <functional>
#include <vector>

#include "msensor/interface/Header.hh"

namespace msensor {

/// One camera image. Drivers deliver it JPEG-encoded, so nothing behind this
/// interface (bus, server, recordings) needs an image library, and a frame is
/// encoded once however many clients receive it.
struct CameraFrame {
  Header header;
  std::vector<std::uint8_t> jpeg; ///< The encoded image.
};

class ICamera {
public:
  /// Callback invoked for every captured frame.
  using FrameCallback = std::function<void(CameraFrame)>;

  virtual ~ICamera() = default;

  /// Start the capture loop. No-op if already running.
  virtual void startSampling() = 0;
  /// Stop the capture loop. No-op if not running.
  virtual void stopSampling() = 0;
  /// Register the single consumer of camera frames. Passing an empty callback
  /// clears it. The callback runs on the capture thread and receives ownership
  /// of each frame. When this returns, no invocation of the previous callback
  /// is still running (implementations use CallbackSlot).
  virtual void setFrameCallback(FrameCallback callback) = 0;

  virtual bool isOpened() const = 0;
  virtual void release() = 0;
};

} // namespace msensor
