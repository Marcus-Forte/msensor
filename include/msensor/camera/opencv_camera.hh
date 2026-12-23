#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <opencv2/videoio.hpp>
#include <string>

#include "msensor/interface/CallbackSlot.hh"
#include "msensor/interface/ICamera.hh"
#include "msensor/interface/SamplingThread.hh"

namespace msensor {

class GstCapture;

struct OpenCvCameraOptions {
  /// The source already delivers encoded JPEG (e.g. a camera's native MJPEG, or
  /// a pipeline ending in `... ! jpegenc ! appsink`): its bytes are passed on
  /// without decoding or re-encoding.
  bool jpeg_source = false;
  /// JPEG quality [0-100] for a source that delivers pixels.
  int jpeg_quality = 85;
};

/**
 * @brief Camera read from a GStreamer pipeline or an OpenCV device, encoded
 * with OpenCV.
 *
 * Frames are encoded on the capture thread, and only while there is a consumer.
 * A frame that cannot be encoded is skipped, which leaves a gap in the sequence
 * numbers.
 *
 * Frames are stamped on the host's wall clock, which a Mid360 follows when the
 * host is its PTP master. With a pipeline whose source is live (a camera) the
 * stamp is the time the source gives the frame. For libcamerasrc on a Raspberry
 * Pi that is the start of the frame's readout, so the exposure lies just before
 * it. Otherwise the stamp is the time the frame was read.
 */
class OpenCvCamera : public ICamera {
public:
  /**
   * @brief Construct a new OpenCV Camera object.
   *
   * @param device_id Camera device index (0 for default camera, 1 for second,
   * etc.) or video file path. Passed directly to cv::VideoCapture::open().
   * @param options Throws std::invalid_argument if jpeg_quality is outside
   * [0, 100].
   */
  explicit OpenCvCamera(int device_id, OpenCvCameraOptions options = {});

  /**
   * @brief Construct a new OpenCV Camera object.
   *
   * @param pipeline GStreamer pipeline ending in an appsink, which must
   * receive BGR, BGRx, BGRA or GRAY8 pixels, or JPEG. If it cannot be started
   * the reason is logged and isOpened() is false; a later failure is only
   * logged.
   * @param options Throws std::invalid_argument if jpeg_quality is outside
   * [0, 100].
   */
  explicit OpenCvCamera(std::string &&pipeline,
                        OpenCvCameraOptions options = {});

  /**
   * @brief Destroy the OpenCV Camera object.
   *
   * Automatically stops capture and releases camera resources.
   */
  ~OpenCvCamera() override;

  /// Start the capture loop. No-op if already running.
  void startSampling() override;
  /// Stop the capture loop. No-op if not running.
  void stopSampling() override;
  /// Register the single frame consumer.
  void setFrameCallback(FrameCallback callback) override;

  /**
   * @brief Check if the camera is successfully opened and ready to capture.
   *
   * @return true if camera is opened, false otherwise.
   */
  bool isOpened() const override;

  /**
   * @brief Release camera resources and close the device.
   *
   * Stops sampling first. Safe to call multiple times. After calling,
   * isOpened() will return false.
   */
  void release() override;

private:
  /// Capture and encode a single frame. Returns false if none can be read;
  /// frame.jpeg stays empty if it cannot be encoded.
  bool capture(CameraFrame &frame);
  /// How long to wait before the next attempt after a failed one.
  std::chrono::nanoseconds failBackoff() const;

  const OpenCvCameraOptions options_;
  cv::VideoCapture m_capture;               ///< The device, if opened by index.
  std::unique_ptr<GstCapture> gst_capture_; ///< The pipeline, if opened by one.
  // Capture thread only.
  uint32_t sequence_number_ = 0;
  bool encode_failed_ = false; ///< The last frame could not be encoded.
  CallbackSlot<CameraFrame> callback_;
  SamplingThread
      sampler_; // last: joined before the members above are destroyed
};

} // namespace msensor
