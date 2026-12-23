#pragma once

#include <chrono>
#include <cstdint>
#include <gst/app/gstappsink.h>
#include <gst/gst.h>
#include <opencv2/core.hpp>
#include <string>

namespace msensor {

/**
 * @brief Reads frames from a GStreamer pipeline that ends in an appsink.
 *
 * Used instead of cv::VideoCapture, which does not tell when the pipeline
 * started: a buffer's time is relative to that, so the moment a frame was
 * captured could not be told. No call here waits longer than kReadTimeout for a
 * pipeline that delivers nothing.
 */
class GstCapture {
public:
  static constexpr auto kReadTimeout = std::chrono::milliseconds(100);

  /// Builds and starts the pipeline. If that fails, the reason is logged and
  /// isOpened() is false. A pipeline that fails later (e.g. one that delivers
  /// none of the formats below) stays opened, but not running.
  explicit GstCapture(const std::string &pipeline);
  ~GstCapture();
  GstCapture(const GstCapture &) = delete;
  GstCapture &operator=(const GstCapture &) = delete;

  bool isOpened() const { return sink_ != nullptr; }

  /// False once the pipeline cannot deliver more: not opened, failed or ended.
  bool isRunning() const;

  struct Frame {
    /// BGR, BGRx, BGRA or gray pixels, or an encoded JPEG as a 1xN matrix.
    cv::Mat image;
    /// Wall-clock time in ns: the buffer's time if the source is live (a
    /// camera), else when the frame was read.
    std::uint64_t timestamp = 0;
  };

  /// Waits up to kReadTimeout for a frame. Returns false if there is none.
  bool read(Frame &frame);
  /// Same, but drops the frame.
  bool skip();

private:
  /// The next sample, owned by the caller, or nullptr.
  GstSample *pull();
  std::uint64_t captureTime(GstSample *sample) const;
  /// Logs the errors the pipeline has reported since the last call.
  void checkErrors();
  void close();

  GstElement *pipeline_ = nullptr;
  GstAppSink *sink_ = nullptr;
  bool live_ = false;   ///< Buffer times are capture times.
  bool failed_ = false; ///< The pipeline reported an error.
  bool ended_ = false;  ///< The appsink has delivered its last frame.
};

} // namespace msensor
