#include "msensor/camera/jpeg.hh"

#include <format>
#include <opencv2/imgcodecs.hpp>
#include <stdexcept>

#include "msensor/log/log.hh"

namespace msensor {

std::vector<std::uint8_t> encodeJpeg(const cv::Mat &image, int quality) {
  std::vector<std::uint8_t> bytes;
  if (image.empty()) {
    return bytes;
  }
  try {
    if (!cv::imencode(".jpg", image, bytes,
                      {cv::IMWRITE_JPEG_QUALITY, quality})) {
      bytes.clear();
    }
  } catch (const cv::Exception &e) {
    // Callers run on a capture thread, which must survive an odd frame.
    log::debug("JPEG encoding failed: {}", e.what());
    bytes.clear();
  }
  return bytes;
}

std::vector<std::uint8_t> copyJpeg(const cv::Mat &encoded) {
  if (encoded.empty()) {
    return {};
  }
  // Rows may be separated by padding: clone() yields a continuous matrix.
  const cv::Mat packed = encoded.isContinuous() ? encoded : encoded.clone();
  return {packed.data, packed.data + packed.total() * packed.elemSize()};
}

int checkedJpegQuality(int quality) {
  if (quality < 0 || quality > 100) {
    throw std::invalid_argument(
        std::format("JPEG quality must be in [0, 100], got {}", quality));
  }
  return quality;
}

} // namespace msensor
