#pragma once

#include <cstdint>
#include <opencv2/core.hpp>
#include <vector>

namespace msensor {

/// Encodes a BGR or gray image as JPEG at `quality` [0-100]. Returns no bytes
/// if the image is empty or cannot be encoded.
std::vector<std::uint8_t> encodeJpeg(const cv::Mat &image, int quality);

/// Copies the bytes of a matrix that already holds an encoded JPEG (1xN or Nx1,
/// CV_8UC1), as a capture pipeline that ends in JPEG delivers it.
std::vector<std::uint8_t> copyJpeg(const cv::Mat &encoded);

/// Returns `quality`, or throws std::invalid_argument if it is outside
/// [0, 100].
int checkedJpegQuality(int quality);

} // namespace msensor
