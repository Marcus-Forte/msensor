#pragma once

#include <cstdint>
#include <span>

#include "camera.pb.h"
#include "msensor/interface/ICamera.hh"

namespace msensor {

/// Width and height of an image in pixels.
struct ImageSize {
  uint32_t width = 0;
  uint32_t height = 0;
};

/// Reads the size of a JPEG from its header, without decoding it. 0 x 0 if the
/// bytes are not a valid JPEG.
ImageSize jpegSize(std::span<const std::uint8_t> jpeg);

/**
 * @brief Converts a msensor camera frame to a gRPC camera message.
 *
 * The JPEG bytes are copied as they are; width and height are read from them
 * (0 if they are not a valid JPEG). A frame without bytes becomes a message
 * without an image and encoding UNKNOWN.
 *
 * @param reply Output message, which may be reused between calls.
 */
void toProtobuf(const CameraFrame &frame, sensors::CameraStreamReply &reply);

/**
 * @brief Converts a gRPC camera message to a msensor camera frame.
 *
 * The JPEG bytes are copied as they are. A message whose image is not MJPEG
 * (no msensor server sends one) becomes a frame without bytes.
 */
CameraFrame fromProtobuf(const sensors::CameraStreamReply &reply);

} // namespace msensor
