#pragma once

#include "camera.pb.h"
#include "msensor/interface/ICamera.hh"

namespace msensor {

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

} // namespace msensor
