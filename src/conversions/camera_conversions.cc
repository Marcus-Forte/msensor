#include "msensor/conversions/camera_conversions.hh"

#include <cstddef>
#include <string>

namespace msensor {

// The size is in the first start-of-frame (SOF) segment.
ImageSize jpegSize(std::span<const std::uint8_t> data) {
  const size_t size = data.size();
  if (size < 4 || data[0] != 0xFF || data[1] != 0xD8) {
    return {};
  }
  size_t pos = 2;
  while (pos + 4 <= size) {
    if (data[pos] != 0xFF) {
      return {}; // not at a marker
    }
    const std::uint8_t marker = data[pos + 1];
    if (marker == 0xFF) { // fill byte
      ++pos;
      continue;
    }
    if (marker == 0x00 || marker == 0x01 || (marker >= 0xD0 && marker <= 0xD8)) {
      pos += 2; // stuffed byte, TEM, RSTn, SOI: no length field
      continue;
    }
    if (marker == 0xD9 || marker == 0xDA) {
      return {}; // EOI / start of scan reached without a SOF
    }
    const size_t length = (size_t{data[pos + 2]} << 8) | data[pos + 3];
    if (length < 2) {
      return {};
    }
    const bool is_sof = marker >= 0xC0 && marker <= 0xCF && marker != 0xC4 &&
                        marker != 0xC8 && marker != 0xCC;
    if (is_sof) {
      // length(2) precision(1) height(2) width(2)
      if (length < 7 || pos + 9 > size) {
        return {};
      }
      return {.width = (uint32_t{data[pos + 7]} << 8) | data[pos + 8],
              .height = (uint32_t{data[pos + 5]} << 8) | data[pos + 6]};
    }
    pos += 2 + length;
  }
  return {};
}

void toProtobuf(const CameraFrame &frame, sensors::CameraStreamReply &reply) {
  reply.Clear();
  reply.mutable_header()->set_timestamp(frame.header.timestamp);
  reply.mutable_header()->set_sequence_number(frame.header.sequence_number);

  if (frame.jpeg.empty()) {
    reply.set_encoding(sensors::CameraEncoding::UNKNOWN);
    return;
  }
  const ImageSize size = jpegSize(frame.jpeg);
  reply.set_width(size.width);
  reply.set_height(size.height);
  reply.set_encoding(sensors::CameraEncoding::MJPEG);
  reply.set_image_data(frame.jpeg.data(), frame.jpeg.size());
}

CameraFrame fromProtobuf(const sensors::CameraStreamReply &reply) {
  CameraFrame frame{
      .header = {.timestamp = reply.header().timestamp(),
                 .sequence_number = reply.header().sequence_number()},
      .jpeg = {}};
  if (reply.encoding() == sensors::CameraEncoding::MJPEG) {
    const std::string &image = reply.image_data();
    frame.jpeg.assign(image.begin(), image.end());
  }
  return frame;
}

} // namespace msensor
