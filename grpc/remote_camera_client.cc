#include <grpcpp/grpcpp.h>

#include <utility>

#include "remote_camera_client.hh"
#include "remote_stream.hh"

namespace msensor {

namespace {
// Large, high-quality JPEG frames exceed gRPC's 4 MiB default.
constexpr int kMaxFrameBytes = 64 * 1024 * 1024;
} // namespace

RemoteCameraClient::RemoteCameraClient(const std::string &address,
                                       uint32_t queue_size)
    : queue_size_(queue_size) {
  grpc::ChannelArguments arguments;
  arguments.SetMaxReceiveMessageSize(kMaxFrameBytes);
  stub_ = sensors::CameraService::NewStub(grpc::CreateCustomChannel(
      address, grpc::InsecureChannelCredentials(), arguments));
}

RemoteCameraClient::~RemoteCameraClient() { stop(); }

void RemoteCameraClient::setFrameCallback(FrameCallback callback) {
  callback_.setCallback(std::move(callback));
}

void RemoteCameraClient::start() {
  reader_ = std::jthread([this](std::stop_token st) {
    sensors::CameraStreamRequest request;
    request.set_max_queued_samples(queue_size_);
    detail::LossTracker loss("camera", lost_frames_);
    bool absence_reported = false; // reader thread only
    detail::readLoop<sensors::CameraStreamReply>(
        st, ctx_m_, ctx_, "camera",
        [&](grpc::ClientContext *context) {
          return stub_->getCameraFrame(context, request);
        },
        [&] { loss.reconnected(); },
        [&](sensors::CameraStreamReply &frame) {
          absence_reported = false;
          loss.observe(frame.header().sequence_number());
          callback_.emit(std::move(frame));
        },
        [&](const char *name, const grpc::Status &status) {
          // "UNAVAILABLE" alone also means an unreachable server; the message
          // is what a server without a camera answers. An older server has no
          // CameraService at all.
          const bool no_camera =
              status.error_code() == grpc::StatusCode::UNIMPLEMENTED ||
              status.error_message() == "Camera not available";
          if (!no_camera) {
            detail::logStreamEnd(name, status);
          } else if (!absence_reported) {
            log::warn("The server has no camera: no frames are received from "
                      "it (still asking once a second).");
            absence_reported = true;
          }
        });
  });
}

void RemoteCameraClient::stop() {
  reader_.request_stop();
  {
    std::lock_guard lock(ctx_m_);
    if (ctx_) {
      ctx_->TryCancel();
    }
  }
  if (reader_.joinable()) {
    reader_.join();
  }
}

} // namespace msensor
