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
    detail::OptionalStreamEnd stream_end(
        "Camera not available",
        "The server has no camera: no frames are received from it");
    detail::readLoop<sensors::CameraStreamReply>(
        st, ctx_m_, ctx_, "camera",
        [&](grpc::ClientContext *context) {
          return stub_->getCameraFrame(context, request);
        },
        [&] { loss.reconnected(); },
        [&](sensors::CameraStreamReply &frame) {
          stream_end.delivered();
          loss.observe(frame.header().sequence_number());
          callback_.emit(std::move(frame));
        },
        [&](const char *name, const grpc::Status &status) {
          stream_end(name, status);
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
