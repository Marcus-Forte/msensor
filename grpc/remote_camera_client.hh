#pragma once

#include <grpcpp/channel.h>

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "camera.grpc.pb.h"
#include "msensor/interface/CallbackSlot.hh"

namespace msensor {

/**
 * @brief Reads the camera stream of a sensor server, reconnecting like
 * SensorsRemoteClient does.
 *
 * Frames are delivered as received (no decoding), so it needs no OpenCV. A
 * server without a camera is reported once and then retried quietly.
 */
class RemoteCameraClient {
public:
  using FrameCallback = std::function<void(sensors::CameraStreamReply)>;

  /// `queue_size` is the number of frames the server may hold for us; 0 selects
  /// the server default.
  explicit RemoteCameraClient(const std::string &address,
                              uint32_t queue_size = 0);
  ~RemoteCameraClient();

  RemoteCameraClient(const RemoteCameraClient &) = delete;
  RemoteCameraClient &operator=(const RemoteCameraClient &) = delete;

  /// Register the single consumer of frames; it runs on the reader thread.
  void setFrameCallback(FrameCallback callback);
  /// Start the reader thread. Call once.
  void start();
  void stop();

  /// Frames missing from the stream so far, counted from gaps in
  /// `header.sequence_number` like SensorsRemoteClient::lostScans().
  uint64_t lostFrames() const noexcept {
    return lost_frames_.load(std::memory_order_relaxed);
  }

private:
  uint32_t queue_size_;
  std::unique_ptr<sensors::CameraService::Stub> stub_;
  CallbackSlot<sensors::CameraStreamReply> callback_;
  std::atomic<uint64_t> lost_frames_{0};

  std::mutex ctx_m_;
  grpc::ClientContext *ctx_ = nullptr; // the live stream, under ctx_m_

  std::jthread reader_; // last: joined before the members above are destroyed
};

} // namespace msensor
