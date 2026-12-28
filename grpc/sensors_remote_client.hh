#pragma once

#include <grpcpp/channel.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "camera.pb.h"
#include "imu.pb.h"
#include "lidar.pb.h"
#include "msensor/interface/ICamera.hh"
#include "msensor/interface/IImu.hh"
#include "msensor/interface/ILidar.hh"
#include "remote_stream.hh"

namespace msensor {

struct RemoteClientOptions {
  // Queue depth to ask the server for (see `max_queued_samples` in the stream
  // requests). 0 selects the server's default.
  uint32_t scan_queue_size = 0;  ///< Scans the server may hold for us.
  uint32_t imu_queue_size = 0;   ///< IMU samples the server may hold for us.
  uint32_t frame_queue_size = 0; ///< Frames the server may hold for us.

  // The streams to open. The camera is off by default: it needs far more
  // bandwidth than the other two, and it keeps the server's camera running.
  bool lidar = true;
  bool imu = true;
  bool camera = false;
};

/**
 * @brief The sensors of a remote server: receives its LiDAR, IMU and camera
 * streams, each on a thread of its own, and reconnects by itself.
 *
 * start() opens the streams that the options select, whether or not they have
 * a callback, and the callbacks run on the streams' threads. The streams share
 * one connection, which no other client uses: a consumer that wants a
 * connection of its own has a client of its own.
 *
 * A sensor the server does not have is logged once and asked for again every
 * second, like a server that cannot be reached.
 */
class SensorsRemoteClient : public ILidar, public IImu, public ICamera {
public:
  explicit SensorsRemoteClient(const std::string &remote_ip,
                               RemoteClientOptions options = {});
  ~SensorsRemoteClient() override;

  /// Start receiving. No-op if already started.
  void start();
  /// Stop receiving; when this returns, no callback is running.
  void stop();

  /// Register the single consumer of LiDAR scans.
  void setScanCallback(ScanCallback callback) override;
  /// Register the single consumer of IMU samples.
  void setImuCallback(ImuCallback callback) override;
  /// Register the single consumer of camera frames. They only arrive with
  /// RemoteClientOptions::camera.
  void setFrameCallback(FrameCallback callback) override;

  /// LiDAR scans missing from the stream so far, counted from gaps in
  /// `header.sequence_number` (a jump back is a restart, not a loss; a
  /// reconnect starts a new stream). Thread-safe; monotonic.
  uint64_t lostScans() const noexcept { return lidar_.lost(); }
  /// IMU samples missing from the stream so far; see lostScans().
  uint64_t lostImuSamples() const noexcept { return imu_.lost(); }
  /// Camera frames missing from the stream so far; see lostScans().
  uint64_t lostFrames() const noexcept { return camera_.lost(); }

  /// Address of the sensor server this client connects to.
  const std::string &address() const noexcept { return remote_ip_; }

  /// True while the gRPC channel to the server is connected (READY). It is
  /// false before start(), while the server is unreachable and during the
  /// retries in between. It says nothing about samples: a connected server
  /// that sends nothing (a paused playback) is still up. Thread-safe.
  bool linkUp() const;

  /// Time since the last scan, IMU sample or frame arrived, or nullopt when
  /// none has arrived yet. Not reset by a reconnect. Thread-safe.
  std::optional<std::chrono::milliseconds> lastScanAge() const noexcept {
    return lidar_.lastSampleAge();
  }
  std::optional<std::chrono::milliseconds> lastImuAge() const noexcept {
    return imu_.lastSampleAge();
  }
  std::optional<std::chrono::milliseconds> lastFrameAge() const noexcept {
    return camera_.lastSampleAge();
  }

  // The rest of the driver interfaces. The server samples, not this client:
  // use start() and stop().
  void init() override {}
  void startSampling() override {}
  void stopSampling() override {}
  /// Whether the camera stream is selected and the server connected.
  bool isOpened() const override { return options_.camera && linkUp(); }
  /// Clears the frame callback.
  void release() override { setFrameCallback({}); }

private:
  const std::string remote_ip_;
  const RemoteClientOptions options_;
  const std::shared_ptr<grpc::Channel> channel_;

  detail::RemoteStream<Scan3DI, sensors::PointCloud3> lidar_;
  detail::RemoteStream<IMUData, sensors::IMUData> imu_;
  detail::RemoteStream<CameraFrame, sensors::CameraStreamReply> camera_;
};

} // namespace msensor
