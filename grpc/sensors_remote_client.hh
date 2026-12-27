#pragma once

#include <grpcpp/channel.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "imu.grpc.pb.h"
#include "lidar.grpc.pb.h"
#include "msensor/interface/CallbackSlot.hh"
#include "msensor/interface/IImu.hh"
#include "msensor/interface/ILidar.hh"
#include "msensor/interface/IWheelOdometry.hh"
#include "wheel_odometry.grpc.pb.h"

namespace msensor {

/// Per-stream queue depth the client asks the server for (see
/// `max_queued_samples` in the stream requests). 0 selects the server default.
struct RemoteClientOptions {
  uint32_t scan_queue_size = 0; ///< Scans the server may hold for us.
  uint32_t imu_queue_size = 0;  ///< IMU samples the server may hold for us.
  /// Also receive the wheel odometry. Off, the client opens no such stream. A
  /// server without it leaves the other streams as they are; the client keeps
  /// asking once a second.
  bool wheel_odometry = false;
  /// Odometry samples the server may hold for us.
  uint32_t wheel_odometry_queue_size = 0;
};

/**
 * @brief This class connects to a SensorService and provides methods to get
 * sensor data remotely.
 *
 */
class SensorsRemoteClient : public msensor::ILidar,
                            public msensor::IImu,
                            public msensor::IWheelOdometry {
public:
  explicit SensorsRemoteClient(const std::string &remote_ip,
                               RemoteClientOptions options = {});
  virtual ~SensorsRemoteClient();
  /// Establish the gRPC channel and prepare internal state.
  void init() override;
  /// Start background threads that pull data from the server.
  void start();
  /// Stop background readers and tear down the connection.
  void stop();
  void startSampling() override;
  void stopSampling() override;

  /// Register the single consumer of LiDAR scans.
  void setScanCallback(ScanCallback callback) override;
  /// Register the single consumer of IMU samples.
  void setImuCallback(ImuCallback callback) override;
  /// Register the single consumer of wheel odometry. It gets samples only if
  /// RemoteClientOptions::wheel_odometry is set.
  void setWheelOdometryCallback(WheelOdometryCallback callback) override;

  /// LiDAR scans missing from the stream so far, counted from gaps in
  /// `header.sequence_number` (a jump back is a restart, not a loss; a
  /// reconnect starts a new stream). Thread-safe; monotonic.
  uint64_t lostScans() const noexcept {
    return lost_scans_.load(std::memory_order_relaxed);
  }
  /// IMU samples missing from the stream so far; see lostScans().
  uint64_t lostImuSamples() const noexcept {
    return lost_imu_samples_.load(std::memory_order_relaxed);
  }
  /// Wheel odometry samples missing from the stream so far; see lostScans().
  uint64_t lostWheelOdometrySamples() const noexcept {
    return lost_wheel_odometry_samples_.load(std::memory_order_relaxed);
  }

  /// Address of the sensor server this client connects to.
  const std::string &address() const noexcept { return remote_ip_; }

  /// True while the gRPC channel to the server is connected (READY). It is
  /// false before start(), while the server is unreachable and during the
  /// retries in between. It says nothing about samples: a connected server
  /// that sends nothing (a paused playback) is still up. Thread-safe.
  bool linkUp() const;

  /// Time since the last LiDAR scan / IMU sample / wheel odometry sample
  /// arrived, or nullopt when none has arrived yet. Not reset by a
  /// reconnect. Thread-safe.
  std::optional<std::chrono::milliseconds> lastScanAge() const noexcept {
    return ageSince(last_scan_ns_);
  }
  std::optional<std::chrono::milliseconds> lastImuAge() const noexcept {
    return ageSince(last_imu_ns_);
  }
  std::optional<std::chrono::milliseconds>
  lastWheelOdometryAge() const noexcept {
    return ageSince(last_wheel_odometry_ns_);
  }

private:
  /// steady_clock stamp (ns) of the latest sample of a stream; kNever before
  /// the first.
  static constexpr int64_t kNever = std::numeric_limits<int64_t>::min();
  static std::optional<std::chrono::milliseconds>
  ageSince(const std::atomic<int64_t> &stamp_ns) noexcept;

  std::string remote_ip_;
  RemoteClientOptions options_;
  std::shared_ptr<grpc::Channel> channel_;
  std::unique_ptr<sensors::LidarService::Stub> lidar_stub_;
  std::unique_ptr<sensors::ImuService::Stub> imu_stub_;
  std::unique_ptr<sensors::WheelOdometryService::Stub> wheel_odometry_stub_;

  msensor::CallbackSlot<msensor::Scan3DI> scan_callback_;
  msensor::CallbackSlot<msensor::IMUData> imu_callback_;
  msensor::CallbackSlot<msensor::WheelOdometry> wheel_odometry_callback_;

  std::atomic<uint64_t> lost_scans_{0};
  std::atomic<uint64_t> lost_imu_samples_{0};
  std::atomic<uint64_t> lost_wheel_odometry_samples_{0};
  std::atomic<int64_t> last_scan_ns_{kNever};
  std::atomic<int64_t> last_imu_ns_{kNever};
  std::atomic<int64_t> last_wheel_odometry_ns_{kNever};

  // Active stream contexts, so stop() can cancel blocked reads.
  std::mutex ctx_m_;
  grpc::ClientContext *lidar_ctx_ = nullptr;
  grpc::ClientContext *imu_ctx_ = nullptr;
  grpc::ClientContext *wheel_odometry_ctx_ = nullptr;

  // Last: joined before the members above are destroyed.
  std::jthread read_thread_;
  std::jthread imu_reader_thread_;
  std::jthread wheel_odometry_reader_thread_; // only if asked for
};

} // namespace msensor
