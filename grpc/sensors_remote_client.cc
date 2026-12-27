#include <algorithm>
#include <chrono>
#include <google/protobuf/empty.pb.h>
#include <grpcpp/client_context.h>
#include <grpcpp/grpcpp.h>
#include <mutex>

#include "msensor/conversions/lidar_imu_conversions.hh"
#include "msensor/conversions/wheel_odometry_conversions.hh"
#include "msensor/log/log.hh"
#include "remote_stream.hh"
#include "sensors_remote_client.hh"

namespace msensor {

SensorsRemoteClient::SensorsRemoteClient(const std::string &remote_ip,
                                         RemoteClientOptions options)
    : remote_ip_(remote_ip), options_(options) {

  channel_ = grpc::CreateChannel(remote_ip, grpc::InsecureChannelCredentials());
  lidar_stub_ = sensors::LidarService::NewStub(channel_);
  imu_stub_ = sensors::ImuService::NewStub(channel_);
  wheel_odometry_stub_ = sensors::WheelOdometryService::NewStub(channel_);
}

void SensorsRemoteClient::init() {}
void SensorsRemoteClient::startSampling() {}
void SensorsRemoteClient::stopSampling() {}

void SensorsRemoteClient::setScanCallback(ScanCallback callback) {
  scan_callback_.setCallback(std::move(callback));
}

void SensorsRemoteClient::setImuCallback(ImuCallback callback) {
  imu_callback_.setCallback(std::move(callback));
}

void SensorsRemoteClient::setWheelOdometryCallback(
    WheelOdometryCallback callback) {
  if (callback && !options_.wheel_odometry) {
    log::warn("A wheel odometry callback is set, but the client was created "
              "without RemoteClientOptions::wheel_odometry: it gets nothing.");
  }
  wheel_odometry_callback_.setCallback(std::move(callback));
}

SensorsRemoteClient::~SensorsRemoteClient() { stop(); }

bool SensorsRemoteClient::linkUp() const {
  // try_to_connect = false: only observe; the reader threads drive connecting.
  return channel_->GetState(false) == GRPC_CHANNEL_READY;
}

namespace {

int64_t steadyNowNs() noexcept {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

} // namespace

using detail::LossTracker;
using detail::readLoop;

std::optional<std::chrono::milliseconds>
SensorsRemoteClient::ageSince(const std::atomic<int64_t> &stamp_ns) noexcept {
  const int64_t stamp = stamp_ns.load(std::memory_order_relaxed);
  if (stamp == kNever) {
    return std::nullopt;
  }
  const int64_t age_ns = std::max<int64_t>(0, steadyNowNs() - stamp);
  return std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::nanoseconds(age_ns));
}

void SensorsRemoteClient::start() {
  read_thread_ = std::jthread([this](std::stop_token st) {
    sensors::LidarStreamRequest request;
    request.set_max_queued_samples(options_.scan_queue_size);
    LossTracker loss("lidar", lost_scans_);
    readLoop<sensors::PointCloud3>(
        st, ctx_m_, lidar_ctx_, "lidar",
        [&](grpc::ClientContext *ctx) {
          return lidar_stub_->getLidarScan(ctx, request);
        },
        [&] { loss.reconnected(); },
        [&](const sensors::PointCloud3 &msg) {
          last_scan_ns_.store(steadyNowNs(), std::memory_order_relaxed);
          Scan3DI scan = fromProtobuf(msg);
          loss.observe(scan.header.sequence_number);
          scan_callback_.emit(std::move(scan));
        });
  });

  imu_reader_thread_ = std::jthread([this](std::stop_token st) {
    sensors::ImuStreamRequest request;
    request.set_max_queued_samples(options_.imu_queue_size);
    LossTracker loss("imu", lost_imu_samples_);
    readLoop<sensors::IMUData>(
        st, ctx_m_, imu_ctx_, "imu",
        [&](grpc::ClientContext *ctx) {
          return imu_stub_->getImuData(ctx, request);
        },
        [&] { loss.reconnected(); },
        [&](const sensors::IMUData &msg) {
          last_imu_ns_.store(steadyNowNs(), std::memory_order_relaxed);
          IMUData sample = fromProtobuf(msg);
          loss.observe(sample.header.sequence_number);
          imu_callback_.emit(std::move(sample));
        });
  });

  if (!options_.wheel_odometry) {
    return;
  }
  wheel_odometry_reader_thread_ = std::jthread([this](std::stop_token st) {
    sensors::WheelOdometryStreamRequest request;
    request.set_max_queued_samples(options_.wheel_odometry_queue_size);
    LossTracker loss("wheel odometry", lost_wheel_odometry_samples_);
    detail::OptionalStreamEnd stream_end(
        "Wheel odometry not available",
        "The server has no wheel odometry: none is received from it");
    readLoop<sensors::WheelOdometry>(
        st, ctx_m_, wheel_odometry_ctx_, "wheel odometry",
        [&](grpc::ClientContext *ctx) {
          return wheel_odometry_stub_->getWheelOdometry(ctx, request);
        },
        [&] { loss.reconnected(); },
        [&](const sensors::WheelOdometry &msg) {
          stream_end.delivered();
          last_wheel_odometry_ns_.store(steadyNowNs(),
                                        std::memory_order_relaxed);
          loss.observe(msg.header().sequence_number());
          wheel_odometry_callback_.emit(fromProtobuf(msg));
        },
        [&](const char *name, const grpc::Status &status) {
          stream_end(name, status);
        });
  });
}

void SensorsRemoteClient::stop() {
  read_thread_.request_stop();
  imu_reader_thread_.request_stop();
  wheel_odometry_reader_thread_.request_stop();
  {
    // Unblock readers waiting on a silent stream.
    std::lock_guard lock(ctx_m_);
    if (lidar_ctx_) {
      lidar_ctx_->TryCancel();
    }
    if (imu_ctx_) {
      imu_ctx_->TryCancel();
    }
    if (wheel_odometry_ctx_) {
      wheel_odometry_ctx_->TryCancel();
    }
  }
  if (read_thread_.joinable()) {
    read_thread_.join();
  }
  if (imu_reader_thread_.joinable()) {
    imu_reader_thread_.join();
  }
  if (wheel_odometry_reader_thread_.joinable()) {
    wheel_odometry_reader_thread_.join();
  }
}

} // namespace msensor
