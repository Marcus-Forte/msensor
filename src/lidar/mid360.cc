#include "msensor/lidar/mid360.hh"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <format>
#include <future>
#include <map>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "livox_lidar_api.h"
#include "livox_lidar_def.h"
#include "msensor/interface/ILidar.hh"
#include "msensor/log/log.hh"

namespace msensor {

constexpr size_t kMaxScanPointsPerPacket = 96;
constexpr float kMillimetersToMeters = 0.001F;

namespace {

uint64_t readTimestamp(const uint8_t (&timestamp)[8]) {
  uint64_t ts;
  std::memcpy(&ts, timestamp, sizeof(ts));
  return ts;
}

void convertEthPacketInto(const LivoxLidarEthernetPacket *eth_packet,
                          unsigned int data_pts,
                          PointCloud3I &dest) {
  const auto *data_ = reinterpret_cast<const LivoxLidarCartesianHighRawPoint *>(
      eth_packet->data);
  const size_t count =
      std::min(static_cast<size_t>(data_pts), kMaxScanPointsPerPacket);
  const size_t offset = dest.size();
  dest.resize(offset + count);
  for (size_t i = 0; i < count; ++i) {
    dest[offset + i].x = static_cast<float>(data_[i].x) * kMillimetersToMeters;
    dest[offset + i].y = static_cast<float>(data_[i].y) * kMillimetersToMeters;
    dest[offset + i].z = static_cast<float>(data_[i].z) * kMillimetersToMeters;
    dest[offset + i].intensity = data_[i].reflectivity;
  }
}

constexpr auto kControlTimeout = std::chrono::milliseconds(1000);

/// The control commands someone waits for, by ticket, with the status of the
/// first reply.
struct PendingControls {
  std::mutex mutex;
  std::condition_variable replied;
  std::uintptr_t last_ticket = 0;
  std::map<std::uintptr_t, std::optional<livox_status>> by_ticket;
};

/// Never destroyed: the SDK's threads may outlive static objects.
PendingControls &pendingControls() {
  static auto *instance = new PendingControls;
  return *instance;
}

void onControlReply(livox_status status, uint32_t handle,
                    LivoxLidarAsyncControlResponse *response,
                    void *client_data) {
  if (status == kLivoxLidarStatusSuccess && response != nullptr) {
    log::debug("Mid360 {}: control reply, ret_code {}, error_key {}", handle,
               response->ret_code, response->error_key);
    if (response->ret_code != 0) {
      log::warn("Mid360 refused a control command: ret_code {}, error_key {}",
                response->ret_code, response->error_key);
    }
  }
  auto &pending = pendingControls();
  std::lock_guard lock(pending.mutex);
  const auto it =
      pending.by_ticket.find(reinterpret_cast<std::uintptr_t>(client_data));
  if (it != pending.by_ticket.end() && !it->second) {
    it->second = status;
    pending.replied.notify_all();
  }
}

/// Sends a control command with `send(callback, client_data)` and waits for its
/// reply. Throws std::runtime_error if it is not sent or not answered in time.
///
/// The SDK may call back in time, after this gave up waiting, twice (a failed
/// send, then the timeout of the same command), not at all, or even after
/// LivoxLidarSdkUninit(), which keeps the pending commands. So it gets a ticket
/// instead of a pointer, and a ticket nobody waits for is ignored.
template <typename Send> void control(const char *action, Send send) {
  auto &pending = pendingControls();
  std::unique_lock lock(pending.mutex);
  const std::uintptr_t ticket = ++pending.last_ticket;
  pending.by_ticket[ticket] = std::nullopt;

  lock.unlock(); // the callback may run inside send()
  const livox_status sent =
      send(&onControlReply, reinterpret_cast<void *>(ticket));
  lock.lock();

  if (sent == kLivoxLidarStatusSuccess) {
    pending.replied.wait_for(lock, kControlTimeout, [&] {
      return pending.by_ticket.at(ticket).has_value();
    });
  }
  const auto reply = pending.by_ticket.at(ticket);
  pending.by_ticket.erase(ticket);
  lock.unlock();

  const livox_status status =
      sent != kLivoxLidarStatusSuccess
          ? sent
          : reply.value_or(static_cast<livox_status>(kLivoxLidarStatusTimeout));
  if (status != kLivoxLidarStatusSuccess) {
    throw std::runtime_error(std::format("Unable to {}: {} (status {}).", action,
                                         status == kLivoxLidarStatusTimeout
                                             ? "no reply from the Mid360"
                                             : "the command was not sent",
                                         status));
  }
}
} // namespace

Mid360::Mid360(std::string config, size_t accumulate_scan_count)
    : config_{std::move(config)},
      accumulate_scan_count_(accumulate_scan_count) {
  if (accumulate_scan_count_ == 0) {
    throw std::invalid_argument("Mid360 accumulation count must be positive.");
  }
  accumulated_scan_.points.reserve(accumulate_scan_count_ *
                                   kMaxScanPointsPerPacket);
}

Mid360::~Mid360() { stopSampling(); }

void Mid360::startSampling() {
  if (sampling_) {
    return;
  }
  if (!sdk_initialized_) {
    throw std::logic_error("Mid360 must be initialized before sampling.");
  }

  if (!LivoxLidarSdkStart()) {
    throw std::runtime_error("Unable to initialize Mid360!");
  }
  sampling_ = true;
};
void Mid360::stopSampling() {
  if (sdk_initialized_) {
    LivoxLidarSdkUninit();
    sdk_initialized_ = false;
  }
  sampling_ = false;
}

void Mid360::setScanCallback(ScanCallback callback) {
  scan_callback_.setCallback(std::move(callback));
}

void Mid360::setImuCallback(ImuCallback callback) {
  imu_callback_.setCallback(std::move(callback));
}

void Mid360::setMode(Mode mode) {
  // Wake up is actually idle...
  const LivoxLidarWorkMode work_mode = mode == Mode::Normal
                                           ? kLivoxLidarNormal
                                           : kLivoxLidarWakeUp;
  control("set the Mid360 mode",
          [&](LivoxLidarAsyncControlCallback callback, void *client_data) {
            return SetLivoxLidarWorkMode(connection_handle_, work_mode,
                                         callback, client_data);
          });
}

void Mid360::setScanPattern(ScanPattern pattern) const {
  LivoxLidarScanPattern scan_pattern;
  if (pattern == ScanPattern::Repetitive) {
    scan_pattern = kLivoxLidarScanPatternRepetive;
  } else if (pattern == ScanPattern::NonRepetitive) {
    scan_pattern = kLivoxLidarScanPatternNoneRepetive;
  } else {
    scan_pattern = kLivoxLidarScanPatternRepetiveLowFrameRate;
  }
  control("set the Mid360 scan pattern",
          [&](LivoxLidarAsyncControlCallback callback, void *client_data) {
            return SetLivoxLidarScanPattern(connection_handle_, scan_pattern,
                                            callback, client_data);
          });
}

void Mid360::init() {
  if (sdk_initialized_) {
    return;
  }
  log::info("config:  {}", config_);
  if (!LivoxLidarSdkInit(config_.c_str())) {
    LivoxLidarSdkUninit();
    log::error("Livox-SDK init fail!");
    throw std::runtime_error("Unable to initialize Mid360!");
  }
  sdk_initialized_ = true;

  // No SDK callback can be running here: the SDK was not initialised before.
  info_promise_ = std::promise<uint32_t>{};
  info_received_.store(false);
  auto future = info_promise_.get_future();

  SetLivoxLidarInfoChangeCallback(
      [](const uint32_t handle, const LivoxLidarInfo *info, void *client_data) {
        if (info == nullptr) {
          return;
        }

        auto *self = static_cast<Mid360 *>(client_data);

        log::info("Lidar IP: {}", static_cast<const char *>(info->lidar_ip));
        log::info("DevType: {}", static_cast<int>(info->dev_type));
        log::info("SN: {}", static_cast<const char *>(info->sn));
        log::info("handle: {}", handle);

        // A promise may be satisfied only once; later devices are ignored.
        if (!self->info_received_.exchange(true)) {
          self->info_promise_.set_value(handle);
        }
      },
      this);

  if (future.wait_for(std::chrono::milliseconds(10000)) ==
      std::future_status::timeout) {
    LivoxLidarSdkUninit();
    sdk_initialized_ = false;
    throw std::runtime_error("Unable to get Lidar Info scan!");
  }
  connection_handle_ = future.get();
  log::debug("connection_handle_: {}", connection_handle_);

  SetLivoxLidarImuDataCallback(
      [](const uint32_t handle, const uint8_t dev_type,
         LivoxLidarEthernetPacket *data, void *client_data) {
        if (data == nullptr) {
          return;
        }

        auto *this_ = reinterpret_cast<decltype(this)>(client_data);
        auto *data_ = reinterpret_cast<LivoxLidarImuRawPoint *>(data->data);

        this_->imu_callback_.emit(
            IMUData({readTimestamp(data->timestamp), this_->imu_sequence_++},
                    data_->acc_x, data_->acc_y, data_->acc_z, data_->gyro_x,
                    data_->gyro_y, data_->gyro_z));
      },
      this);

  SetLivoxLidarPointCloudCallBack(
      [](const uint32_t handle, const uint8_t dev_type,
         LivoxLidarEthernetPacket *data, void *client_data) {
        if (data == nullptr) {
          return;
        }
        auto *this_ = reinterpret_cast<decltype(this)>(client_data);

        if (!this_->scan_callback_.hasCallback()) {
          // No consumer: drop the packet and restart accumulation (keeping the
          // buffer's capacity), so the first scan after a consumer connects
          // contains only packets that arrived after it connected.
          this_->packets_in_scan_ = 0;
          this_->accumulated_scan_.points.clear();
          return;
        }

        if (this_->packets_in_scan_ == 0) {
          // The sequence number is assigned on completion, so abandoned
          // partial scans never consume one.
          this_->accumulated_scan_.header.timestamp =
              readTimestamp(data->timestamp);
        }

        convertEthPacketInto(data, data->dot_num,
                             this_->accumulated_scan_.points);

        if (++this_->packets_in_scan_ == this_->accumulate_scan_count_) {
          this_->accumulated_scan_.header.sequence_number =
              this_->scan_sequence_++;
          Scan3DI completed_scan = std::move(this_->accumulated_scan_);
          this_->accumulated_scan_ = Scan3DI{};
          this_->accumulated_scan_.points.reserve(
              this_->accumulate_scan_count_ * kMaxScanPointsPerPacket);
          this_->packets_in_scan_ = 0;
          this_->scan_callback_.emit(std::move(completed_scan));
        }
      },
      this);
}
} // namespace msensor
