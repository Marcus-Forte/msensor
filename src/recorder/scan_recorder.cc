#include "msensor/recorder/scan_recorder.hh"
#include "msensor/conversions/camera_conversions.hh"
#include "msensor/conversions/lidar_imu_conversions.hh"
#include "msensor/log/log.hh"
#include "msensor/timing/timing.hh"
#include "recording.pb.h"
#include <chrono>
#include <cstring>

namespace msensor {

namespace {
constexpr std::chrono::seconds kSyncPause{1};
} // namespace

ScanRecorder::ScanRecorder(std::shared_ptr<IFile> file, std::size_t queue_depth)
    : file_{std::move(file)}, queue_depth_{queue_depth},
      scan_entry_{std::make_unique<sensors::RecordingEntry>()},
      imu_entry_{std::make_unique<sensors::RecordingEntry>()},
      camera_entry_{std::make_unique<sensors::RecordingEntry>()} {}

ScanRecorder::~ScanRecorder() { stop(); }

void ScanRecorder::start() {
  start("scan_" + std::to_string(timing::getNowUs()) + ".pbscan");
}

void ScanRecorder::start(const std::string &filename) {
  stop();
  filename_ = filename;
  file_->open(filename_);
  {
    std::lock_guard lock(mutex_);
    lost_ = 0;
    error_.clear();
    recording_ = true;
  }
  sync_failed_ = false;
  writer_ =
      std::jthread([this](const std::stop_token &stop) { writeLoop(stop); });
  syncer_ =
      std::jthread([this](const std::stop_token &stop) { syncLoop(stop); });
}

void ScanRecorder::record(const Scan3DI &scan) {
  std::lock_guard lock(mutex_);
  if (!recording_) {
    return;
  }
  toProtobuf(scan, *scan_entry_->mutable_scan());
  enqueue(*scan_entry_);
}

void ScanRecorder::record(const IMUData &imu) {
  std::lock_guard lock(mutex_);
  if (!recording_) {
    return;
  }
  toProtobuf(imu, *imu_entry_->mutable_imu());
  enqueue(*imu_entry_);
}

void ScanRecorder::record(const CameraFrame &frame) {
  std::lock_guard lock(mutex_);
  if (!recording_) {
    return;
  }
  toProtobuf(frame, *camera_entry_->mutable_camera());
  enqueue(*camera_entry_);
}

void ScanRecorder::record(const sensors::CameraStreamReply &frame) {
  std::lock_guard lock(mutex_);
  if (!recording_) {
    return;
  }
  camera_entry_->mutable_camera()->CopyFrom(frame);
  enqueue(*camera_entry_);
}

void ScanRecorder::enqueue(const sensors::RecordingEntry &entry) {
  // ByteSizeLong() caches the sub-message sizes, so serializing with the
  // cached sizes walks the (O(n) for packed varints) fields only once.
  const std::uint64_t bytes = entry.ByteSizeLong();
  std::string framed(sizeof(bytes) + bytes, '\0');
  std::memcpy(framed.data(), &bytes, sizeof(bytes));
  static_cast<void>(entry.SerializeWithCachedSizesToArray(
      reinterpret_cast<std::uint8_t *>(framed.data() + sizeof(bytes))));

  queue_.push_back(std::move(framed));
  if (queue_.size() > queue_depth_) {
    queue_.pop_front();
    ++lost_;
  }
  queued_.notify_one();
}

void ScanRecorder::writeLoop(const std::stop_token &stop) {
  std::unique_lock lock(mutex_);
  // False only when asked to stop and nothing is queued.
  while (queued_.wait(lock, stop, [this] { return !queue_.empty(); })) {
    const std::string entry = std::move(queue_.front());
    queue_.pop_front();
    lock.unlock();
    try {
      file_->write(entry.data(), entry.size());
    } catch (const std::exception &error) {
      lock.lock();
      error_ = error.what();
      recording_ = false;
      queue_.clear();
      lock.unlock();
      log::error("Cannot write {}: {}; the recording ends here", filename_,
                 error.what());
      return;
    }
    lock.lock();
  }
}

void ScanRecorder::syncLoop(const std::stop_token &stop) {
  std::mutex mutex;
  std::condition_variable_any pause;
  std::unique_lock lock(mutex);
  do {
    sync();
    // Ends early only when asked to stop.
    pause.wait_for(lock, stop, kSyncPause, [] { return false; });
  } while (!sync_failed_ && !stop.stop_requested());
}

void ScanRecorder::sync() {
  try {
    file_->sync();
  } catch (const std::exception &error) {
    sync_failed_ = true;
    log::warn("Cannot sync {}: {}; a power cut can lose more of it", filename_,
              error.what());
  }
}

void ScanRecorder::stop() {
  if (!writer_.joinable()) {
    return;
  }
  {
    std::lock_guard lock(mutex_);
    recording_ = false;
  }
  writer_ = {}; // writes what is queued
  syncer_ = {}; // after a sync that is under way
  // That one may have begun before the last write, hence one more.
  if (!sync_failed_) {
    sync();
  }
  file_->close();
}

std::size_t ScanRecorder::lost() const {
  std::lock_guard lock(mutex_);
  return lost_;
}

std::string ScanRecorder::error() const {
  std::lock_guard lock(mutex_);
  return error_;
}

const std::string &ScanRecorder::getFilename() const { return filename_; }
} // namespace msensor
