#pragma once

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "msensor/interface/ICamera.hh"
#include "msensor/interface/IFile.hh"
#include "msensor/interface/IImu.hh"
#include "msensor/interface/ILidar.hh"

namespace sensors {
class CameraStreamReply;
class RecordingEntry;
} // namespace sensors

namespace msensor {

/**
 * @brief Records LiDAR scans, IMU samples and camera frames without making the
 * caller wait for the disk.
 *
 * Each record() queues one entry, a native-endian `uint64_t` byte count
 * followed by a serialized `sensors::RecordingEntry`, which a writer thread
 * writes. ScanPlayer reads this format. A disk that cannot keep up loses the
 * oldest of the queued entries. After a write error (a full disk) nothing more
 * is written; a reader leaves out the entry that is left partial.
 *
 * The file is synced about once a second, as a power cut loses what the OS has
 * not written yet, up to 30 s of it. That is on a second thread, because on a
 * busy disk one sync can take longer than ten seconds.
 *
 * record() may be called from one thread per sensor. start() and stop() are for
 * one thread.
 */
class ScanRecorder {
public:
  /// Entries that can wait for the disk: about 18 s of a Mid360 with its IMU
  /// and a camera.
  static constexpr std::size_t kQueueDepth = 4096;

  /// Create a recorder that writes into the provided file adapter.
  explicit ScanRecorder(std::shared_ptr<IFile> file,
                        std::size_t queue_depth = kQueueDepth);
  /// stop().
  ~ScanRecorder();

  ScanRecorder(const ScanRecorder &) = delete;
  ScanRecorder &operator=(const ScanRecorder &) = delete;

  /**
   * @brief Start the recording. Creates a file with the current timestamp.
   *
   */
  void start();

  /**
   * @brief Start the recording. Creates a file with a given name.
   *
   * @param filename
   */
  void start(const std::string &filename);

  /**
   * @brief Records a laser scan into scanfile. Thread-safe. Ignored unless
   * the recording has started.
   *
   */
  void record(const Scan3DI &scan);

  /**
   * @brief Records an IMU data into scanfile. Thread-safe. Ignored unless the
   * recording has started.
   *
   */
  void record(const IMUData &imu);

  /**
   * @brief Records a camera frame as the message a CameraService streams; its
   * image bytes are stored as they are. Thread-safe. Ignored unless the
   * recording has started.
   *
   */
  void record(const CameraFrame &frame);
  void record(const sensors::CameraStreamReply &frame);

  /**
   * @brief Stops the recording: writes what is queued, syncs the file and
   * closes it.
   *
   */
  void stop();

  /// Entries of this recording lost because the queue was full.
  std::size_t lost() const;

  /// Why writing this recording failed; empty if it has not.
  std::string error() const;

  /// Return the current output filename.
  const std::string &getFilename() const;

private:
  /// Serialize `entry` and queue it. Caller holds mutex_.
  void enqueue(const sensors::RecordingEntry &entry);
  void writeLoop(const std::stop_token &stop);
  void syncLoop(const std::stop_token &stop);
  /// A failure is warned about and sets sync_failed_.
  void sync();

  const std::shared_ptr<IFile> file_;
  const std::size_t queue_depth_;
  std::string filename_;

  mutable std::mutex mutex_; ///< guards the members up to the threads
  std::condition_variable_any queued_;
  std::deque<std::string> queue_;
  std::size_t lost_ = 0;
  std::string error_;
  bool recording_ = false; ///< record() takes entries
  // One entry per kind, so the oneof never switches and the scan's repeated
  // fields keep their capacity between records.
  std::unique_ptr<sensors::RecordingEntry> scan_entry_;
  std::unique_ptr<sensors::RecordingEntry> imu_entry_;
  std::unique_ptr<sensors::RecordingEntry> camera_entry_;

  /// The sync thread's while it runs.
  bool sync_failed_ = false;
  std::jthread writer_; ///< after the members it uses
  std::jthread syncer_;
};

} // namespace msensor
