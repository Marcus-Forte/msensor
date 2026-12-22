#pragma once

#include "msensor/interface/CallbackSlot.hh"
#include "msensor/interface/IImu.hh"
#include "msensor/interface/ILidar.hh"
#include "msensor/recorder/scan_player.hh"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <mutex>
#include <thread>

namespace msensor {

/**
 * @brief Replays a recorded sensor file as push-based LiDAR and IMU sources,
 * and hands out its camera frames (see RecordingCamera for them as an ICamera).
 *
 * Entries are emitted in file order from a dedicated thread and paced against
 * the recorded timestamps scaled by a speed multiplier:
 *   - speed == 1.0: real time,
 *   - speed > 1.0 : faster than real time,
 *   - speed == 0.0: as fast as the recording can be read (no pacing).
 * The pacing clock is that of the LiDAR and IMU stamps. A camera frame waits
 * for its own stamp only while that is at most 1 s ahead of the last LiDAR/IMU
 * entry: on a sensor host the camera is stamped by the host clock, which need
 * not be the LiDAR's. Otherwise it is emitted at once, in file order (the order
 * of arrival). A recording of camera frames only is paced by their stamps.
 *
 * When the recording is exhausted isFinished() returns true. Unlike a hardware
 * driver, the driver does not know about the consumer's stream lifetime; the
 * owner (e.g. the playback server) is responsible for ending the stream.
 *
 * Callbacks run on the playback thread and receive ownership of each sample;
 * a scan is converted once and moved to the consumer, never copied.
 */
class RecordingSensorDriver : public ILidar, public IImu {
public:
  explicit RecordingSensorDriver(const std::filesystem::path &file,
                                 double speed = 1.0,
                                 bool start_paused = false);
  ~RecordingSensorDriver() override;

  void init() override {}

  void startSampling() override;
  void stopSampling() override;

  void setScanCallback(ScanCallback callback) override;
  void setImuCallback(ImuCallback callback) override;

  /// Consumer of the recorded camera frames, as stored: the message a
  /// CameraService streams. Same contract as the callbacks above.
  using RecordedFrameCallback = std::function<void(sensors::CameraStreamReply)>;
  void setRecordedFrameCallback(RecordedFrameCallback callback);

  /// True if the recording holds camera frames.
  bool hasCameraFrames() const noexcept { return has_camera_frames_; }

  /// Pause or resume entry emission. Pacing excludes time spent paused.
  void setPaused(bool paused);
  bool isPaused() const;

  /// Double the playback multiplier; unpaced playback (speed 0) is unchanged.
  void increaseSpeed();
  /// Halve the multiplier down to 0.125x; from unpaced playback, set 64x.
  void decreaseSpeed();
  double speed() const;

  /// Rewind to the first entry on the sampling thread.
  void requestReset();

  /// True once the whole recording has been emitted.
  bool isFinished() const;

private:
  void run(std::stop_token st);

  ScanPlayer player_;
  const bool has_camera_frames_;
  const bool has_sensor_entries_; // LiDAR or IMU: they drive the pacing
  std::atomic<double> speed_;
  std::jthread thread_;

  mutable std::mutex control_mutex_;
  std::condition_variable_any control_cv_;
  std::atomic<bool> paused_{false};
  std::atomic<bool> reset_requested_{false};

  CallbackSlot<Scan3DI> scan_callback_;
  CallbackSlot<IMUData> imu_callback_;
  CallbackSlot<sensors::CameraStreamReply> camera_callback_;

  std::atomic<bool> started_{false};
  std::atomic<bool> finished_{false};
};

} // namespace msensor
