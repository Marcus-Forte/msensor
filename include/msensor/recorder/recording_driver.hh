#pragma once

#include "msensor/interface/CallbackSlot.hh"
#include "msensor/interface/IImu.hh"
#include "msensor/interface/ILidar.hh"
#include "msensor/interface/IWheelOdometry.hh"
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
 * @brief Replays a recorded sensor file as push-based LiDAR, IMU and wheel
 * odometry sources, and hands out its camera frames (see RecordingCamera for
 * them as an ICamera).
 *
 * Entries are emitted in file order from a dedicated thread and paced against
 * the recorded timestamps scaled by a speed multiplier:
 *   - speed == 1.0: real time,
 *   - speed > 1.0 : faster than real time,
 *   - speed == 0.0: as fast as the recording can be read (no pacing).
 * The pacing clock is that of the LiDAR and IMU stamps, which the wheel
 * odometry must share: "LiDAR/IMU" below includes it. The camera may be on
 * another clock (a sensor host stamps frames with its own, a Mid360 with the
 * device's), so a frame's stamp is only compared with other frames' stamps: a
 * frame keeps its distance from the frame before it, within the limits of the
 * LiDAR/IMU entries around it in the file. It therefore never delays them,
 * whatever the offset between the clocks. A frame with none before it waits for
 * its own stamp if that lies between those entries' stamps.
 * Frames before the first LiDAR/IMU entry, or in a recording without any, are
 * paced by their own stamps; that first entry then follows at once.
 *
 * When the recording is exhausted isFinished() returns true. Unlike a hardware
 * driver, the driver does not know about the consumer's stream lifetime; the
 * owner (e.g. the playback server) is responsible for ending the stream.
 *
 * Callbacks run on the playback thread and receive ownership of each sample;
 * a scan is converted once and moved to the consumer, never copied.
 */
class RecordingSensorDriver : public ILidar,
                              public IImu,
                              public IWheelOdometry {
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
  void setWheelOdometryCallback(WheelOdometryCallback callback) override;

  /// Consumer of the recorded camera frames, as stored: the message a
  /// CameraService streams. Same contract as the callbacks above.
  using RecordedFrameCallback = std::function<void(sensors::CameraStreamReply)>;
  void setRecordedFrameCallback(RecordedFrameCallback callback);

  /// True if the recording holds camera frames.
  bool hasCameraFrames() const noexcept { return has_camera_frames_; }
  /// True if the recording holds wheel odometry.
  bool hasWheelOdometry() const noexcept { return has_wheel_odometry_; }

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
  const bool has_wheel_odometry_;
  std::atomic<double> speed_;
  std::jthread thread_;

  mutable std::mutex control_mutex_;
  std::condition_variable_any control_cv_;
  std::atomic<bool> paused_{false};
  std::atomic<bool> reset_requested_{false};

  CallbackSlot<Scan3DI> scan_callback_;
  CallbackSlot<IMUData> imu_callback_;
  CallbackSlot<WheelOdometry> wheel_odometry_callback_;
  CallbackSlot<sensors::CameraStreamReply> camera_callback_;

  std::atomic<bool> started_{false};
  std::atomic<bool> finished_{false};
};

} // namespace msensor
