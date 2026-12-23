#pragma once

#include <filesystem>
#include <cstddef>
#include <string>

namespace msensor {

/// What sensor_publisher runs. Every sensor is off unless it is enabled.
class Config {
public:
  struct Icm20948Config {
    bool enable = false;
    int i2c_bus = 1; ///< I2C bus index.
  } icm20948;

  struct RplidarConfig {
    bool enable = false;
    std::filesystem::path device = "/dev/ttyUSB0";
  } rplidar;

  struct CameraConfig {
    bool enable = false;
    /// What the pipeline delivers: "raw" (decoded pixels) or "jpeg"
    /// (already-encoded JPEG frames, passed to clients without re-encoding).
    std::string encoding = "raw";
    std::string pipeline =
        "libcamerasrc ! "
        "video/x-raw,format=BGR,width=1536,height=864,framerate=10/1 ! "
        "videoconvert ! appsink max-buffers=1 drop=true sync=false";
    int jpeg_quality = 85; ///< 0..100, used when raw frames are encoded
  } camera;

  struct Mid360Config {
    bool enable = false;
    std::string config;
    std::size_t accumulate_scan_count = 100;
    /// "normal" or "power_save".
    std::string mode = "normal";
    /// "non_repetitive", "repetitive" or "low_frame_rate"; ignored in
    /// "power_save" mode.
    std::string scan_pattern = "non_repetitive";
  } mid360;

  /// Select the simulated drivers; each takes precedence over the hardware
  /// driver of the same kind.
  struct SimConfig {
    bool lidar = false;
    bool imu = false;
    bool camera = false;
  } sim;

  /// Recording on the sensor host (sensor_publisher). Disabled by default.
  /// The queue depths are the BusRecorder defaults.
  struct RecordingConfig {
    bool enable = false;
    /// Output `.pbscan`; relative paths are relative to the working
    /// directory. Empty selects "scan_<timestamp>.pbscan".
    std::string file;
    std::size_t scan_queue = 256;  ///< Scans held while the disk is behind; > 0.
    std::size_t imu_queue = 8192;  ///< IMU samples held while the disk is behind; > 0.
    /// Record the camera too (when there is one). Off by default: images make
    /// a recording many times larger.
    bool camera = false;
    std::size_t camera_queue =
        16; ///< Frames held while the disk is behind; > 0.
    /// 0..100, used when raw frames are encoded. When the file does not set
    /// it, fromFile() uses camera.jpeg_quality.
    int camera_jpeg_quality = 85;
  } recording;

  /// Throws std::runtime_error if the file cannot be read or parsed, or a
  /// value has the wrong type or is not allowed. An unknown top-level key is
  /// ignored with a warning. A relative mid360.config is resolved against the
  /// directory of config_path.
  static Config fromFile(const std::filesystem::path &config_path);
  static std::filesystem::path defaultConfigPath();
};

} // namespace msensor