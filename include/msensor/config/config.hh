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
    int jpeg_quality = 85; ///< 0..100, for raw and simulated frames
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
    bool wheel_odometry = false; ///< The only source of it so far.
  } sim;

  /// Throws std::runtime_error if the file cannot be read or parsed, or a
  /// value has the wrong type or is not allowed. An unknown top-level key is
  /// ignored with a warning. A relative mid360.config is resolved against the
  /// directory of config_path.
  static Config fromFile(const std::filesystem::path &config_path);
  static std::filesystem::path defaultConfigPath();
};

} // namespace msensor