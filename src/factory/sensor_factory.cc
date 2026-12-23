#include "msensor/factory/sensor_factory.hh"

#include <cstdint>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>

#include "msensor/camera/opencv_camera.hh"
#include "msensor/camera/sim_camera.hh"
#include "msensor/imu/icm-20948.h"
#include "msensor/imu/icm-20948_defs.h"
#include "msensor/imu/sim_imu.hh"
#include "msensor/lidar/mid360.hh"
#include "msensor/lidar/rp_lidar.hh"
#include "msensor/lidar/sim_lidar.hh"
#include "msensor/log/log.hh"

namespace msensor {
Sensors makeSensors(const Config &config) {
  Sensors sensors;

  // The Mid360 is both a lidar and an IMU; it is only needed if at least one
  // of its two roles is not taken over by a simulator.
  const bool use_mid360 =
      config.mid360.enable && !(config.sim.lidar && config.sim.imu);

  if (config.mid360.enable && config.rplidar.enable && !config.sim.lidar) {
    log::warn("Both mid360 and rplidar are enabled; preferring mid360.");
  }

  if (use_mid360) {
    log::info("Mid360 accumulation samples: {}",
              config.mid360.accumulate_scan_count);
    if (config.mid360.config.empty()) {
      throw std::runtime_error(
          "mid360 is enabled but no config path was provided.");
    }
    if (!std::filesystem::exists(config.mid360.config)) {
      throw std::runtime_error("mid360 config file: " + config.mid360.config +
                               " does not exist.");
    }
    auto mid360 = std::make_shared<Mid360>(std::string(config.mid360.config),
                                           config.mid360.accumulate_scan_count);
    mid360->init();
    if (config.mid360.mode == "power_save") {
      mid360->setMode(Mid360::Mode::PowerSave);
    } else {
      mid360->setMode(Mid360::Mode::Normal);
      if (config.mid360.scan_pattern == "repetitive") {
        mid360->setScanPattern(Mid360::ScanPattern::Repetitive);
      } else if (config.mid360.scan_pattern == "low_frame_rate") {
        mid360->setScanPattern(Mid360::ScanPattern::LowFrameRate);
      } else {
        mid360->setScanPattern(Mid360::ScanPattern::NonRepetitive);
      }
    }
    mid360->startSampling();
    if (!config.sim.lidar) {
      sensors.lidar = mid360;
    }
    if (!config.sim.imu) {
      sensors.imu = mid360;
      if (config.icm20948.enable) {
        log::warn("mid360 already provides IMU data; skipping standalone "
                  "ICM20948 initialization.");
      }
    }
  } else if (config.rplidar.enable && !config.sim.lidar) {
    if (std::filesystem::exists(config.rplidar.device)) {
      auto rp = std::make_shared<RPLidar>(config.rplidar.device);
      rp->init();
      rp->setMotorRPM(360);
      rp->startSampling();
      sensors.lidar = rp;
    } else {
      log::warn("Lidar device: {} does not exist. Lidar will be unavailable.",
                config.rplidar.device.string());
    }
  }

  if (config.sim.lidar) {
    if (config.mid360.enable || config.rplidar.enable) {
      log::warn("sim.lidar overrides the enabled hardware lidar.");
    }
    auto sim = std::make_shared<SimLidar>(false);
    sim->startSampling();
    sensors.lidar = sim;
  }

  if (config.sim.imu) {
    if (config.icm20948.enable || config.mid360.enable) {
      log::warn("sim.imu overrides the enabled hardware IMU.");
    }
    auto sim = std::make_shared<SimImu>();
    sim->startSampling();
    sensors.imu = sim;
  } else if (config.icm20948.enable && !sensors.imu) {
    auto icm20948 =
        std::make_shared<ICM20948>(config.icm20948.i2c_bus, ICM20948_ADDR0);
    icm20948->init();
    icm20948->calibrate();
    icm20948->startSampling();
    sensors.imu = icm20948;
  }

  if (config.sim.camera) {
    if (config.camera.enable) {
      log::warn("sim.camera overrides the enabled camera.");
    }
    auto sim = std::make_shared<SimCamera>(config.camera.jpeg_quality);
    sim->startSampling();
    sensors.camera = sim;
  } else if (config.camera.enable) {
    log::info("Using camera pipeline: {}", config.camera.pipeline);
    auto camera = std::make_shared<OpenCvCamera>(
        std::string(config.camera.pipeline),
        OpenCvCameraOptions{.jpeg_source = config.camera.encoding == "jpeg",
                            .jpeg_quality = config.camera.jpeg_quality});
    camera->startSampling();
    sensors.camera = camera;
  }

  return sensors;
}

} // namespace msensor
