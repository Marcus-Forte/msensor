#include "msensor/factory/mid360_factory.hh"

#include <filesystem>
#include <stdexcept>
#include <string>

#include "msensor/log/log.hh"

namespace msensor {

std::shared_ptr<Mid360> makeMid360(const Config::Mid360Config &config) {
  if (config.config.empty()) {
    throw std::runtime_error(
        "mid360 is enabled but no config path was provided.");
  }
  if (!std::filesystem::exists(config.config)) {
    throw std::runtime_error("mid360 config file: " + config.config +
                             " does not exist.");
  }
  log::info("Mid360 accumulation samples: {}", config.accumulate_scan_count);

  auto mid360 = std::make_shared<Mid360>(std::string(config.config),
                                         config.accumulate_scan_count);
  mid360->init();
  if (config.mode == "power_save") {
    mid360->setMode(Mid360::Mode::PowerSave);
  } else {
    mid360->setMode(Mid360::Mode::Normal);
    if (config.scan_pattern == "repetitive") {
      mid360->setScanPattern(Mid360::ScanPattern::Repetitive);
    } else if (config.scan_pattern == "low_frame_rate") {
      mid360->setScanPattern(Mid360::ScanPattern::LowFrameRate);
    } else {
      mid360->setScanPattern(Mid360::ScanPattern::NonRepetitive);
    }
  }
  mid360->startSampling();
  return mid360;
}

} // namespace msensor
