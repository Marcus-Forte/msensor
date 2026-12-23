#pragma once

#include <memory>

#include "msensor/config/config.hh"
#include "msensor/lidar/mid360.hh"

namespace msensor {

/// Connects to the Mid360 that `config` describes, applies its mode and scan
/// pattern (which only the normal mode has) and starts sampling.
/// `config.enable` is not consulted.
///
/// Throws std::runtime_error if the driver's config file is not set or does not
/// exist, or the device does not answer.
std::shared_ptr<Mid360> makeMid360(const Config::Mid360Config &config);

} // namespace msensor
