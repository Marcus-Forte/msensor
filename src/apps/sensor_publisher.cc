#include <exception>
#include <filesystem>
#include <iostream>
#include <string_view>

#include "msensor/config/config.hh"
#include "msensor/factory/sensor_factory.hh"
#include "msensor_server.hh"
#include "shutdown_signal.hh"

static void print_usage() {
  std::cout << "Usage: sensor_publisher [config.json]" << std::endl;
}

int main(int argc, char **argv) {
  const std::string_view arg = argc > 1 ? argv[1] : "";
  if (arg == "-h" || arg == "--help") {
    print_usage();
    return 0;
  }
  if (argc > 2 || arg.starts_with("-")) {
    print_usage();
    return 1;
  }

  try {
    const std::filesystem::path config_path =
        argc > 1 ? std::filesystem::path(arg)
                 : msensor::Config::defaultConfigPath();
    std::cout << "Loading config from: " << config_path << std::endl;
    const msensor::Config config = msensor::Config::fromFile(config_path);

    msensor::SensorsServer server(
        msensor::makeSensors(config),
        {.camera_jpeg_quality = config.camera.jpeg_quality});
    server.start();
    // Serve until SIGINT/SIGTERM, then shut down and return so the driver
    // destructors run.
    msensor::waitForShutdownSignal();
    server.stop();
  } catch (const std::exception &e) {
    std::cerr << "sensor_publisher: " << e.what() << std::endl;
    return 1;
  }
  return 0;
}
