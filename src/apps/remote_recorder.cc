#include <atomic>
#include <chrono>
#include <csignal>
#include <getopt.h>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include "msensor/file/file.hh"
#include "msensor/recorder/scan_recorder.hh"
#include "remote_camera_client.hh"
#include "sensors_remote_client.hh"

namespace {
constexpr auto kIdleSleep = std::chrono::milliseconds(100);

std::atomic_bool g_should_stop = false;

void request_stop(int) { g_should_stop = true; }

void print_usage(const char *program) {
  std::cout
      << "Usage: " << program
      << " -a <host:port> [-o <output.pbscan>] [--camera]\n"
      << "  -a, --address <host:port>  Sensor server to record (required)\n"
      << "  -o, --output <file>        Recording to write [default: "
         "scan_<time>.pbscan]\n"
      << "  -c, --camera               Record the camera stream too (much "
         "larger files)\n"
      << "  -h, --help                 Show this help message\n"
      << "Ctrl-C stops the recording and closes the file.\n";
}

} // namespace

int main(int argc, char **argv) {
  std::string address;
  std::string output;
  bool record_camera = false;

  static const option long_options[] = {
      {"address", required_argument, nullptr, 'a'},
      {"output", required_argument, nullptr, 'o'},
      {"camera", no_argument, nullptr, 'c'},
      {"help", no_argument, nullptr, 'h'},
      {nullptr, 0, nullptr, 0}};

  int opt;
  while ((opt = getopt_long(argc, argv, "a:o:ch", long_options, nullptr)) !=
         -1) {
    switch (opt) {
    case 'a':
      address = optarg;
      break;
    case 'o':
      output = optarg;
      break;
    case 'c':
      record_camera = true;
      break;
    case 'h':
      print_usage(argv[0]);
      return 0;
    default:
      print_usage(argv[0]);
      return 1;
    }
  }

  if (optind < argc) {
    std::cerr << "Error: unexpected argument: " << argv[optind] << "\n";
    print_usage(argv[0]);
    return 1;
  }
  if (address.empty()) {
    std::cerr << "Error: a sensor server address is required.\n";
    print_usage(argv[0]);
    return 1;
  }

  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);

  const auto file = std::make_shared<msensor::File>();
  msensor::ScanRecorder recorder(file);
  std::atomic<bool> lidar_flow{false};
  std::atomic<bool> imu_flow{false};
  std::atomic<bool> wheel_odometry_flow{false};
  std::atomic<std::size_t> lidar_entries_saved{0};
  std::atomic<std::size_t> imu_entries_saved{0};
  std::atomic<std::size_t> wheel_odometry_entries_saved{0};

  if (!output.empty()) {
    if (!output.ends_with(".pbscan")) {
      output += ".pbscan";
    }
    recorder.start(output);
  } else {
    recorder.start();
  }

  // A recorder wants every sample, so it asks for the server's largest queues
  // (the caps in grpc/sensor_stream.hh): slack for a slow disk or network of
  // about 3 s of Mid360 scans (10 MB) at 21 Hz and 20 s of IMU samples at
  // 200 Hz. Wheel odometry is always asked for: it is small, and a server
  // without it costs one warning.
  msensor::SensorsRemoteClient client(
      address, {.scan_queue_size = 64,
                .imu_queue_size = 4000,
                .wheel_odometry = true,
                .wheel_odometry_queue_size = 4000});
  client.init();
  std::cout << "Connecting to " << address << "..." << std::endl;

  // The callbacks run on the reader threads; the recorder is thread-safe.
  client.setScanCallback([&](const msensor::Scan3DI &scan) {
    recorder.record(scan);
    ++lidar_entries_saved;
    if (!lidar_flow.exchange(true)) {
      std::cout << "Connected to " << address << "; Receiving LiDAR data"
                << std::endl;
    }
  });
  client.setImuCallback([&](const msensor::IMUData &imu) {
    recorder.record(imu);
    ++imu_entries_saved;
    if (!imu_flow.exchange(true)) {
      std::cout << "Connected to " << address << "; Receiving IMU data"
                << std::endl;
    }
  });
  client.setWheelOdometryCallback([&](const msensor::WheelOdometry &odometry) {
    recorder.record(odometry);
    ++wheel_odometry_entries_saved;
    if (!wheel_odometry_flow.exchange(true)) {
      std::cout << "Connected to " << address << "; Receiving wheel odometry"
                << std::endl;
    }
  });
  client.start();

  std::atomic<bool> camera_flow{false};
  std::atomic<std::size_t> camera_entries_saved{0};
  std::unique_ptr<msensor::RemoteCameraClient> camera;
  if (record_camera) {
    // The server's largest camera queue: slack for a slow disk.
    camera = std::make_unique<msensor::RemoteCameraClient>(address, 8);
    camera->setFrameCallback([&](const sensors::CameraStreamReply &frame) {
      recorder.record(frame);
      ++camera_entries_saved;
      if (!camera_flow.exchange(true)) {
        std::cout << "Connected to " << address << "; Receiving camera frames"
                  << std::endl;
      }
    });
    camera->start();
  }

  while (!g_should_stop.load()) {
    std::this_thread::sleep_for(kIdleSleep);
  }

  client.stop();
  if (camera) {
    camera->stop();
  }
  recorder.stop();
  std::cout << "Saved recording to " << recorder.getFilename() << std::endl;
  std::cout << "Saved entries - LiDAR: " << lidar_entries_saved
            << ", IMU: " << imu_entries_saved
            << ", Wheel odometry: " << wheel_odometry_entries_saved;
  if (camera) {
    std::cout << ", Camera: " << camera_entries_saved;
  }
  std::cout << std::endl;
  std::cout << "Lost entries - LiDAR: " << client.lostScans()
            << ", IMU: " << client.lostImuSamples()
            << ", Wheel odometry: " << client.lostWheelOdometrySamples();
  if (camera) {
    std::cout << ", Camera: " << camera->lostFrames();
  }
  std::cout << std::endl;
  return 0;
}
