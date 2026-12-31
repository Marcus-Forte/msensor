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
#include "remote_sensors.hh"

namespace {
constexpr auto kIdleSleep = std::chrono::milliseconds(100);

std::atomic_bool g_should_stop = false;

void request_stop(int) { g_should_stop = true; }

void print_usage(const char *program) {
  std::cout
      << "Usage: " << program
      << " -a <host:port> [-o <output.pbscan>]\n"
      << "  -a, --address <host:port>  Sensor server to record (required)\n"
      << "  -o, --output <file>        Recording to write [default: "
         "scan_<time>.pbscan]\n"
      << "  -h, --help                 Show this help message\n"
      << "Ctrl-C stops the recording and closes the file.\n";
}

} // namespace

int main(int argc, char **argv) {
  std::string address;
  std::string output;

  static const option long_options[] = {
      {"address", required_argument, nullptr, 'a'},
      {"output", required_argument, nullptr, 'o'},
      {"help", no_argument, nullptr, 'h'},
      {nullptr, 0, nullptr, 0}};

  int opt;
  while ((opt = getopt_long(argc, argv, "a:o:h", long_options, nullptr)) !=
         -1) {
    switch (opt) {
    case 'a':
      address = optarg;
      break;
    case 'o':
      output = optarg;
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
  std::atomic<std::size_t> scans_received{0};
  std::atomic<std::size_t> imu_samples_received{0};
  std::atomic<std::size_t> frames_received{0};

  if (!output.empty()) {
    if (!output.ends_with(".pbscan")) {
      output += ".pbscan";
    }
    recorder.start(output);
  } else {
    recorder.start();
  }

  // A recorder wants every sample, so it asks for the server's largest queues
  // (kLidarQueueLimits, kImuQueueLimits and kCameraQueueLimits in
  // grpc/sensor_stream.hh): slack for a slow network of about 3 s of Mid360
  // scans (10 MB) at 21 Hz and 20 s of IMU samples at 200 Hz.
  const msensor::ServerConnection server(address);
  msensor::RemoteLidar lidar(server, 64);
  msensor::RemoteImu imu(server, 4000);
  msensor::RemoteCamera camera(server, 8);
  std::cout << "Connecting to " << address << "..." << std::endl;

  // The callbacks run on the reader threads; the recorder is thread-safe.
  const auto save = [&](std::atomic<std::size_t> &received, const char *what) {
    return [&, what](const auto &sample) {
      recorder.record(sample);
      if (received++ == 0) {
        std::cout << "Connected to " << address << "; Receiving " << what
                  << std::endl;
      }
    };
  };
  lidar.setScanCallback(save(scans_received, "LiDAR data"));
  imu.setImuCallback(save(imu_samples_received, "IMU data"));
  camera.setFrameCallback(save(frames_received, "camera frames"));
  lidar.startSampling();
  imu.startSampling();
  camera.startSampling();

  while (!g_should_stop.load() && recorder.error().empty()) {
    std::this_thread::sleep_for(kIdleSleep);
  }

  lidar.stopSampling();
  imu.stopSampling();
  camera.stopSampling();
  recorder.stop();
  std::cout << "Saved recording to " << recorder.getFilename() << std::endl;
  std::cout << "Received entries - LiDAR: " << scans_received
            << ", IMU: " << imu_samples_received
            << ", Camera: " << frames_received << std::endl;
  std::cout << "Lost entries - LiDAR: " << lidar.lost()
            << ", IMU: " << imu.lost() << ", Camera: " << camera.lost()
            << ", Recorder: " << recorder.lost() << std::endl;
  if (const std::string error = recorder.error(); !error.empty()) {
    std::cerr << "Error: the recording ends early: " << error << std::endl;
    return 1;
  }
  return 0;
}
