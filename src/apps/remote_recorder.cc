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
  std::atomic<std::size_t> scans_saved{0};
  std::atomic<std::size_t> imu_samples_saved{0};
  std::atomic<std::size_t> frames_saved{0};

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
  // grpc/sensor_stream.hh): slack for a slow disk or network of about 3 s of
  // Mid360 scans (10 MB) at 21 Hz and 20 s of IMU samples at 200 Hz.
  msensor::SensorsRemoteClient client(address, {.scan_queue_size = 64,
                                                .imu_queue_size = 4000,
                                                .frame_queue_size = 8,
                                                .camera = record_camera});
  std::cout << "Connecting to " << address << "..." << std::endl;

  // The callbacks run on the reader threads; the recorder is thread-safe.
  const auto save = [&](std::atomic<std::size_t> &saved, const char *what) {
    return [&, what](const auto &sample) {
      recorder.record(sample);
      if (saved++ == 0) {
        std::cout << "Connected to " << address << "; Receiving " << what
                  << std::endl;
      }
    };
  };
  client.setScanCallback(save(scans_saved, "LiDAR data"));
  client.setImuCallback(save(imu_samples_saved, "IMU data"));
  if (record_camera) {
    client.setFrameCallback(save(frames_saved, "camera frames"));
  }
  client.start();

  while (!g_should_stop.load()) {
    std::this_thread::sleep_for(kIdleSleep);
  }

  client.stop();
  recorder.stop();
  std::cout << "Saved recording to " << recorder.getFilename() << std::endl;
  std::cout << "Saved entries - LiDAR: " << scans_saved
            << ", IMU: " << imu_samples_saved;
  if (record_camera) {
    std::cout << ", Camera: " << frames_saved;
  }
  std::cout << std::endl;
  std::cout << "Lost entries - LiDAR: " << client.lostScans()
            << ", IMU: " << client.lostImuSamples();
  if (record_camera) {
    std::cout << ", Camera: " << client.lostFrames();
  }
  std::cout << std::endl;
  return 0;
}
