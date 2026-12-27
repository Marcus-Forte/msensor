#include "msensor/recorder/scan_player.hh"
#include "recording.pb.h"
#include <filesystem>
#include <format>
#include <getopt.h>
#include <iostream>

static void printUsage() {
  std::cerr << "Usage: scan_checker -f <recording.pbscan>" << std::endl;
}

int main(int argc, char **argv) {
  if (argc < 2) {
    printUsage();
    exit(0);
  }
  std::string file;
  int opt;
  while ((opt = getopt(argc, argv, "f:")) != -1) {
    switch (opt) {
    case 'f':
      file = optarg;
      break;

    default:
      printUsage();
      exit(0);
    }
  }

  if (!std::filesystem::exists(file)) {
    std::cerr << "File does not exist: " << file << std::endl;
    exit(-1);
  }

  msensor::ScanPlayer player(file);

  size_t nr_imu_entries = 0;
  size_t nr_scan_entries = 0;
  size_t nr_camera_entries = 0;
  size_t nr_wheel_odometry_entries = 0;

  while (player.next()) {
    const auto &entry = player.getLastEntry();

    switch (entry.entry_case()) {
    case sensors::RecordingEntry::kScan:
      nr_scan_entries++;
      break;

    case sensors::RecordingEntry::kImu:
      nr_imu_entries++;
      break;

    case sensors::RecordingEntry::kCamera:
      nr_camera_entries++;
      break;

    case sensors::RecordingEntry::kWheelOdometry:
      nr_wheel_odometry_entries++;
      break;

    default:
      break;
    }
  }

  std::cout << std::format(
      "Scans: {}, Imu: {}, Camera: {}, Wheel odometry: {}\n", nr_scan_entries,
      nr_imu_entries, nr_camera_entries, nr_wheel_odometry_entries);
}