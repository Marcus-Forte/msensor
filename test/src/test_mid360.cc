// The Mid360 driver on a fake Livox SDK: this file defines the SDK functions
// the driver calls, so the linker does not take the real ones from the SDK's
// static library.
#include "msensor/factory/mid360_factory.hh"
#include "msensor/lidar/mid360.hh"

#include <gtest/gtest.h>

#include <livox_lidar_api.h>
#include <livox_lidar_def.h>

#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

/// One control command as the SDK received it.
struct Control {
  LivoxLidarAsyncControlCallback callback;
  void *client_data;

  void reply(livox_status status,
             std::optional<uint8_t> ret_code = std::nullopt) const {
    LivoxLidarAsyncControlResponse response{};
    response.ret_code = ret_code.value_or(0);
    callback(status, 1, ret_code ? &response : nullptr, client_data);
  }
};

struct FakeSdk {
  /// What the SDK does with a control command; returns its immediate status.
  std::function<livox_status(const Control &)> on_control =
      [](const Control &control) {
        control.reply(kLivoxLidarStatusSuccess, 0);
        return kLivoxLidarStatusSuccess;
      };
  std::vector<int> modes;
  std::vector<int> patterns;
  bool started = false;
  LivoxLidarPointCloudCallBack on_points = nullptr;
  void *points_client = nullptr;
};
FakeSdk sdk;

} // namespace

bool LivoxLidarSdkInit(const char *, const char *, const LivoxLidarLoggerCfgInfo *) {
  return true;
}
bool LivoxLidarSdkStart() { return sdk.started = true; }
void LivoxLidarSdkUninit() { sdk.started = false; }
void SetLivoxLidarInfoChangeCallback(LivoxLidarInfoChangeCallback callback,
                                     void *client_data) {
  LivoxLidarInfo info{};
  callback(1, &info, client_data);
}
void SetLivoxLidarImuDataCallback(LivoxLidarImuDataCallback, void *) {}
void SetLivoxLidarPointCloudCallBack(LivoxLidarPointCloudCallBack callback,
                                     void *client_data) {
  sdk.on_points = callback;
  sdk.points_client = client_data;
}
livox_status SetLivoxLidarWorkMode(uint32_t, LivoxLidarWorkMode mode,
                                   LivoxLidarAsyncControlCallback callback,
                                   void *client_data) {
  sdk.modes.push_back(mode);
  return sdk.on_control({callback, client_data});
}
livox_status SetLivoxLidarScanPattern(uint32_t, LivoxLidarScanPattern pattern,
                                      LivoxLidarAsyncControlCallback callback,
                                      void *client_data) {
  sdk.patterns.push_back(pattern);
  return sdk.on_control({callback, client_data});
}

namespace {

using msensor::Mid360;

class Mid360Test : public ::testing::Test {
protected:
  void SetUp() override { sdk = FakeSdk{}; }
};

TEST_F(Mid360Test, ReplyFromAnotherThreadCompletesTheCommand) {
  Mid360 lidar("unused.json", 2);
  lidar.init();
  std::thread device;
  sdk.on_control = [&](const Control &control) {
    device = std::thread([control] {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      control.reply(kLivoxLidarStatusSuccess, 0);
    });
    return kLivoxLidarStatusSuccess;
  };
  EXPECT_NO_THROW(lidar.setMode(Mid360::Mode::PowerSave));
  device.join();
  EXPECT_EQ(sdk.modes, std::vector<int>{kLivoxLidarWakeUp});
}

// The SDK reports a timeout itself after the driver gave up; with a reply slot
// on the driver's stack that wrote to a dead frame.
TEST_F(Mid360Test, LateRepliesAreIgnored) {
  std::vector<Control> unanswered;
  {
    Mid360 lidar("unused.json", 2);
    lidar.init();
    sdk.on_control = [&](const Control &control) {
      unanswered.push_back(control);
      return kLivoxLidarStatusSuccess;
    };
    EXPECT_THROW(lidar.setMode(Mid360::Mode::Normal), std::runtime_error);
    ASSERT_EQ(unanswered.size(), 1U);

    // A late reply does not complete the next command either.
    sdk.on_control = [&](const Control &) {
      unanswered[0].reply(kLivoxLidarStatusTimeout);
      return kLivoxLidarStatusSuccess;
    };
    const auto start = Clock::now();
    EXPECT_THROW(lidar.setScanPattern(Mid360::ScanPattern::Repetitive),
                 std::runtime_error);
    EXPECT_GE(Clock::now() - start, std::chrono::milliseconds(900));
  }
  // Even after the driver is gone.
  unanswered[0].reply(kLivoxLidarStatusSuccess, 0);
}

// A failed send calls back at once without a response, and again when the same
// command times out.
TEST_F(Mid360Test, FailedSendThrowsAtOnceAndItsSecondCallbackIsIgnored) {
  Mid360 lidar("unused.json", 2);
  lidar.init();
  std::optional<Control> failed;
  sdk.on_control = [&](const Control &control) {
    failed = control;
    control.reply(kLivoxLidarStatusSendFailed);
    return kLivoxLidarStatusSuccess; // as the real SDK returns
  };
  const auto start = Clock::now();
  EXPECT_THROW(lidar.setMode(Mid360::Mode::Normal), std::runtime_error);
  EXPECT_LT(Clock::now() - start, std::chrono::milliseconds(500));
  failed->reply(kLivoxLidarStatusTimeout);
}

TEST_F(Mid360Test, CommandForAnUnknownDeviceThrowsAtOnce) {
  Mid360 lidar("unused.json", 2);
  lidar.init();
  sdk.on_control = [](const Control &) { return kLivoxLidarStatusSendFailed; };
  const auto start = Clock::now();
  EXPECT_THROW(lidar.setMode(Mid360::Mode::Normal), std::runtime_error);
  EXPECT_LT(Clock::now() - start, std::chrono::milliseconds(500));
}

TEST_F(Mid360Test, SuccessWithoutAResponseIsAccepted) {
  Mid360 lidar("unused.json", 2);
  lidar.init();
  sdk.on_control = [](const Control &control) {
    control.reply(kLivoxLidarStatusSuccess);
    return kLivoxLidarStatusSuccess;
  };
  EXPECT_NO_THROW(lidar.setMode(Mid360::Mode::Normal));
}

TEST_F(Mid360Test, AccumulatesPacketsIntoScans) {
  Mid360 lidar("unused.json", 2);
  lidar.init();
  std::vector<msensor::Scan3DI> scans;
  lidar.setScanCallback(
      [&](msensor::Scan3DI scan) { scans.push_back(std::move(scan)); });

  constexpr uint32_t kPoints = 3;
  std::vector<uint8_t> buffer(sizeof(LivoxLidarEthernetPacket) +
                              kPoints * sizeof(LivoxLidarCartesianHighRawPoint));
  auto *packet = reinterpret_cast<LivoxLidarEthernetPacket *>(buffer.data());
  packet->dot_num = kPoints;
  for (uint64_t i = 0; i < 4; ++i) {
    const uint64_t timestamp = 1000 + i;
    std::memcpy(packet->timestamp, &timestamp, sizeof(timestamp));
    LivoxLidarCartesianHighRawPoint point{};
    point.x = 1500; // mm
    point.reflectivity = 42;
    std::memcpy(packet->data, &point, sizeof(point));
    sdk.on_points(1, 0, packet, sdk.points_client);
  }
  ASSERT_EQ(scans.size(), 2U);
  EXPECT_EQ(scans[0].header.timestamp, 1000U); // the first packet's
  EXPECT_EQ(scans[1].header.timestamp, 1002U);
  EXPECT_EQ(scans[1].header.sequence_number, 1U);
  ASSERT_EQ(scans[0].points.size(), 2 * kPoints);
  EXPECT_FLOAT_EQ(scans[0].points[0].x, 1.5F);
  EXPECT_FLOAT_EQ(scans[0].points[0].intensity, 42.0F);
}

class MakeMid360 : public Mid360Test {
protected:
  void SetUp() override {
    Mid360Test::SetUp();
    path_ = std::filesystem::temp_directory_path() /
            ("msensor_mid360_" + std::to_string(::getpid()) + ".json");
    std::ofstream(path_) << "{}";
    config_.config = path_.string();
  }
  void TearDown() override { std::filesystem::remove(path_); }

  std::filesystem::path path_;
  msensor::Config::Mid360Config config_;
};

TEST_F(MakeMid360, DefaultsToNormalAndNonRepetitive) {
  const auto lidar = msensor::makeMid360(config_);
  ASSERT_TRUE(lidar);
  EXPECT_TRUE(sdk.started);
  EXPECT_EQ(sdk.modes, std::vector<int>{kLivoxLidarNormal});
  EXPECT_EQ(sdk.patterns, std::vector<int>{kLivoxLidarScanPatternNoneRepetive});
}

TEST_F(MakeMid360, AppliesTheConfiguredScanPattern) {
  config_.scan_pattern = "repetitive";
  msensor::makeMid360(config_);
  config_.scan_pattern = "low_frame_rate";
  msensor::makeMid360(config_);
  EXPECT_EQ(sdk.patterns,
            (std::vector<int>{kLivoxLidarScanPatternRepetive,
                              kLivoxLidarScanPatternRepetiveLowFrameRate}));
}

TEST_F(MakeMid360, PowerSaveSetsNoScanPattern) {
  config_.mode = "power_save";
  msensor::makeMid360(config_);
  EXPECT_EQ(sdk.modes, std::vector<int>{kLivoxLidarWakeUp});
  EXPECT_TRUE(sdk.patterns.empty());
}

TEST_F(MakeMid360, MissingConfigFileThrows) {
  config_.config.clear();
  EXPECT_THROW(msensor::makeMid360(config_), std::runtime_error);
  config_.config = "/nonexistent/mid360.json";
  EXPECT_THROW(msensor::makeMid360(config_), std::runtime_error);
}

} // namespace
