// The camera drivers' JPEG encoding and time stamps. OpenCvCamera runs on
// GStreamer pipelines that need no device and only the core and base plugins.
#include "msensor/camera/jpeg.hh"
#include "msensor/camera/opencv_camera.hh"
#include "msensor/camera/sim_camera.hh"
#include "msensor/log/log.hh"
#include "msensor/timing/timing.hh"

#include <gtest/gtest.h>

#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

namespace {

using msensor::copyJpeg;
using msensor::encodeJpeg;

cv::Mat makeImage(int width, int height) {
  cv::Mat image(height, width, CV_8UC3);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      image.at<cv::Vec3b>(y, x) =
          cv::Vec3b(static_cast<uchar>(x * 4), static_cast<uchar>(y * 4), 3);
    }
  }
  return image;
}

TEST(Jpeg, EncodesAnImageOfTheSameSize) {
  const cv::Mat decoded =
      cv::imdecode(encodeJpeg(makeImage(64, 48), 85), cv::IMREAD_COLOR);
  ASSERT_FALSE(decoded.empty());
  EXPECT_EQ(decoded.cols, 64);
  EXPECT_EQ(decoded.rows, 48);
}

TEST(Jpeg, LowerQualityGivesFewerBytes) {
  const cv::Mat image = makeImage(320, 240);
  EXPECT_LT(encodeJpeg(image, 10).size(), encodeJpeg(image, 95).size());
}

TEST(Jpeg, ImagesThatCannotBeEncodedGiveNoBytes) {
  EXPECT_TRUE(encodeJpeg({}, 85).empty());
  // Two channels: neither gray nor color.
  EXPECT_TRUE(encodeJpeg(cv::Mat(8, 8, CV_8UC2, cv::Scalar(1, 2)), 85).empty());
}

TEST(Jpeg, CopiesRowColumnAndPaddedMatrices) {
  std::vector<uchar> bytes = encodeJpeg(makeImage(64, 32), 85);
  const int size = static_cast<int>(bytes.size());
  EXPECT_EQ(copyJpeg(cv::Mat(1, size, CV_8UC1, bytes.data())), bytes);
  EXPECT_EQ(copyJpeg(cv::Mat(size, 1, CV_8UC1, bytes.data())), bytes);
  // A column of a wider matrix: its bytes are not contiguous.
  cv::Mat wide(size, 3, CV_8UC1, cv::Scalar(0xAA));
  cv::Mat(size, 1, CV_8UC1, bytes.data()).copyTo(wide.col(1));
  ASSERT_FALSE(wide.col(1).isContinuous());
  EXPECT_EQ(copyJpeg(wide.col(1)), bytes);
  EXPECT_TRUE(copyJpeg({}).empty());
}

TEST(CameraDrivers, RejectJpegQualityOutsideZeroToHundred) {
  for (const int quality : {-1, 101}) {
    EXPECT_THROW(msensor::SimCamera{quality}, std::invalid_argument);
    EXPECT_THROW(msensor::OpenCvCamera("", {.jpeg_quality = quality}),
                 std::invalid_argument);
  }
  EXPECT_NO_THROW(msensor::SimCamera{0});
  EXPECT_NO_THROW(msensor::SimCamera{100});
}

/// Frames a pipeline delivers through OpenCvCamera until `count` arrived or
/// two seconds passed; empty if the pipeline cannot be opened.
std::vector<msensor::CameraFrame>
captureFrames(std::string pipeline, msensor::OpenCvCameraOptions options,
              size_t count) {
  msensor::OpenCvCamera camera(std::move(pipeline), options);
  if (!camera.isOpened()) {
    return {};
  }
  std::mutex m;
  std::condition_variable cv;
  std::vector<msensor::CameraFrame> frames;
  camera.setFrameCallback([&](msensor::CameraFrame frame) {
    std::lock_guard lock(m);
    frames.push_back(std::move(frame));
    cv.notify_all();
  });
  camera.startSampling();
  {
    std::unique_lock lock(m);
    cv.wait_for(lock, std::chrono::seconds(2),
                [&] { return frames.size() >= count; });
  }
  camera.stopSampling();
  camera.setFrameCallback({});
  return frames;
}

const std::string kTestSource =
    "videotestsrc ! video/x-raw,width=160,height=120,framerate=30/1 ! "
    "videoconvert ! ";
const std::string kSink = "appsink max-buffers=1 drop=true sync=false";

void expectDecodable(const std::vector<msensor::CameraFrame> &frames) {
  ASSERT_GE(frames.size(), 3U);
  for (size_t i = 0; i < frames.size(); ++i) {
    EXPECT_EQ(frames[i].header.sequence_number, i);
    const cv::Mat image = cv::imdecode(frames[i].jpeg, cv::IMREAD_COLOR);
    EXPECT_EQ(image.cols, 160);
    EXPECT_EQ(image.rows, 120);
    if (i > 0) {
      EXPECT_GT(frames[i].header.timestamp, frames[i - 1].header.timestamp);
    }
  }
}

TEST(OpenCvCamera, EncodesPixelsFromThePipeline) {
  const std::string pipeline =
      kTestSource + "video/x-raw,format=BGR ! " + kSink;
  const auto high = captureFrames(pipeline, {.jpeg_quality = 95}, 3);
  const auto low = captureFrames(pipeline, {.jpeg_quality = 10}, 3);
  expectDecodable(high);
  expectDecodable(low);
  EXPECT_LT(low.at(0).jpeg.size(), high.at(0).jpeg.size());
}

TEST(OpenCvCamera, PassesJpegFromThePipelineThroughUnchanged) {
  // Known JPEG images from a file, one buffer each, so that the test needs no
  // encoder plugin (jpegenc is not in the build image). Equal sizes, because
  // filesrc cuts the file into blocks; bytes after a JPEG's end are ignored.
  std::vector<std::vector<uchar>> images;
  size_t size = 0;
  for (const int quality : {50, 70, 90}) {
    images.push_back(encodeJpeg(makeImage(160, 120), quality));
    size = std::max(size, images.back().size());
  }
  const auto path = std::filesystem::temp_directory_path() /
                    ("msensor_camera_" + std::to_string(::getpid()) + ".mjpeg");
  {
    std::ofstream file(path, std::ios::binary);
    for (auto &image : images) {
      image.resize(size);
      file.write(reinterpret_cast<const char *>(image.data()),
                 static_cast<std::streamsize>(size));
    }
  }
  const auto frames =
      captureFrames("filesrc location=" + path.string() +
                        " blocksize=" + std::to_string(size) +
                        " ! image/jpeg,width=160,height=120,framerate=30/1 ! "
                        "appsink sync=false",
                    {.jpeg_source = true}, images.size());
  std::filesystem::remove(path);

  expectDecodable(frames);
  ASSERT_EQ(frames.size(), images.size());
  for (size_t i = 0; i < images.size(); ++i) {
    EXPECT_EQ(frames[i].jpeg, images[i]) << "frame " << i;
  }
}

/// Wall-clock milliseconds from `from` to `to`, both in ns.
double msBetween(uint64_t from, uint64_t to) {
  return (static_cast<double>(to) - static_cast<double>(from)) * 1e-6;
}

/// The stamp and the arrival (wall clock) of a pipeline's frames, until `count`
/// arrived or five seconds passed.
std::vector<std::pair<uint64_t, uint64_t>> captureStamps(std::string pipeline,
                                                         size_t count) {
  std::mutex m;
  std::condition_variable cv;
  std::vector<std::pair<uint64_t, uint64_t>> frames;
  msensor::OpenCvCamera camera(std::move(pipeline));
  camera.setFrameCallback([&](const msensor::CameraFrame &frame) {
    std::lock_guard lock(m);
    frames.emplace_back(frame.header.timestamp,
                        msensor::timing::getWallClockNs());
    cv.notify_all();
  });
  camera.startSampling();
  {
    std::unique_lock lock(m);
    cv.wait_for(lock, std::chrono::seconds(5),
                [&] { return frames.size() >= count; });
  }
  camera.stopSampling();
  return frames;
}

TEST(OpenCvCamera, StampsALiveFrameWithItsCaptureTime) {
  // Frames 200 ms apart that take another 120 ms to reach the driver, as the
  // exposure, the readout and the processing of a real camera do.
  constexpr double kPeriodMs = 200;
  constexpr double kDelayMs = 120;
  const auto frames = captureStamps(
      "videotestsrc is-live=true ! "
      "video/x-raw,format=BGR,width=160,height=120,framerate=5/1 ! "
      "identity sleep-time=120000 ! " +
          kSink,
      4);
  ASSERT_GE(frames.size(), 4U);
  for (size_t i = 0; i < frames.size(); ++i) {
    const auto [stamp, arrival] = frames[i];
    // The delay is in the stamp's distance from the arrival, not in the stamp.
    EXPECT_GT(msBetween(stamp, arrival), kDelayMs - 10) << "frame " << i;
    EXPECT_LT(msBetween(stamp, arrival), kDelayMs + 1000) << "frame " << i;
    if (i > 0) {
      const double periods = msBetween(frames[i - 1].first, stamp) / kPeriodMs;
      EXPECT_NEAR(periods, std::round(periods), 0.1) << "frame " << i;
    }
  }
}

TEST(OpenCvCamera, StampsAFrameThatIsNotLiveWhenItIsRead) {
  // Its buffer times are positions in the video, not moments: here they advance
  // by 33 ms per frame, and a frame takes 100 ms.
  const auto frames = captureStamps(
      "videotestsrc ! "
      "video/x-raw,format=BGR,width=160,height=120,framerate=30/1 ! "
      "identity sleep-time=100000 ! " +
          kSink,
      5);
  ASSERT_GE(frames.size(), 5U);
  for (size_t i = 0; i < frames.size(); ++i) {
    const auto [stamp, arrival] = frames[i];
    EXPECT_GE(arrival, stamp) << "frame " << i;
    // Taken for capture times they would be 67 ms further off every frame.
    EXPECT_LT(msBetween(stamp, arrival), 100) << "frame " << i;
  }
}

TEST(OpenCvCamera, LogsWhyAPipelineDeliversNothing) {
  std::mutex m;
  std::condition_variable cv;
  std::string logged;
  msensor::log::setSink([&](msensor::log::Level, std::string_view message) {
    std::lock_guard lock(m);
    logged.append(message).append("\n");
    cv.notify_all();
  });
  const auto logs = [&](const std::string &pipeline, const char *expected) {
    msensor::OpenCvCamera camera{std::string(pipeline)};
    camera.startSampling();
    std::unique_lock lock(m);
    const bool found = cv.wait_for(lock, std::chrono::seconds(5), [&] {
      return logged.find(expected) != std::string::npos;
    });
    EXPECT_TRUE(found) << pipeline << " logged: " << logged;
    logged.clear();
  };
  // A pixel format that the driver does not take.
  logs("videotestsrc ! video/x-raw,format=NV12 ! " + kSink, "not-negotiated");
  logs("videotestsrc num-buffers=2 ! " + kSink, "has ended");
  msensor::log::setSink({});
}

TEST(OpenCvCamera, ReleaseWhileSamplingStopsIt) {
  msensor::OpenCvCamera camera(kTestSource + "video/x-raw,format=BGR ! " +
                               kSink);
  camera.setFrameCallback([](msensor::CameraFrame) {});
  camera.startSampling();
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  camera.release();
  EXPECT_FALSE(camera.isOpened());
  camera.release();
}

TEST(OpenCvCamera, EncodesGrayAndPaddedRows) {
  // 3 x 158 bytes per row: GStreamer pads the rows to a multiple of 4.
  for (const std::string format : {"BGR", "BGRx", "GRAY8"}) {
    const auto frames = captureFrames(
        "videotestsrc pattern=white ! video/x-raw,format=" + format +
            ",width=158,height=120,framerate=30/1 ! " + kSink,
        {}, 1);
    ASSERT_FALSE(frames.empty()) << format;
    const cv::Mat image = cv::imdecode(frames[0].jpeg, cv::IMREAD_COLOR);
    ASSERT_EQ(image.size(), cv::Size(158, 120)) << format;
    // Padding taken for pixels would leave dark ones.
    double darkest = 0;
    cv::minMaxLoc(image.reshape(1), &darkest);
    EXPECT_GT(darkest, 200) << format;
  }
}

TEST(OpenCvCamera, APipelineThatCannotStartIsNotOpened) {
  const auto start = std::chrono::steady_clock::now();
  for (const std::string pipeline :
       {"", "nosuchelement ! appsink", "videotestsrc ! fakesink", "appsink",
        "( videotestsrc ! appsink )",
        "filesrc location=/nonexistent ! image/jpeg ! appsink"}) {
    msensor::OpenCvCamera camera{std::string(pipeline)};
    EXPECT_FALSE(camera.isOpened()) << pipeline;
    // Its loop only waits; stopping it does not.
    camera.setFrameCallback([](msensor::CameraFrame) { FAIL(); });
    camera.startSampling();
  }
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(5));
}

TEST(OpenCvCamera, APipelineWithoutFramesHoldsUpNeitherStartNorStop) {
  const auto start = std::chrono::steady_clock::now();
  for (const bool with_consumer : {false, true}) {
    msensor::OpenCvCamera camera(
        "appsrc is-live=true ! "
        "video/x-raw,format=BGR,width=160,height=120,framerate=30/1 ! " +
        kSink);
    EXPECT_TRUE(camera.isOpened());
    if (with_consumer) {
      camera.setFrameCallback([](msensor::CameraFrame) { FAIL(); });
    }
    camera.startSampling();
    // Let the capture thread get into its wait for a frame.
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(5));
}

} // namespace
