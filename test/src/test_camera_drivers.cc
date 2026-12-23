// The camera drivers' JPEG encoding. OpenCvCamera runs on GStreamer's test
// source, which needs no device; its tests are skipped where OpenCV has no
// GStreamer.
#include "msensor/camera/jpeg.hh"
#include "msensor/camera/opencv_camera.hh"
#include "msensor/camera/sim_camera.hh"

#include <gtest/gtest.h>

#include <opencv2/imgcodecs.hpp>

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <stdexcept>
#include <string>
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

bool hasGStreamer() {
  return msensor::OpenCvCamera(kTestSource + "video/x-raw,format=BGR ! " + kSink)
      .isOpened();
}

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
  if (!hasGStreamer()) {
    GTEST_SKIP() << "OpenCV has no GStreamer";
  }
  const std::string pipeline =
      kTestSource + "video/x-raw,format=BGR ! " + kSink;
  const auto high = captureFrames(pipeline, {.jpeg_quality = 95}, 3);
  const auto low = captureFrames(pipeline, {.jpeg_quality = 10}, 3);
  expectDecodable(high);
  expectDecodable(low);
  EXPECT_LT(low.at(0).jpeg.size(), high.at(0).jpeg.size());
}

TEST(OpenCvCamera, PassesJpegFromThePipelineThrough) {
  if (!hasGStreamer()) {
    GTEST_SKIP() << "OpenCV has no GStreamer";
  }
  expectDecodable(captureFrames(kTestSource + "jpegenc ! " + kSink,
                                {.jpeg_source = true}, 3));
}

} // namespace
