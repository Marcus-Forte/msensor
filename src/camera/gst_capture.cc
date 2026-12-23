#include "gst_capture.hh"

#include <gst/video/video.h>

#include "msensor/log/log.hh"
#include "msensor/timing/timing.hh"

namespace msensor {

namespace {

// What read() can hand to the JPEG encoder; a pipeline that offers several gets
// the first one.
constexpr auto kSinkCaps =
    "video/x-raw,format=(string){BGR,BGRx,BGRA,GRAY8}; image/jpeg";

/// The first appsink of a pipeline (a new reference), or nullptr.
GstAppSink *findAppSink(GstElement *pipeline) {
  GstAppSink *sink = nullptr;
  GstIterator *it =
      gst_bin_iterate_all_by_element_factory_name(GST_BIN(pipeline), "appsink");
  GValue item = G_VALUE_INIT;
  if (gst_iterator_next(it, &item) == GST_ITERATOR_OK) {
    sink = GST_APP_SINK(g_value_dup_object(&item));
    g_value_unset(&item);
  }
  gst_iterator_free(it);
  return sink;
}

cv::Mat copyPixels(GstBuffer *buffer, const GstCaps *caps) {
  GstVideoInfo info;
  if (!gst_video_info_from_caps(&info, caps)) {
    return {};
  }
  GstVideoFrame frame;
  if (!gst_video_frame_map(&frame, &info, buffer, GST_MAP_READ)) {
    return {};
  }
  const cv::Mat pixels(GST_VIDEO_FRAME_HEIGHT(&frame),
                       GST_VIDEO_FRAME_WIDTH(&frame),
                       CV_8UC(GST_VIDEO_FRAME_COMP_PSTRIDE(&frame, 0)),
                       GST_VIDEO_FRAME_PLANE_DATA(&frame, 0),
                       GST_VIDEO_FRAME_PLANE_STRIDE(&frame, 0));
  cv::Mat copy = pixels.clone();
  gst_video_frame_unmap(&frame);
  return copy;
}

cv::Mat copyBytes(GstBuffer *buffer) {
  GstMapInfo map;
  if (!gst_buffer_map(buffer, &map, GST_MAP_READ)) {
    return {};
  }
  cv::Mat copy =
      cv::Mat(1, static_cast<int>(map.size), CV_8UC1, map.data).clone();
  gst_buffer_unmap(buffer, &map);
  return copy;
}

} // namespace

GstCapture::GstCapture(const std::string &pipeline) {
  GError *error = nullptr;
  if (gst_init_check(nullptr, nullptr, &error)) {
    pipeline_ = gst_parse_launch_full(pipeline.c_str(), nullptr,
                                      GST_PARSE_FLAG_FATAL_ERRORS, &error);
  }
  if (pipeline_ == nullptr) {
    log::error("Camera: cannot create the pipeline: {}",
               error != nullptr ? error->message : "unknown error");
    g_clear_error(&error);
    return;
  }
  g_clear_error(&error);
  gst_object_ref_sink(pipeline_);
  if (!GST_IS_PIPELINE(pipeline_)) {
    // It would have no clock and no bus of its own.
    log::error("Camera: the pipeline must be a chain of elements, neither a "
               "single one nor in parentheses.");
    close();
    return;
  }

  sink_ = findAppSink(pipeline_);
  if (sink_ == nullptr) {
    log::error("Camera: the pipeline has no appsink.");
    close();
    return;
  }
  GstCaps *caps = gst_caps_from_string(kSinkCaps);
  gst_app_sink_set_caps(sink_, caps);
  gst_caps_unref(caps);
  if (gst_app_sink_get_max_buffers(sink_) == 0) {
    // Unlimited: a slow reader would fill the memory.
    gst_app_sink_set_max_buffers(sink_, 1);
  }

  // Only a live source stamps its buffers with their capture time. Such a
  // pipeline tells by producing nothing while it is paused.
  const GstStateChangeReturn paused =
      gst_element_set_state(pipeline_, GST_STATE_PAUSED);
  live_ = paused == GST_STATE_CHANGE_NO_PREROLL;
  if (paused == GST_STATE_CHANGE_FAILURE ||
      gst_element_set_state(pipeline_, GST_STATE_PLAYING) ==
          GST_STATE_CHANGE_FAILURE) {
    checkErrors();
    log::error("Camera: cannot start the pipeline.");
    close();
  }
}

GstCapture::~GstCapture() { close(); }

void GstCapture::close() {
  if (pipeline_ != nullptr) {
    gst_element_set_state(pipeline_, GST_STATE_NULL);
  }
  gst_clear_object(&sink_);
  gst_clear_object(&pipeline_);
}

bool GstCapture::isRunning() const { return isOpened() && !failed_ && !ended_; }

void GstCapture::checkErrors() {
  GstBus *bus = gst_element_get_bus(pipeline_);
  // This also discards the other messages, which nobody else reads.
  while (GstMessage *message = gst_bus_pop_filtered(bus, GST_MESSAGE_ERROR)) {
    GError *error = nullptr;
    gchar *details = nullptr; // e.g. "... reason not-negotiated"
    gst_message_parse_error(message, &error, &details);
    log::error("Camera: {}: {} ({})", GST_MESSAGE_SRC_NAME(message),
               error->message, details != nullptr ? details : "no details");
    g_clear_error(&error);
    g_free(details);
    gst_message_unref(message);
    failed_ = true;
  }
  gst_object_unref(bus);
}

GstSample *GstCapture::pull() {
  if (!isOpened()) {
    return nullptr;
  }
  GstSample *sample = gst_app_sink_try_pull_sample(
      sink_, std::chrono::nanoseconds(kReadTimeout).count());
  checkErrors();
  if (sample == nullptr && !ended_ && gst_app_sink_is_eos(sink_)) {
    ended_ = true;
    if (!failed_) {
      log::warn("Camera: the pipeline has ended.");
    }
  }
  return sample;
}

std::uint64_t GstCapture::captureTime(GstSample *sample) const {
  // The buffer's age on the pipeline's own clock, taken off the wall clock:
  // the two need not be related, and the wall clock may be adjusted. They are
  // read back to back, because time spent in between would count as age.
  const GstClockTime captured =
      live_ ? gst_segment_to_running_time(
                  gst_sample_get_segment(sample), GST_FORMAT_TIME,
                  GST_BUFFER_PTS(gst_sample_get_buffer(sample)))
            : GST_CLOCK_TIME_NONE;
  const GstClockTime running = gst_element_get_current_running_time(pipeline_);
  const std::uint64_t now = timing::getWallClockNs();
  if (!GST_CLOCK_TIME_IS_VALID(captured) || !GST_CLOCK_TIME_IS_VALID(running) ||
      captured > running) {
    return now;
  }
  return now - (running - captured);
}

bool GstCapture::read(Frame &frame) {
  GstSample *sample = pull();
  if (sample == nullptr) {
    return false;
  }
  frame.timestamp = captureTime(sample);
  GstBuffer *buffer = gst_sample_get_buffer(sample);
  const GstCaps *caps = gst_sample_get_caps(sample);
  const bool jpeg =
      gst_structure_has_name(gst_caps_get_structure(caps, 0), "image/jpeg");
  frame.image = jpeg ? copyBytes(buffer) : copyPixels(buffer, caps);
  gst_sample_unref(sample);
  return !frame.image.empty();
}

bool GstCapture::skip() {
  GstSample *sample = pull();
  if (sample == nullptr) {
    return false;
  }
  gst_sample_unref(sample);
  return true;
}

} // namespace msensor
