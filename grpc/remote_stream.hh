#pragma once

// Private to RemoteSensor (remote_sensors.hh): the reader of one server stream,
// with its reconnects and its loss bookkeeping.

#include <grpcpp/client_context.h>
#include <grpcpp/support/status.h>
#include <grpcpp/support/sync_stream.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stop_token>
#include <thread>
#include <utility>

#include "msensor/interface/CallbackSlot.hh"
#include "msensor/log/log.hh"
#include "sequence_gap_counter.hh"
#include "stream_status.hh"

namespace msensor::detail {

inline constexpr std::chrono::milliseconds kReconnectDelay{1000};

inline void interruptibleSleep(std::stop_token st,
                               std::chrono::milliseconds d) {
  std::mutex m;
  std::condition_variable_any cv;
  std::unique_lock lock(m);
  cv.wait_for(lock, st, d, [] { return false; });
}

/// Loss bookkeeping of one stream, on its reader thread: counts the gaps in
/// the sequence numbers into `total` and warns about them, at most once per
/// second. It only observes; it never touches the samples.
class LossTracker {
public:
  LossTracker(const char *name, std::atomic<uint64_t> &total)
      : name_(name), total_(total) {}

  /// A new connection starts a new stream: its first number means nothing.
  void reconnected() noexcept { gap_.reset(); }

  void observe(uint32_t sequence_number) {
    const uint32_t lost = gap_.observe(sequence_number);
    if (lost == 0) {
      return;
    }
    const uint64_t total =
        total_.fetch_add(lost, std::memory_order_relaxed) + lost;
    unreported_ += lost;
    const auto now = std::chrono::steady_clock::now();
    if (warned_ && now - last_warn_ < std::chrono::seconds(1)) {
      return;
    }
    log::warn("Remote {} stream: {} sample(s) lost (sequence number gap, "
              "now at {}); {} lost since the client started.",
              name_, unreported_, sequence_number, total);
    unreported_ = 0;
    last_warn_ = now;
    warned_ = true;
  }

private:
  const char *name_;
  std::atomic<uint64_t> &total_;
  SequenceGapCounter gap_;
  uint64_t unreported_ = 0; // lost since the last warning
  std::chrono::steady_clock::time_point last_warn_;
  bool warned_ = false;
};

/**
 * @brief Receives one stream of a sensor server on a thread of its own and
 * hands every sample to a callback.
 *
 * The end of a stream is taken as temporary: it is opened again after
 * kReconnectDelay, so a running consumer survives a server restart or a
 * playback that reaches its end.
 */
template <class Sample, class Message> class RemoteStream {
public:
  /// Starts the RPC; called on the reader thread for every connection.
  using Open =
      std::function<std::unique_ptr<grpc::ClientReaderInterface<Message>>(
          grpc::ClientContext *)>;
  using Convert = Sample (*)(const Message &);

  /// `name` is the sensor's name in the log.
  RemoteStream(const char *name, Open open, Convert convert)
      : name_(name), open_(std::move(open)), convert_(convert) {}

  /// The consumer; it may change while the stream runs (see CallbackSlot).
  void setCallback(typename CallbackSlot<Sample>::Callback callback) {
    callback_.setCallback(std::move(callback));
  }

  /// Starts the reader thread. No-op if it runs already.
  void start() {
    if (!reader_.joinable()) {
      reader_ =
          std::jthread([this](const std::stop_token &stop) { run(stop); });
    }
  }

  /// Ends the stream and joins the reader thread. No-op if it does not run.
  void stop() {
    reader_ = std::jthread(); // the old one is asked to stop and joined
  }

  /// Whether it is started. Not thread-safe with start() and stop().
  bool started() const noexcept { return reader_.joinable(); }

  /// Samples missing from the stream since construction.
  uint64_t lost() const noexcept {
    return lost_.load(std::memory_order_relaxed);
  }

  /// Time since the last sample arrived; nullopt before the first.
  std::optional<std::chrono::milliseconds> lastSampleAge() const noexcept {
    const Clock::time_point arrival =
        last_arrival_.load(std::memory_order_relaxed);
    if (arrival == kNever) {
      return std::nullopt;
    }
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::max(Clock::duration::zero(), Clock::now() - arrival));
  }

private:
  using Clock = std::chrono::steady_clock;
  static constexpr Clock::time_point kNever = Clock::time_point::min();

  // Reader thread.
  void run(const std::stop_token &stop) {
    LossTracker loss(name_, lost_);
    bool absence_reported = false;
    while (!stop.stop_requested()) {
      grpc::ClientContext context;
      // Ends a Read() that waits on a silent stream.
      const std::stop_callback cancel(stop, [&] { context.TryCancel(); });

      loss.reconnected();
      const auto reader = open_(&context);
      Message message;
      while (reader->Read(&message)) {
        last_arrival_.store(Clock::now(), std::memory_order_relaxed);
        absence_reported = false;
        Sample sample = convert_(message);
        loss.observe(sample.header.sequence_number);
        callback_.emit(std::move(sample));
      }
      const grpc::Status status = reader->Finish();

      if (stop.stop_requested()) {
        return;
      }
      if (isSensorNotAvailable(status)) {
        if (!absence_reported) {
          log::warn("The server has no {}: nothing is received from it (still "
                    "asking once a second).",
                    name_);
          absence_reported = true;
        }
      } else if (status.ok()) {
        log::warn("Remote {} stream ended; reconnecting.", name_);
      } else {
        log::warn("Unable to read remote {}: {}", name_,
                  status.error_message());
      }
      interruptibleSleep(stop, kReconnectDelay);
    }
  }

  const char *name_;
  const Open open_;
  const Convert convert_;
  CallbackSlot<Sample> callback_;
  std::atomic<uint64_t> lost_{0};
  std::atomic<Clock::time_point> last_arrival_{kNever};
  std::jthread reader_; // last: joined before the members above are destroyed
};

} // namespace msensor::detail
