#pragma once

// Private to msensor's remote clients: the reconnecting read loop of one
// server stream and its loss bookkeeping.

#include <grpcpp/client_context.h>
#include <grpcpp/support/status.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <stop_token>
#include <string>
#include <utility>

#include "msensor/log/log.hh"
#include "sequence_gap_counter.hh"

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

/// What readLoop does by default when a stream ends: say so and try again.
inline void logStreamEnd(const char *name, const grpc::Status &status) {
  if (status.ok()) {
    log::warn("Remote {} stream ended; reconnecting.", name);
  } else {
    log::warn("Unable to read remote {}: {}", name, status.error_message());
  }
}

/// An `on_end` for a stream many servers do not have: says once that the server
/// has none, instead of every retry, and logs other ends as logStreamEnd does.
class OptionalStreamEnd {
public:
  /// `unavailable_message` is what a server without the sensor answers;
  /// `absence` is the warning to log then.
  OptionalStreamEnd(std::string unavailable_message, std::string absence)
      : unavailable_message_(std::move(unavailable_message)),
        absence_(std::move(absence)) {}

  /// The stream delivers: a later absence is news again.
  void delivered() noexcept { reported_ = false; }

  void operator()(const char *name, const grpc::Status &status) {
    // "UNAVAILABLE" alone also means an unreachable server, so the message
    // decides. An older server does not have the service at all.
    const bool absent =
        status.error_code() == grpc::StatusCode::UNIMPLEMENTED ||
        status.error_message() == unavailable_message_;
    if (!absent) {
      logStreamEnd(name, status);
    } else if (!reported_) {
      log::warn("{} (still asking once a second).", absence_);
      reported_ = true;
    }
  }

private:
  std::string unavailable_message_;
  std::string absence_;
  bool reported_ = false;
};

/// Opens a stream, forwards every message to `on_msg`, and reopens the stream
/// after a delay when it ends. `active` always points at the live context (or
/// is null), under `m`, so stop() can cancel a blocked Read(). Stream closure
/// is treated as temporary so a running consumer survives a server restart or
/// a finite playback reaching its end. `on_end(name, status)` reports each
/// closure.
template <class Msg, class Open, class OnConnect, class OnMsg,
          class OnEnd = decltype(&logStreamEnd)>
void readLoop(std::stop_token st, std::mutex &m, grpc::ClientContext *&active,
              const char *name, Open open, OnConnect on_connect, OnMsg on_msg,
              OnEnd on_end = &logStreamEnd) {
  while (!st.stop_requested()) {
    grpc::ClientContext context;
    {
      std::lock_guard lock(m);
      if (st.stop_requested()) {
        return;
      }
      active = &context;
    }

    grpc::Status status;
    on_connect();
    {
      auto reader = open(&context);
      Msg msg;
      while (reader->Read(&msg)) {
        on_msg(msg);
      }
      status = reader->Finish();
    }

    {
      std::lock_guard lock(m);
      active = nullptr;
    }

    if (st.stop_requested()) {
      return;
    }
    on_end(name, status);
    interruptibleSleep(st, kReconnectDelay);
  }
}

} // namespace msensor::detail
