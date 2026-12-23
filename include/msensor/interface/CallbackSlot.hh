#pragma once

#include <functional>
#include <mutex>
#include <utility>

namespace msensor {

/**
 * @brief Thread-safe holder for the single consumer callback of a sensor.
 *
 * A driver has at most one consumer (its bus topic, which fans samples out to
 * any number of subscribers), so no queue is needed here: emit() invokes the
 * registered callback directly on the producer's thread.
 *
 * emit() runs the callback while holding the lock, so setCallback() returning
 * guarantees that no invocation of the previous callback is running or will
 * start, and its owner may be destroyed.
 */
template <class T> class CallbackSlot {
public:
  using Callback = std::function<void(T)>;

  /// Install the consumer. Passing an empty callback clears it.
  void setCallback(Callback callback) {
    std::lock_guard lock(mutex_);
    callback_ = std::move(callback);
  }

  /// Deliver a sample to the consumer, if one is registered.
  void emit(T sample) {
    std::lock_guard lock(mutex_);
    if (callback_) {
      callback_(std::move(sample));
    }
  }

  bool hasCallback() const {
    std::lock_guard lock(mutex_);
    return static_cast<bool>(callback_);
  }

private:
  mutable std::mutex mutex_;
  Callback callback_;
};

} // namespace msensor
