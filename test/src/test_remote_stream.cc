// Unit tests of RemoteStream with scripted connections instead of a server, so
// that its reader thread runs under ThreadSanitizer too.

#include "msensor/interface/Header.hh"
#include "remote_stream.hh"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <thread>
#include <utility>
#include <vector>

using namespace std::chrono_literals;

namespace {

struct Sample {
  msensor::Header header;
};

struct Message {
  uint32_t sequence_number = 0;
};

Sample convert(const Message &message) {
  return {{0, message.sequence_number}};
}

using Stream = msensor::detail::RemoteStream<Sample, Message>;

/// A connection that delivers what `next` returns, and ends when that is
/// nothing.
class ScriptedReader : public grpc::ClientReaderInterface<Message> {
public:
  using Next = std::function<std::optional<uint32_t>()>;
  explicit ScriptedReader(Next next) : next_(std::move(next)) {}

  bool Read(Message *message) override {
    const auto number = next_();
    message->sequence_number = number.value_or(0);
    return number.has_value();
  }
  bool NextMessageSize(uint32_t * /*size*/) override { return false; }
  void WaitForInitialMetadata() override {}
  grpc::Status Finish() override { return grpc::Status::OK; }

private:
  Next next_;
};

/// A connection that delivers the given numbers.
std::unique_ptr<ScriptedReader> connection(std::vector<uint32_t> numbers) {
  return std::make_unique<ScriptedReader>(
      [numbers = std::move(numbers),
       i = size_t{0}]() mutable -> std::optional<uint32_t> {
        return i < numbers.size() ? std::optional(numbers[i++]) : std::nullopt;
      });
}

bool eventually(const std::function<bool()> &condition) {
  const auto deadline = std::chrono::steady_clock::now() + 10s;
  while (!condition()) {
    if (std::chrono::steady_clock::now() > deadline) {
      return false;
    }
    std::this_thread::sleep_for(1ms);
  }
  return true;
}

} // namespace

TEST(RemoteStream, ReopensAnEndedStreamAndCountsOnlyTheGapsWithinOne) {
  const std::vector<std::vector<uint32_t>> connections{{10, 11, 13}, {20, 21}};
  // Both only used on the reader thread, which should stay the same one.
  size_t opened = 0;
  std::set<std::thread::id> readers;
  Stream stream(
      "test",
      [&](grpc::ClientContext *) {
        readers.insert(std::this_thread::get_id());
        return connection(opened < connections.size()
                              ? connections[opened++]
                              : std::vector<uint32_t>{});
      },
      convert);
  std::mutex m;
  std::vector<uint32_t> received;
  stream.setCallback([&](const Sample &sample) {
    std::lock_guard lock(m);
    received.push_back(sample.header.sequence_number);
  });
  EXPECT_FALSE(stream.lastSampleAge().has_value());

  const auto receives = [&](size_t count) {
    return eventually([&] {
      std::lock_guard lock(m);
      return received.size() >= count;
    });
  };
  stream.start();
  EXPECT_TRUE(receives(1));
  stream.start(); // no-op
  EXPECT_TRUE(receives(5));

  // The stream now waits to connect again; stop() does not sit that out.
  const auto begin = std::chrono::steady_clock::now();
  stream.stop();
  EXPECT_LT(std::chrono::steady_clock::now() - begin,
            msensor::detail::kReconnectDelay / 2);
  EXPECT_EQ(readers.size(), 1U);
  EXPECT_EQ(received, (std::vector<uint32_t>{10, 11, 13, 20, 21}));
  EXPECT_EQ(stream.lost(), 1U);
  EXPECT_TRUE(stream.lastSampleAge().has_value());
}

TEST(RemoteStream, ConsumerAndCountersMayBeUsedWhileItRuns) {
  std::atomic<bool> ended{false};
  Stream stream(
      "test",
      [&](grpc::ClientContext *) {
        // Every second number is missing.
        return std::make_unique<ScriptedReader>(
            [&ended, number = 0U]() mutable -> std::optional<uint32_t> {
              std::this_thread::sleep_for(10us);
              return ended ? std::nullopt : std::optional(number += 2);
            });
      },
      convert);
  stream.start();

  uint64_t lost = 0;
  for (int i = 0; i < 50; ++i) {
    std::atomic<int> received{0};
    stream.setCallback([&received](const Sample &) { ++received; });
    EXPECT_TRUE(eventually([&] { return received > 0; }));
    EXPECT_GE(stream.lost(), lost);
    lost = stream.lost();
    EXPECT_LT(stream.lastSampleAge().value_or(1h), 10s);
    stream.setCallback({}); // from here on, `received` may go
  }
  EXPECT_GT(lost, 0U);

  ended = true;
  stream.stop();
}
