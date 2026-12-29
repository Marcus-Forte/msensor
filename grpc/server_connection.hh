#pragma once

#include <grpcpp/channel.h>

#include <memory>
#include <string>

namespace msensor {

/**
 * @brief A connection to a sensor server, for the remote sensors made with it.
 *
 * Copies share the connection, and so do the sensors. Another ServerConnection
 * to the same address is another connection, for a sensor that is to be kept
 * apart from the others.
 *
 * It connects when its first sensor starts, and reconnects by itself.
 */
class ServerConnection {
public:
  explicit ServerConnection(const std::string &address);

  /// Address of the sensor server.
  const std::string &address() const noexcept { return address_; }

  /// True while the server is connected (gRPC's READY). It is false before a
  /// sensor is started, while the server is unreachable and during the retries
  /// in between. It says nothing about samples: a connected server that sends
  /// nothing (a paused playback) is still up. Thread-safe.
  bool linkUp() const;

  /// The channel, for the stub of a service.
  const std::shared_ptr<grpc::Channel> &channel() const noexcept {
    return channel_;
  }

private:
  std::string address_;
  std::shared_ptr<grpc::Channel> channel_;
};

} // namespace msensor
