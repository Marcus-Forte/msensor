#include "server_connection.hh"

#include <grpcpp/grpcpp.h>

namespace msensor {

namespace {

// Large, high-quality JPEG frames exceed gRPC's 4 MiB default.
constexpr int kMaxMessageBytes = 64 * 1024 * 1024;

std::shared_ptr<grpc::Channel> makeChannel(const std::string &address) {
  grpc::ChannelArguments arguments;
  arguments.SetMaxReceiveMessageSize(kMaxMessageBytes);
  // Without this, gRPC gives all channels to one server the same connection.
  arguments.SetInt(GRPC_ARG_USE_LOCAL_SUBCHANNEL_POOL, 1);
  return grpc::CreateCustomChannel(address, grpc::InsecureChannelCredentials(),
                                   arguments);
}

} // namespace

ServerConnection::ServerConnection(const std::string &address)
    : address_(address), channel_(makeChannel(address)) {}

bool ServerConnection::linkUp() const {
  // try_to_connect = false: only observe; the sensors drive connecting.
  return channel_->GetState(false) == GRPC_CHANNEL_READY;
}

} // namespace msensor
