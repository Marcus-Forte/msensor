#include "sensors_remote_client.hh"

#include <grpcpp/grpcpp.h>

#include <memory>
#include <utility>

#include "camera.grpc.pb.h"
#include "imu.grpc.pb.h"
#include "lidar.grpc.pb.h"
#include "msensor/conversions/camera_conversions.hh"
#include "msensor/conversions/lidar_imu_conversions.hh"
#include "msensor/log/log.hh"

namespace msensor {

namespace {

// Large, high-quality JPEG frames exceed gRPC's 4 MiB default.
constexpr int kMaxMessageBytes = 64 * 1024 * 1024;

std::shared_ptr<grpc::Channel> makeChannel(const std::string &address) {
  grpc::ChannelArguments arguments;
  arguments.SetMaxReceiveMessageSize(kMaxMessageBytes);
  // Without this, gRPC lets all clients of one server share a connection.
  arguments.SetInt(GRPC_ARG_USE_LOCAL_SUBCHANNEL_POOL, 1);
  return grpc::CreateCustomChannel(address, grpc::InsecureChannelCredentials(),
                                   arguments);
}

/// The RemoteStream::Open of an RPC, asking the server to queue `queue_size`
/// samples for us.
template <class Service, class Request, class Message>
auto opener(const std::shared_ptr<grpc::Channel> &channel, uint32_t queue_size,
            std::unique_ptr<grpc::ClientReader<Message>> (Service::Stub::*rpc)(
                grpc::ClientContext *, const Request &)) {
  Request request;
  request.set_max_queued_samples(queue_size);
  return [stub = std::shared_ptr(Service::NewStub(channel)), rpc,
          request](grpc::ClientContext *context) {
    return ((*stub).*rpc)(context, request);
  };
}

} // namespace

SensorsRemoteClient::SensorsRemoteClient(const std::string &remote_ip,
                                         RemoteClientOptions options)
    : remote_ip_(remote_ip), options_(options),
      channel_(makeChannel(remote_ip)),
      lidar_("lidar",
             opener<sensors::LidarService>(
                 channel_, options.scan_queue_size,
                 &sensors::LidarService::Stub::getLidarScan),
             fromProtobuf),
      imu_("imu",
           opener<sensors::ImuService>(channel_, options.imu_queue_size,
                                       &sensors::ImuService::Stub::getImuData),
           fromProtobuf),
      camera_("camera",
              opener<sensors::CameraService>(
                  channel_, options.frame_queue_size,
                  &sensors::CameraService::Stub::getCameraFrame),
              fromProtobuf) {}

SensorsRemoteClient::~SensorsRemoteClient() { stop(); }

void SensorsRemoteClient::start() {
  if (options_.lidar) {
    lidar_.start();
  }
  if (options_.imu) {
    imu_.start();
  }
  if (options_.camera) {
    camera_.start();
  }
}

void SensorsRemoteClient::stop() {
  lidar_.stop();
  imu_.stop();
  camera_.stop();
}

void SensorsRemoteClient::setScanCallback(ScanCallback callback) {
  lidar_.setCallback(std::move(callback));
}

void SensorsRemoteClient::setImuCallback(ImuCallback callback) {
  imu_.setCallback(std::move(callback));
}

void SensorsRemoteClient::setFrameCallback(FrameCallback callback) {
  if (callback && !options_.camera) {
    log::warn("The client of {} does not stream the camera "
              "(RemoteClientOptions::camera): its frame callback is never "
              "called.",
              remote_ip_);
  }
  camera_.setCallback(std::move(callback));
}

bool SensorsRemoteClient::linkUp() const {
  // try_to_connect = false: only observe; the reader threads drive connecting.
  return channel_->GetState(false) == GRPC_CHANNEL_READY;
}

} // namespace msensor
