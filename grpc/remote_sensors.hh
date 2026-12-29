#pragma once

#include <grpcpp/client_context.h>
#include <grpcpp/support/sync_stream.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <utility>

#include "camera.pb.h"
#include "imu.pb.h"
#include "lidar.pb.h"
#include "msensor/interface/ICamera.hh"
#include "msensor/interface/IImu.hh"
#include "msensor/interface/ILidar.hh"
#include "remote_stream.hh"
#include "server_connection.hh"

namespace msensor {

/**
 * @brief A sensor of a remote server: a driver whose samples arrive on a gRPC
 * stream, read by a thread of its own.
 *
 * This is all that is the same for every sensor. A concrete one, like those
 * below, passes its RPC and its conversion to the constructor and implements
 * the callback setter of its interface with setCallback().
 *
 * A sensor the server does not have is logged once and asked for again every
 * second, like a server that cannot be reached.
 *
 * Start and stop it from one thread.
 *
 * @tparam Interface the driver interface, e.g. ILidar
 * @tparam Sample    what the callback gets; it has a `header`
 * @tparam Message   what the RPC streams
 */
template <class Interface, class Sample, class Message>
class RemoteSensor : public Interface {
public:
  /// Opens the stream, whether or not there is a callback, and keeps it open
  /// across restarts of the server. No-op if already started.
  void startSampling() override { stream_.start(); }
  /// Closes the stream. Waits for a running callback, so do not call it from
  /// one.
  void stopSampling() override { stream_.stop(); }

  /// Samples missing from the stream so far, counted from gaps in
  /// `header.sequence_number` (a jump back is a restart, not a loss; a
  /// reconnect starts a new stream). Thread-safe; monotonic.
  uint64_t lost() const noexcept { return stream_.lost(); }

  /// Time since the last sample arrived, or nullopt when none has arrived yet.
  /// Not reset by a reconnect. Thread-safe.
  std::optional<std::chrono::milliseconds> lastSampleAge() const noexcept {
    return stream_.lastSampleAge();
  }

protected:
  /// @param name       the sensor's name in the log; a literal, not copied
  /// @param queue_size samples the server may hold for us (the request's
  ///                   `max_queued_samples`); 0 selects the server's default
  /// @param rpc        e.g. `&sensors::LidarService::Stub::getLidarScan`
  /// @param convert    makes a sample of a message
  template <class Stub, class Request>
  RemoteSensor(const char *name, const ServerConnection &server,
               uint32_t queue_size,
               std::unique_ptr<grpc::ClientReader<Message>> (Stub::*rpc)(
                   grpc::ClientContext *, const Request &),
               Sample (*convert)(const Message &))
      : stream_(
            name,
            [stub = std::make_shared<Stub>(server.channel()), rpc,
             queue_size](grpc::ClientContext *context) {
              Request request;
              request.set_max_queued_samples(queue_size);
              return ((*stub).*rpc)(context, request);
            },
            convert) {}

  void setCallback(typename CallbackSlot<Sample>::Callback callback) {
    stream_.setCallback(std::move(callback));
  }

  bool started() const noexcept { return stream_.started(); }

private:
  detail::RemoteStream<Sample, Message> stream_;
};

class RemoteLidar : public RemoteSensor<ILidar, Scan3DI, sensors::PointCloud3> {
public:
  explicit RemoteLidar(const ServerConnection &server, uint32_t queue_size = 0);

  void init() override {}
  void setScanCallback(ScanCallback callback) override {
    setCallback(std::move(callback));
  }
};

class RemoteImu : public RemoteSensor<IImu, IMUData, sensors::IMUData> {
public:
  explicit RemoteImu(const ServerConnection &server, uint32_t queue_size = 0);

  void setImuCallback(ImuCallback callback) override {
    setCallback(std::move(callback));
  }
};

/// While it is started the server's camera runs, and its frames need far more
/// bandwidth than scans and IMU samples.
class RemoteCamera
    : public RemoteSensor<ICamera, CameraFrame, sensors::CameraStreamReply> {
public:
  explicit RemoteCamera(const ServerConnection &server,
                        uint32_t queue_size = 0);

  void setFrameCallback(FrameCallback callback) override {
    setCallback(std::move(callback));
  }
  /// True while started, whatever the state of the server.
  bool isOpened() const override { return started(); }
  void release() override { stopSampling(); }
};

} // namespace msensor
