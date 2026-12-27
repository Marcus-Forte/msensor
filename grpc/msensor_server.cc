#include <chrono>
#include <grpcpp/security/server_credentials.h>
#include <grpcpp/server_builder.h>
#include <stdexcept>
#include <utility>

#include "msensor/log/log.hh"
#include "msensor_server.hh"

namespace msensor {

SensorsServer::SensorsServer(Sensors sensors, ServerOptions options)
    : SensorsServer(std::move(options),
                    std::make_shared<SensorBus>(std::move(sensors))) {}

SensorsServer::SensorsServer(ServerOptions options,
                             std::shared_ptr<SensorBus> bus)
    : bus_(bus ? std::move(bus) : std::make_shared<SensorBus>(Sensors{})),
      lidar_service_(bus_, options.max_clients_per_stream),
      imu_service_(bus_, options.max_clients_per_stream),
      camera_service_(bus_, options.max_clients_per_stream),
      wheel_odometry_service_(bus_, options.max_clients_per_stream),
      listen_address_(std::move(options.listen_address)) {}

void SensorsServer::start() {

  grpc::ServerBuilder builder;
  builder.AddListeningPort(listen_address_,
                           ::grpc::InsecureServerCredentials());
  builder.RegisterService(&lidar_service_);
  builder.RegisterService(&imu_service_);
  builder.RegisterService(&camera_service_);
  builder.RegisterService(&wheel_odometry_service_);

  server_ = builder.BuildAndStart();
  if (!server_) {
    throw std::runtime_error("Unable to start gRPC server on " +
                             listen_address_);
  }
  log::info("Listening on {}...", listen_address_);
}

void SensorsServer::wait() {
  if (server_) {
    server_->Wait();
  }
}

void SensorsServer::stop() {
  if (server_) {
    // Give in-flight streams a moment to finish so a client sees a clean
    // end-of-stream instead of a dropped connection.
    server_->Shutdown(std::chrono::system_clock::now() +
                      std::chrono::seconds(1));
  }
}

} // namespace msensor
