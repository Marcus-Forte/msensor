#pragma once

#include <grpcpp/grpcpp.h>
#include <grpcpp/server_builder.h>

#include <cstddef>
#include <memory>
#include <string>

#include "camera_service.hh"
#include "imu_service.hh"
#include "lidar_service.hh"
#include "msensor/bus/sensor_bus.hh"
#include "msensor/interface/Sensors.hh"
#include "wheel_odometry_service.hh"

namespace msensor {

struct ServerOptions {
  std::string listen_address = "0.0.0.0:50051";
  /// Clients each streaming RPC (LiDAR, IMU, camera, wheel odometry) serves
  /// at once; one more gets RESOURCE_EXHAUSTED.
  size_t max_clients_per_stream = 8;
};

/**
 * @brief This class manages the gRPC server and provides methods to publish
 * data.
 *
 */
class SensorsServer {
public:
  /// Builds a private bus over `sensors`.
  explicit SensorsServer(Sensors sensors, ServerOptions options = {});

  /// Serves the topics of a bus that other consumers may share.
  /// The server keeps it alive. Options first, so a call such as
  /// `SensorsServer({}, {.listen_address = ...})` stays unambiguous. A null
  /// bus is treated as an empty one.
  SensorsServer(ServerOptions options, std::shared_ptr<SensorBus> bus);

  /// Build the server and start listening. Throws std::runtime_error if the
  /// server cannot be started (e.g. the address cannot be bound).
  void start();
  /// Block the calling thread until the server is shut down by stop().
  void wait();
  /// Shut down, giving in-flight streams up to one second to finish.
  void stop();

private:
  std::shared_ptr<SensorBus> bus_; // before the services that use it
  LidarServiceImpl lidar_service_;
  ImuServiceImpl imu_service_;
  CameraServiceImpl camera_service_;
  WheelOdometryServiceImpl wheel_odometry_service_;
  std::string listen_address_;
  std::unique_ptr<grpc::Server> server_;
};

} // namespace msensor
