#pragma once

#include <cstddef>
#include <memory>

#include "msensor/bus/sensor_bus.hh"
#include "sensor_stream.hh"
#include "wheel_odometry.grpc.pb.h"

namespace msensor {

/**
 * @brief Implements the wheel odometry gRPC service.
 *
 * Any number of clients up to `max_clients` may stream at once; one more is
 * rejected with RESOURCE_EXHAUSTED. Each is a subscriber of the sensor's bus
 * topic. Samples are pushed by the driver's callback, so the
 * service holds no thread waiting for data.
 */
class WheelOdometryServiceImpl
    : public sensors::WheelOdometryService::CallbackService {
public:
  /// Serves the wheel odometry topic of a shared bus to at most `max_clients`
  /// clients at once.
  WheelOdometryServiceImpl(std::shared_ptr<SensorBus> bus, size_t max_clients);

  grpc::ServerWriteReactor<sensors::WheelOdometry> *
  getWheelOdometry(grpc::CallbackServerContext *context,
                   const sensors::WheelOdometryStreamRequest *request) override;

private:
  std::shared_ptr<SensorBus> bus_;
  ClientLimit limit_;
};

} // namespace msensor
