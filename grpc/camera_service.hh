#pragma once

#include <cstddef>
#include <memory>

#include "camera.grpc.pb.h"
#include "msensor/bus/sensor_bus.hh"
#include "msensor/interface/ICamera.hh"
#include "sensor_stream.hh"

namespace msensor {

/**
 * @brief Implements the Camera gRPC service.
 *
 * Any number of clients up to `max_clients` may stream at once; one more is
 * rejected with RESOURCE_EXHAUSTED. Each is a subscriber of the camera's bus
 * topic. Frames are pushed by the camera's callback, so the
 * service holds no thread waiting for data.
 */
class CameraServiceImpl : public sensors::CameraService::CallbackService {
public:
  explicit CameraServiceImpl(std::shared_ptr<msensor::ICamera> camera);

  /// Serves the camera topic of a shared bus to at most `max_clients` clients
  /// at once.
  CameraServiceImpl(std::shared_ptr<SensorBus> bus, size_t max_clients);

  grpc::ServerWriteReactor<sensors::CameraStreamReply> *
  getCameraFrame(grpc::CallbackServerContext *context,
                 const sensors::CameraStreamRequest *request) override;

private:
  std::shared_ptr<SensorBus> bus_;
  ClientLimit limit_;
};

} // namespace msensor
