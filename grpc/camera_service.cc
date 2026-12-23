#include "camera_service.hh"
#include "msensor/conversions/camera_conversions.hh"
#include "sensor_stream.hh"
#include <utility>

namespace msensor {

namespace {
Sensors onlySensor(std::shared_ptr<ICamera> sensor) {
  Sensors sensors;
  sensors.camera = std::move(sensor);
  return sensors;
}
} // namespace

CameraServiceImpl::CameraServiceImpl(std::shared_ptr<msensor::ICamera> camera)
    : CameraServiceImpl(
          std::make_shared<SensorBus>(onlySensor(std::move(camera))),
          kDefaultMaxClientsPerStream) {}

CameraServiceImpl::CameraServiceImpl(std::shared_ptr<SensorBus> bus,
                                     size_t max_clients)
    : bus_(bus ? std::move(bus) : std::make_shared<SensorBus>(Sensors{})),
      limit_(max_clients) {}

grpc::ServerWriteReactor<sensors::CameraStreamReply> *
CameraServiceImpl::getCameraFrame(grpc::CallbackServerContext * /*context*/,
                                  const sensors::CameraStreamRequest *request) {
  return msensor::makeStreamReactor<msensor::CameraFrame,
                                    sensors::CameraStreamReply>(
      bus_->camera(), limit_, "Camera not available",
      [](const msensor::CameraFrame &frame, sensors::CameraStreamReply &out) {
        toProtobuf(frame, out);
      },
      "camera", request->max_queued_samples(), msensor::kCameraQueueLimits);
}

} // namespace msensor
