#include "wheel_odometry_service.hh"
#include "msensor/conversions/wheel_odometry_conversions.hh"
#include "sensor_stream.hh"
#include <utility>

namespace msensor {

WheelOdometryServiceImpl::WheelOdometryServiceImpl(
    std::shared_ptr<SensorBus> bus, size_t max_clients)
    : bus_(bus ? std::move(bus) : std::make_shared<SensorBus>(Sensors{})),
      limit_(max_clients) {}

grpc::ServerWriteReactor<sensors::WheelOdometry> *
WheelOdometryServiceImpl::getWheelOdometry(
    grpc::CallbackServerContext * /*context*/,
    const sensors::WheelOdometryStreamRequest *request) {
  return msensor::makeStreamReactor<msensor::WheelOdometry,
                                    sensors::WheelOdometry>(
      bus_->wheel_odometry(), limit_, "Wheel odometry not available",
      [](const msensor::WheelOdometry &sample, sensors::WheelOdometry &out) {
        toProtobuf(sample, out);
      },
      "Wheel odometry", request->max_queued_samples(),
      msensor::kWheelOdometryQueueLimits);
}

} // namespace msensor
