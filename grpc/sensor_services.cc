#include "sensor_services.hh"

#include "msensor/conversions/camera_conversions.hh"
#include "msensor/conversions/lidar_imu_conversions.hh"

namespace msensor {

// The topics share the ownership of their bus, so a stream keeps it alive.

LidarServiceImpl::LidarServiceImpl(const std::shared_ptr<SensorBus> &bus,
                                   size_t max_clients)
    : stream_("Lidar", {bus, bus ? bus->lidar() : nullptr}, toProtobuf,
              kLidarQueueLimits, max_clients) {}

grpc::ServerWriteReactor<sensors::PointCloud3> *
LidarServiceImpl::getLidarScan(grpc::CallbackServerContext * /*context*/,
                               const sensors::LidarStreamRequest *request) {
  return stream_.open(request->max_queued_samples());
}

ImuServiceImpl::ImuServiceImpl(const std::shared_ptr<SensorBus> &bus,
                               size_t max_clients)
    : stream_("IMU", {bus, bus ? bus->imu() : nullptr}, toProtobuf,
              kImuQueueLimits, max_clients) {}

grpc::ServerWriteReactor<sensors::IMUData> *
ImuServiceImpl::getImuData(grpc::CallbackServerContext * /*context*/,
                           const sensors::ImuStreamRequest *request) {
  return stream_.open(request->max_queued_samples());
}

CameraServiceImpl::CameraServiceImpl(const std::shared_ptr<SensorBus> &bus,
                                     size_t max_clients)
    : stream_("Camera", {bus, bus ? bus->camera() : nullptr}, toProtobuf,
              kCameraQueueLimits, max_clients) {}

grpc::ServerWriteReactor<sensors::CameraStreamReply> *
CameraServiceImpl::getCameraFrame(grpc::CallbackServerContext * /*context*/,
                                  const sensors::CameraStreamRequest *request) {
  return stream_.open(request->max_queued_samples());
}

} // namespace msensor
