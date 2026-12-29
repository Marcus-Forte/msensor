#pragma once

#include <cstddef>
#include <memory>

#include "camera.grpc.pb.h"
#include "imu.grpc.pb.h"
#include "lidar.grpc.pb.h"
#include "msensor/bus/sensor_bus.hh"
#include "sensor_stream.hh"

namespace msensor {

// The gRPC services of a sensor bus. The generated service classes force one
// class and one override per sensor; everything else is in SensorStream.
//
// Each service streams its topic of the bus to at most `max_clients` clients at
// once and keeps the bus alive. A null bus is treated as an empty one. Samples
// are pushed by the driver's callback, so a service holds no thread waiting for
// data.

class LidarServiceImpl : public sensors::LidarService::CallbackService {
public:
  LidarServiceImpl(const std::shared_ptr<SensorBus> &bus, size_t max_clients);

  grpc::ServerWriteReactor<sensors::PointCloud3> *
  getLidarScan(grpc::CallbackServerContext *context,
               const sensors::LidarStreamRequest *request) override;

private:
  SensorStream<Scan3DI, sensors::PointCloud3> stream_;
};

class ImuServiceImpl : public sensors::ImuService::CallbackService {
public:
  ImuServiceImpl(const std::shared_ptr<SensorBus> &bus, size_t max_clients);

  grpc::ServerWriteReactor<sensors::IMUData> *
  getImuData(grpc::CallbackServerContext *context,
             const sensors::ImuStreamRequest *request) override;

private:
  SensorStream<IMUData, sensors::IMUData> stream_;
};

class CameraServiceImpl : public sensors::CameraService::CallbackService {
public:
  CameraServiceImpl(const std::shared_ptr<SensorBus> &bus, size_t max_clients);

  grpc::ServerWriteReactor<sensors::CameraStreamReply> *
  getCameraFrame(grpc::CallbackServerContext *context,
                 const sensors::CameraStreamRequest *request) override;

private:
  SensorStream<CameraFrame, sensors::CameraStreamReply> stream_;
};

} // namespace msensor
