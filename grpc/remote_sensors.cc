#include "remote_sensors.hh"

#include "camera.grpc.pb.h"
#include "imu.grpc.pb.h"
#include "lidar.grpc.pb.h"
#include "msensor/conversions/camera_conversions.hh"
#include "msensor/conversions/lidar_imu_conversions.hh"

namespace msensor {

RemoteLidar::RemoteLidar(const ServerConnection &server, uint32_t queue_size)
    : RemoteSensor("lidar", server, queue_size,
                   &sensors::LidarService::Stub::getLidarScan, fromProtobuf) {}

RemoteImu::RemoteImu(const ServerConnection &server, uint32_t queue_size)
    : RemoteSensor("imu", server, queue_size,
                   &sensors::ImuService::Stub::getImuData, fromProtobuf) {}

RemoteCamera::RemoteCamera(const ServerConnection &server, uint32_t queue_size)
    : RemoteSensor("camera", server, queue_size,
                   &sensors::CameraService::Stub::getCameraFrame,
                   fromProtobuf) {}

} // namespace msensor
