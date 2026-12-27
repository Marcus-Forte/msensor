import lidar_pb2 as _lidar_pb2
import imu_pb2 as _imu_pb2
import camera_pb2 as _camera_pb2
import wheel_odometry_pb2 as _wheel_odometry_pb2
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from collections.abc import Mapping as _Mapping
from typing import ClassVar as _ClassVar, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class RecordingEntry(_message.Message):
    __slots__ = ("scan", "imu", "camera", "wheel_odometry")
    SCAN_FIELD_NUMBER: _ClassVar[int]
    IMU_FIELD_NUMBER: _ClassVar[int]
    CAMERA_FIELD_NUMBER: _ClassVar[int]
    WHEEL_ODOMETRY_FIELD_NUMBER: _ClassVar[int]
    scan: _lidar_pb2.PointCloud3
    imu: _imu_pb2.IMUData
    camera: _camera_pb2.CameraStreamReply
    wheel_odometry: _wheel_odometry_pb2.WheelOdometry
    def __init__(self, scan: _Optional[_Union[_lidar_pb2.PointCloud3, _Mapping]] = ..., imu: _Optional[_Union[_imu_pb2.IMUData, _Mapping]] = ..., camera: _Optional[_Union[_camera_pb2.CameraStreamReply, _Mapping]] = ..., wheel_odometry: _Optional[_Union[_wheel_odometry_pb2.WheelOdometry, _Mapping]] = ...) -> None: ...
