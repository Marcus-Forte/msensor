import header_pb2 as _header_pb2
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from collections.abc import Mapping as _Mapping
from typing import ClassVar as _ClassVar, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class WheelOdometry(_message.Message):
    __slots__ = ("header", "x", "y", "yaw", "vx", "vy", "yaw_rate")
    HEADER_FIELD_NUMBER: _ClassVar[int]
    X_FIELD_NUMBER: _ClassVar[int]
    Y_FIELD_NUMBER: _ClassVar[int]
    YAW_FIELD_NUMBER: _ClassVar[int]
    VX_FIELD_NUMBER: _ClassVar[int]
    VY_FIELD_NUMBER: _ClassVar[int]
    YAW_RATE_FIELD_NUMBER: _ClassVar[int]
    header: _header_pb2.Header
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    yaw_rate: float
    def __init__(self, header: _Optional[_Union[_header_pb2.Header, _Mapping]] = ..., x: _Optional[float] = ..., y: _Optional[float] = ..., yaw: _Optional[float] = ..., vx: _Optional[float] = ..., vy: _Optional[float] = ..., yaw_rate: _Optional[float] = ...) -> None: ...

class WheelOdometryStreamRequest(_message.Message):
    __slots__ = ("max_queued_samples",)
    MAX_QUEUED_SAMPLES_FIELD_NUMBER: _ClassVar[int]
    max_queued_samples: int
    def __init__(self, max_queued_samples: _Optional[int] = ...) -> None: ...
