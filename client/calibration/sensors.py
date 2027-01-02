"""The camera and the LiDAR of a running msensor server, with their last seconds kept."""

import logging
import threading
import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass

import grpc
import numpy as np

from connection import MONITOR_CHANNEL_OPTIONS
from proto_gen import camera_pb2, camera_pb2_grpc, lidar_pb2, lidar_pb2_grpc

logger = logging.getLogger(__name__)

_KEPT_S = 15.0
_SILENT_S = 2.0  # without a sample a sensor counts as gone
_RETRY_S = 1.0
_CHANNEL_OPTIONS = (*MONITOR_CHANNEL_OPTIONS, ("grpc.max_receive_message_length", 32 * 1024 * 1024))


@dataclass(frozen=True)
class Frame:
    position: int
    """Its place among the samples of both sensors: what came in later has a larger one."""
    stamp_ns: int
    jpeg: bytes


@dataclass(frozen=True)
class Scan:
    position: int
    points: np.ndarray  # N x 3, m, without those the LiDAR got no return for


def points_of(scans: list[Scan]) -> np.ndarray:
    return np.concatenate([scan.points for scan in scans]) if scans else np.empty((0, 3), np.float32)


class SensorFeed:
    """Streams from the server until close(), and connects again whenever a stream ends."""

    def __init__(self, address: str):
        self.address = address
        self._changed = threading.Condition()  # guards all below
        self._position = 0  # of the last sample, of either sensor: only the order in which they came in counts
        self._frames: deque[tuple[float, Frame]] = deque()
        self._scans: deque[tuple[float, Scan]] = deque()
        self._problems = {"camera": "", "LiDAR": ""}
        self._calls: dict[str, grpc.Call] = {}
        self._closed = False

        self._channel = grpc.insecure_channel(address, options=_CHANNEL_OPTIONS)
        camera = camera_pb2_grpc.CameraServiceStub(self._channel)
        lidar = lidar_pb2_grpc.LidarServiceStub(self._channel)
        # The server drops samples while this program is behind: a few in its queue bridge a hiccup of the network.
        frames = camera_pb2.CameraStreamRequest(max_queued_samples=5)
        scans = lidar_pb2.LidarStreamRequest(max_queued_samples=20)
        self._threads = [
            threading.Thread(target=self._stream, args=arguments, daemon=True)
            for arguments in (
                ("camera", lambda: camera.getCameraFrame(frames), self._add_frame),
                ("LiDAR", lambda: lidar.getLidarScan(scans), self._add_scan),
            )
        ]
        for thread in self._threads:
            thread.start()

    def close(self) -> None:
        with self._changed:
            self._closed = True
            calls = list(self._calls.values())
            self._changed.notify_all()
        for call in calls:
            call.cancel()
        self._channel.close()
        for thread in self._threads:
            thread.join(timeout=5)

    @property
    def closed(self) -> bool:
        return self._closed

    def next_frame(self, after: int, timeout: float) -> Frame | None:
        """The newest frame, once there is one that came in after the position `after`."""

        def is_there() -> bool:
            return self._closed or bool(self._frames) and self._frames[-1][1].position > after

        with self._changed:
            self._changed.wait_for(is_there, timeout)
            if self._closed or not is_there():
                return None
            return self._frames[-1][1]

    def cut(self, first_position: int, last_position: int) -> tuple[list[Frame], list[Scan]]:
        """What came in from one position to another. Call it soon: only the last seconds are kept."""
        with self._changed:
            frames = [frame for _, frame in self._frames if first_position <= frame.position <= last_position]
            scans = [scan for _, scan in self._scans if first_position <= scan.position <= last_position]
        return frames, scans

    def last_scans(self, count: int) -> list[Scan]:
        with self._changed:
            return [scan for _, scan in list(self._scans)[-count:]]

    @property
    def problem(self) -> str:
        """What is wrong with the sensors, for the user; empty if both send."""
        now = time.monotonic()
        with self._changed:
            for name, samples in (("camera", self._frames), ("LiDAR", self._scans)):
                if not samples or now - samples[-1][0] > _SILENT_S:
                    return self._problems[name] or f"No data from the {name} yet"
        return ""

    def _stream(self, name: str, open_stream: Callable[[], grpc.Call], add: Callable) -> None:
        while True:
            try:
                with self._changed:
                    if self._closed:
                        return
                    call = self._calls[name] = open_stream()
                for message in call:
                    add(message)
                problem = f"The server ended the stream of the {name}"
            except (grpc.RpcError, ValueError) as error:  # ValueError: the channel was closed meanwhile
                problem = self._describe(name, error)
            with self._changed:
                self._problems[name] = problem
                if self._changed.wait_for(lambda: self._closed, _RETRY_S):
                    return
            logger.info("%s", problem)

    def _describe(self, name: str, error: Exception) -> str:
        details = error.details() if isinstance(error, grpc.RpcError) else str(error)
        # The server's own text for a sensor it does not have, see grpc/stream_status.hh.
        if details in ("Camera not available", "Lidar not available"):
            return f"The server {self.address} has no {name}"
        if isinstance(error, grpc.RpcError) and error.code() is grpc.StatusCode.UNAVAILABLE:
            return f"No server at {self.address}"
        return f"The {name} failed: {details}"

    def _add_frame(self, message: camera_pb2.CameraStreamReply) -> None:
        if message.encoding != camera_pb2.MJPEG:
            return
        with self._changed:
            self._position += 1
            frame = Frame(self._position, message.header.timestamp, message.image_data)
            self._keep(self._frames, frame)

    def _add_scan(self, message: lidar_pb2.PointCloud3) -> None:
        points = np.column_stack([np.asarray(axis, np.float32) for axis in (message.x, message.y, message.z)])
        points = points[np.einsum("ij,ij->i", points, points) > 0.1**2]
        with self._changed:
            self._position += 1
            self._keep(self._scans, Scan(self._position, points))

    def _keep(self, samples: deque, sample: Frame | Scan) -> None:
        now = time.monotonic()
        samples.append((now, sample))
        while samples[0][0] < now - _KEPT_S:
            samples.popleft()
        self._changed.notify_all()
