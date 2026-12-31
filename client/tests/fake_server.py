"""An msensor server without sensors: it streams what it is given."""

import threading
from collections.abc import Callable, Iterator
from concurrent import futures

import grpc

from proto_gen import camera_pb2, camera_pb2_grpc, lidar_pb2, lidar_pb2_grpc


class FakeServer(camera_pb2_grpc.CameraServiceServicer, lidar_pb2_grpc.LidarServiceServicer):
    """`frames` and `scans` make the samples of a stream; None stands for a sensor that the server does not have."""

    def __init__(
        self,
        frames: Callable[[], Iterator[camera_pb2.CameraStreamReply]] | None,
        scans: Callable[[], Iterator[lidar_pb2.PointCloud3]] | None,
        port: int = 0,
    ):
        self._frames, self._scans = frames, scans
        self.stopped = threading.Event()
        self._server = grpc.server(futures.ThreadPoolExecutor(max_workers=8))
        camera_pb2_grpc.add_CameraServiceServicer_to_server(self, self._server)
        lidar_pb2_grpc.add_LidarServiceServicer_to_server(self, self._server)
        self.port = self._server.add_insecure_port(f"127.0.0.1:{port}")
        self._server.start()

    @property
    def address(self) -> str:
        return f"127.0.0.1:{self.port}"

    def stop(self) -> None:
        self.stopped.set()
        self._server.stop(grace=None).wait()

    def getCameraFrame(self, request, context):  # noqa: N802
        yield from self._samples(self._frames, "Camera", context)

    def getLidarScan(self, request, context):  # noqa: N802
        yield from self._samples(self._scans, "Lidar", context)

    def _samples(self, make: Callable[[], Iterator] | None, name: str, context: grpc.ServicerContext) -> Iterator:
        if make is None:
            context.abort(grpc.StatusCode.UNAVAILABLE, f"{name} not available")
        for sample in make():
            if self.stopped.is_set() or not context.is_active():
                return
            yield sample
