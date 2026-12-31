"""Reads .pbscan recordings: a native-endian uint64 byte count and a serialized RecordingEntry, repeated."""

import mmap
import struct
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from google.protobuf.message import DecodeError

from proto_gen import camera_pb2, recording_pb2

_SIZE = struct.Struct("=Q")
_MAX_ENTRY = 2**31 - 1
# An entry is only a oneof, so it starts with the tag of its member: (field number << 3) | 2.
_SCAN_TAG = 1 << 3 | 2
_CAMERA_TAG = 3 << 3 | 2


class RecordingError(RuntimeError):
    """The file is not a recording, or has nothing to calibrate with."""


@dataclass(frozen=True)
class Frame:
    """A camera frame and its place in the file."""

    position: int
    stamp_ns: int
    jpeg: bytes


class Recording:
    """Random access to the scans and camera frames of a recording.

    As with ScanPlayer, the recording ends before the first entry that is not whole.
    """

    def __init__(self, path: Path):
        self.path = Path(path)
        self._scans: list[tuple[int, int]] = []
        self._frames: list[tuple[int, int]] = []
        self._data: mmap.mmap | bytes = b""
        with open(self.path, "rb") as file:
            if self.path.stat().st_size > 0:
                self._data = mmap.mmap(file.fileno(), 0, access=mmap.ACCESS_READ)
        self._index()

    def _index(self) -> None:
        offset, end = 0, len(self._data)
        while end - offset >= _SIZE.size:
            (size,) = _SIZE.unpack_from(self._data, offset)
            start = offset + _SIZE.size
            if size == 0 or size > _MAX_ENTRY or size > end - start:
                break
            tag = self._data[start]
            if tag == _SCAN_TAG:
                self._scans.append((start, size))
            elif tag == _CAMERA_TAG:
                self._frames.append((start, size))
            offset = start + size
        if offset == 0 and end > 0:
            raise RecordingError(f"{self.path.name}: not a recording, or damaged from its start")
        self.bytes_left_out = end - offset
        self._scan_positions = np.array([start for start, _ in self._scans], dtype=np.int64)

    def __len__(self) -> int:
        return len(self._scans)

    @property
    def num_frames(self) -> int:
        return len(self._frames)

    def _entry(self, start: int, size: int) -> recording_pb2.RecordingEntry:
        try:
            return recording_pb2.RecordingEntry.FromString(self._data[start : start + size])
        except DecodeError as error:
            raise RecordingError(f"{self.path.name}: damaged entry at byte {start}") from error

    def frame(self, index: int) -> Frame:
        start, size = self._frames[index]
        camera = self._entry(start, size).camera
        jpeg = camera.image_data if camera.encoding == camera_pb2.MJPEG else b""
        return Frame(start, camera.header.timestamp, jpeg)

    def scan_points(self, index: int) -> np.ndarray:
        """The points of a scan (N x 3, m), without those the LiDAR got no return for."""
        scan = self._entry(*self._scans[index]).scan
        points = np.column_stack([np.asarray(axis, dtype=np.float32) for axis in (scan.x, scan.y, scan.z)])
        return points[np.einsum("ij,ij->i", points, points) > 0.1**2]

    def scans_between(self, first_position: int, last_position: int) -> range:
        """The scans that lie between two places in the file."""
        begin, end = np.searchsorted(self._scan_positions, [first_position, last_position])
        return range(int(begin), int(end))

    def scans_around(self, position: int, count: int) -> range:
        """The `count` scans nearest to a place in the file."""
        middle = int(np.searchsorted(self._scan_positions, position))
        begin = max(0, min(middle - count // 2, len(self) - count))
        return range(begin, min(len(self), begin + count))

    def points(self, scans: range) -> np.ndarray:
        parts = [self.scan_points(index) for index in scans]
        return np.concatenate(parts) if parts else np.empty((0, 3), dtype=np.float32)


def find_recordings(paths: list[Path]) -> Iterator[Path]:
    """The files among `paths` and the .pbscan files directly in the folders among them."""
    for path in paths:
        if path.is_dir():
            yield from sorted(path.glob("*.pbscan"))
        else:
            yield path
