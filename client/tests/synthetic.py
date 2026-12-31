"""A rig with a known calibration in front of a board: what its sensors would record."""

import struct
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

from calibration.board import BoardSpec
from calibration.geometry import apply, inverse, lidar_from_camera, rotation_from_vector, transform
from calibration.lens import Lens
from proto_gen import camera_pb2, recording_pb2

WALL_X = 3.0  # m, a wall behind the board
_BOARD_PIXELS_PER_MM = 4


@dataclass
class Rig:
    spec: BoardSpec = field(default_factory=BoardSpec)
    lens: Lens = field(
        default_factory=lambda: Lens(
            (1536, 864),
            np.array([[1130.0, 0.0, 775.0], [0.0, 1128.0, 425.0], [0.0, 0.0, 1.0]]),
            np.array([0.03, -0.05, 0.0005, -0.0004, 0.0]),
        )
    )
    lidar_from_camera: np.ndarray = field(
        default_factory=lambda: lidar_from_camera(np.array([0.05, 0.03, -0.06]), np.radians([1.5, -1.0, 2.0]))
    )
    range_noise: float = 0.02
    seed: int = 1

    def __post_init__(self) -> None:
        self.random = np.random.default_rng(self.seed)

    def board_poses(self, count: int = 18, tilt_deg: float = 28.0) -> list[np.ndarray]:
        """camera_from_board of boards in the part of the image the LiDAR sees, tilted all around."""
        poses = []
        for index in range(count):
            distance = self.random.uniform(0.75, 1.4)
            pixel = np.array([self.random.uniform(350, 1200), self.random.uniform(230, 480)])
            centre = np.append((pixel - self.lens.matrix[:2, 2]) / self.lens.matrix[[0, 1], [0, 1]], 1.0) * distance
            direction = 2.4 * index  # the golden angle: never the same one
            tilt = np.radians(tilt_deg * (0.4 + 0.6 * (index % 3) / 2))
            rotation = rotation_from_vector(tilt * np.array([np.cos(direction), np.sin(direction), 0.0]))
            rotation = rotation @ rotation_from_vector([0, 0, self.random.uniform(-0.2, 0.2)])
            poses.append(transform(rotation, centre - rotation @ self.spec.centre))
        return poses

    def corners(self, camera_from_board: np.ndarray, noise_px: float = 0.1) -> np.ndarray:
        corners = self.lens.project(apply(camera_from_board, self.spec.corners))
        return corners + self.random.normal(0, noise_px, corners.shape)

    def scan(self, camera_from_board: np.ndarray | None, count: int = 9600) -> np.ndarray:
        """Points on the board (if any) and the wall behind it; 0,0,0 where the LiDAR has no return."""
        azimuth = self.random.uniform(-np.pi, np.pi, count)
        height = self.random.uniform(np.sin(np.radians(-7)), np.sin(np.radians(52)), count)
        flat = np.sqrt(1 - height**2)
        rays = np.column_stack([flat * np.cos(azimuth), flat * np.sin(azimuth), height])
        ranges = np.full(count, np.inf)
        ahead = rays[:, 0] > 0.3
        ranges[ahead] = WALL_X / rays[ahead, 0]
        if camera_from_board is not None:
            board_from_lidar = inverse(self.lidar_from_camera @ camera_from_board)
            start, directions = board_from_lidar[:3, 3], rays @ board_from_lidar[:3, :3].T
            with np.errstate(divide="ignore"):
                distance = -start[2] / directions[:, 2]
            hit = start + distance[:, None] * directions - self.spec.centre
            on_board = (distance > 0) & (np.abs(hit[:, :2]) <= self.spec.half_size).all(axis=1)
            ranges[on_board] = distance[on_board]
        ranges = ranges + self.random.normal(0, self.range_noise, count)
        ranges[~np.isfinite(ranges)] = 0.0
        return (rays * ranges[:, None]).astype(np.float32)

    def image(self, camera_from_board: np.ndarray | None) -> np.ndarray:
        """Gray image of the board on its panel, with the lens distortion."""
        width, height = self.lens.image_size
        image = np.full((height, width), 110, np.uint8)
        if camera_from_board is None:
            return image
        size = [round(n * self.spec.square_mm * _BOARD_PIXELS_PER_MM) for n in (self.spec.columns, self.spec.rows)]
        margin = 10 * _BOARD_PIXELS_PER_MM
        print_out = cv2.copyMakeBorder(
            self.spec.charuco.generateImage(size), margin, margin, margin, margin, cv2.BORDER_CONSTANT, value=255
        )
        # Where each pixel's ray meets the board.
        columns, rows = np.meshgrid(np.arange(width, dtype=np.float64), np.arange(height, dtype=np.float64))
        pixels = np.column_stack([columns.ravel(), rows.ravel()])[:, None]
        rays = cv2.undistortPoints(pixels, self.lens.matrix, self.lens.distortion).reshape(-1, 2)
        rays = np.column_stack([rays, np.ones(len(rays))])
        board_from_camera = inverse(camera_from_board)
        start, directions = board_from_camera[:3, 3], rays @ board_from_camera[:3, :3].T
        hit = start + (-start[2] / directions[:, 2])[:, None] * directions
        source = hit[:, :2] * 1000 * _BOARD_PIXELS_PER_MM - 0.5 + margin
        source = source.astype(np.float32).reshape(height, width, 2)
        print_out = cv2.GaussianBlur(print_out, (0, 0), 1.2)
        return cv2.remap(print_out, source, None, cv2.INTER_LINEAR, dst=image, borderMode=cv2.BORDER_TRANSPARENT)

    def write_recording(self, path: Path, poses: list[np.ndarray], hold_s: float = 2.4, pause_s: float = 0.4) -> None:
        """Holds at 10 frames and 20 scans per second. In the pauses no board is seen."""
        time_ns = 5_000_000_000
        with open(path, "wb") as file:
            for pose in poses:
                for seen, duration in ((pose, hold_s), (None, pause_s)):
                    jpeg = cv2.imencode(".jpg", self.image(seen), [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes()
                    for step in range(round(duration * 20)):
                        write_scan(file, time_ns, self.scan(seen))
                        if step % 2 == 0:
                            write_frame(file, time_ns + 10_000_000, jpeg, self.lens.image_size)
                        time_ns += 50_000_000


def write_scan(file, stamp_ns: int, points: np.ndarray) -> None:
    entry = recording_pb2.RecordingEntry()
    entry.scan.header.timestamp = stamp_ns
    entry.scan.x.extend(points[:, 0].tolist())
    entry.scan.y.extend(points[:, 1].tolist())
    entry.scan.z.extend(points[:, 2].tolist())
    entry.scan.intensity.extend([10] * len(points))
    _write(file, entry)


def write_frame(file, stamp_ns: int, jpeg: bytes, size: tuple[int, int]) -> None:
    entry = recording_pb2.RecordingEntry()
    entry.camera.header.timestamp = stamp_ns
    entry.camera.width, entry.camera.height = size
    entry.camera.encoding = camera_pb2.MJPEG
    entry.camera.image_data = jpeg
    _write(file, entry)


def _write(file, entry: recording_pb2.RecordingEntry) -> None:
    data = entry.SerializeToString()
    file.write(struct.pack("=Q", len(data)) + data)
