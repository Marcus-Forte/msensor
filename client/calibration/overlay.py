"""Draws the LiDAR's points into a camera image, to check a calibration by eye."""

import cv2
import numpy as np

from calibration.geometry import apply, inverse
from calibration.lens import Lens
from calibration.recording import Recording, RecordingError

_MIN_DEPTH = 0.2  # m
_DEPTH_RANGE = (0.5, 6.0)  # m, of the colours


def draw_points(image: np.ndarray, points: np.ndarray, lens: Lens, lidar_from_camera: np.ndarray) -> np.ndarray:
    """A copy of the BGR image with the points (LiDAR frame), coloured by depth: red is near, blue is far."""
    seen = apply(inverse(lidar_from_camera), points)
    # Points far outside the image would fold back into it with the distortion.
    width, height = lens.image_size
    limit = 1.1 * np.array([width, height]) / (2 * lens.matrix[[0, 1], [0, 1]]) + 0.1
    in_front = seen[seen[:, 2] > _MIN_DEPTH]
    in_front = in_front[(np.abs(in_front[:, :2]) < limit * in_front[:, 2:]).all(axis=1)]
    in_front = in_front[np.argsort(-in_front[:, 2])]  # the nearest last, on top
    pixels = np.rint(lens.project(in_front)).astype(int)

    low, high = np.log(_DEPTH_RANGE)
    shade = 255 * (1 - np.clip((np.log(in_front[:, 2]) - low) / (high - low), 0, 1))
    colors = cv2.applyColorMap(shade.astype(np.uint8).reshape(-1, 1), cv2.COLORMAP_TURBO).reshape(-1, 3)
    result = image.copy()
    for shift_x in (0, 1):
        for shift_y in (0, 1):
            x, y = pixels[:, 0] + shift_x, pixels[:, 1] + shift_y
            inside = (x >= 0) & (x < width) & (y >= 0) & (y < height)
            result[y[inside], x[inside]] = colors[inside]
    return result


def draw_frame(
    recording: Recording, frame_index: int, lens: Lens, lidar_from_camera: np.ndarray, scans: range | int = 5
) -> np.ndarray:
    """A frame (BGR) with the points of `scans`, or of that many scans around it."""
    frame = recording.frame(frame_index)
    image = cv2.imdecode(np.frombuffer(frame.jpeg, np.uint8), cv2.IMREAD_COLOR) if frame.jpeg else None
    if image is None:
        raise RecordingError(f"{recording.path.name}: frame {frame_index} is not readable")
    if image.shape[1::-1] != tuple(lens.image_size):
        raise RecordingError(
            f"{recording.path.name}: images of {image.shape[1]}x{image.shape[0]}, but the calibration is for "
            f"{lens.image_size[0]}x{lens.image_size[1]}"
        )
    if isinstance(scans, int):
        scans = recording.scans_around(frame.position, scans)
    return draw_points(image, recording.points(scans), lens, lidar_from_camera)
