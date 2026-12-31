"""Brings the camera's image and the LiDAR's points together, to check a calibration by eye."""

from dataclasses import replace

import cv2
import numpy as np

from calibration.geometry import apply, inverse
from calibration.holds import Hold
from calibration.lens import Lens

_MIN_DEPTH = 0.2  # m
_DEPTH_RANGE = (0.5, 6.0)  # m, of the colours
_MAX_POINTS = 150_000  # in all directions; more would hide the image


def draw_points(image: np.ndarray, points: np.ndarray, lens: Lens, lidar_from_camera: np.ndarray) -> np.ndarray:
    """A copy of the BGR image with the points (LiDAR frame), coloured by depth: red is near, blue is far."""
    width, height = lens.image_size
    _, pixels, depths = _seen(points, lens, lidar_from_camera)
    if len(depths) == 0:
        return image.copy()
    low, high = np.log(_DEPTH_RANGE)
    shade = 255 * (1 - np.clip((np.log(depths) - low) / (high - low), 0, 1))
    colors = cv2.applyColorMap(shade.astype(np.uint8).reshape(-1, 1), cv2.COLORMAP_TURBO).reshape(-1, 3)
    result = image.copy()
    for shift_x in (-1, 0, 1):
        for shift_y in (-1, 0, 1):
            x, y = np.clip(pixels[:, 0] + shift_x, 0, width - 1), np.clip(pixels[:, 1] + shift_y, 0, height - 1)
            result[y, x] = colors
    return result


def color_points(
    image: np.ndarray, points: np.ndarray, lens: Lens, lidar_from_camera: np.ndarray, other: tuple[int, int, int]
) -> np.ndarray:
    """What the camera sees at each point, from its BGR image, as RGB (N x 3); `other` for the points out of view."""
    colors = np.full((len(points), 3), other, np.uint8)
    indices, pixels, _ = _seen(points, lens, lidar_from_camera)
    colors[indices] = image[pixels[:, 1], pixels[:, 0], ::-1]
    return colors


def _seen(points: np.ndarray, lens: Lens, lidar_from_camera: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The points in the image, the nearest last: their indices, pixels (K x 2) and depths (m)."""
    in_camera = apply(inverse(lidar_from_camera), points)
    size = np.array(lens.image_size)
    # Points far outside the image would fold back into it with the distortion.
    limit = 1.1 * size / (2 * lens.matrix[[0, 1], [0, 1]]) + 0.1
    depths = in_camera[:, 2]
    ahead = (depths > _MIN_DEPTH) & (np.abs(in_camera[:, :2]) < limit * depths[:, None]).all(axis=1)
    indices = np.flatnonzero(ahead)
    indices = indices[np.argsort(-depths[indices])]
    if len(indices) == 0:
        return indices, np.empty((0, 2), int), np.empty(0)
    pixels = np.rint(lens.project(in_camera[indices])).astype(int)
    inside = ((pixels >= 0) & (pixels < size)).all(axis=1)
    return indices[inside], pixels[inside], depths[indices[inside]]


def draw_hold(hold: Hold, lens: Lens, lidar_from_camera: np.ndarray, zoom: bool) -> np.ndarray:
    """The image of a hold (BGR) with its points; with `zoom` only the board and what is around it."""
    image = cv2.imdecode(np.frombuffer(hold.jpeg, np.uint8), cv2.IMREAD_COLOR)
    if not zoom:
        return draw_points(image, hold.points[:: 1 + len(hold.points) // _MAX_POINTS], lens, lidar_from_camera)
    low, high = np.nanmin(hold.corners, axis=0), np.nanmax(hold.corners, axis=0)
    size = np.array(lens.image_size)
    # A window with the shape of the image, in which the corners take up the middle third.
    share = min(1.0, 3 * float(((high - low) / size).max()))
    window = size * share
    left, top = np.clip((low + high) / 2 - window / 2, 0, size - window)
    # Enlarged before the points are drawn, so they stay small.
    large = cv2.resize(image, None, fx=1 / share, fy=1 / share, interpolation=cv2.INTER_CUBIC)
    lens = lens.enlarged(1 / share)
    lens = replace(lens, image_size=large.shape[1::-1])
    drawn = draw_points(large, hold.points, lens, lidar_from_camera)
    left, top = round(left / share), round(top / share)
    return drawn[top : top + size[1], left : left + size[0]]
