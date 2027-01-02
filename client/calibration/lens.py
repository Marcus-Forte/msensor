"""The lens: OpenCV's pinhole model with distortion, and the pinhole without it that comes closest."""

from dataclasses import dataclass

import cv2
import numpy as np

from calibration.geometry import apply, transform

# k3 needs corners close to the image's own, which a small board rarely gives.
_FLAGS = cv2.CALIB_FIX_K3
MIN_VIEWS = 6


@dataclass(frozen=True)
class Lens:
    image_size: tuple[int, int]  # width, height
    matrix: np.ndarray  # 3 x 3; the centre of the top left pixel is (0, 0)
    distortion: np.ndarray  # k1, k2, p1, p2, k3

    def project(self, points: np.ndarray) -> np.ndarray:
        """Points of the camera frame (N x 3) with z > 0 to pixels (N x 2)."""
        if len(points) == 0:
            return np.empty((0, 2))
        zero = np.zeros(3)
        image, _ = cv2.projectPoints(np.asarray(points, np.float64), zero, zero, self.matrix, self.distortion)
        return image.reshape(-1, 2)

    def enlarged(self, factor: float) -> "Lens":
        """The lens of the same image with another size."""
        width, height = self.image_size
        matrix = self.matrix * factor
        matrix[:2, 2] += (factor - 1) / 2  # the image's edge stays its edge, half a pixel before the first centre
        matrix[2, 2] = 1.0
        return Lens((round(width * factor), round(height * factor)), matrix, self.distortion)

    def board_pose(self, view: np.ndarray, board_corners: np.ndarray) -> tuple[np.ndarray, float]:
        """camera_from_board of a view (see calibrate_lens()) and its reprojection error (rms, px)."""
        seen = np.isfinite(view[:, 0])
        _, rotation, translation = cv2.solvePnP(board_corners[seen], view[seen], self.matrix, self.distortion)
        pose = transform(cv2.Rodrigues(rotation)[0], translation)
        error = self.project(apply(pose, board_corners[seen])) - view[seen]
        return pose, float(np.sqrt(np.mean(np.sum(error**2, axis=1))))

    def rays(self, columns: int, rows: int) -> np.ndarray:
        """Points at depth 1 that show in a grid over the whole image, row by row (N x 3)."""
        rays = self._undistort(self.pixel_grid(columns, rows))
        return np.column_stack([rays, np.ones(len(rays))])

    def pixel_grid(self, columns: int, rows: int) -> np.ndarray:
        width, height = self.image_size
        x, y = np.meshgrid(np.linspace(0, width - 1, columns), np.linspace(0, height - 1, rows))
        return np.column_stack([x.ravel(), y.ravel()])

    def _undistort(self, pixels: np.ndarray) -> np.ndarray:
        criteria = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 100, 1e-9)
        rays = cv2.undistortPointsIter(pixels[:, None], self.matrix, self.distortion, None, None, criteria)
        return rays.reshape(-1, 2)


def lens_guess(image_size: tuple[int, int], field_of_view_deg: float) -> Lens:
    """A lens without distortion of that horizontal field of view."""
    width, height = image_size
    focal = width / 2 / np.tan(np.radians(field_of_view_deg) / 2)
    matrix = np.array([[focal, 0.0, (width - 1) / 2], [0.0, focal, (height - 1) / 2], [0.0, 0.0, 1.0]])
    return Lens(image_size, matrix, np.zeros(5))


@dataclass(frozen=True)
class Pinhole:
    """What mslam can take: no distortion."""

    fx: float
    fy: float
    cx: float
    cy: float
    max_error_px: float  # against the full model, anywhere in the image
    rms_error_px: float


def calibrate_lens(
    views: list[np.ndarray], board_corners: np.ndarray, image_size: tuple[int, int], guess: Lens | None = None
) -> tuple[Lens, list[np.ndarray], np.ndarray]:
    """The lens, camera_from_board of each view and the reprojection error of each view (rms, px).

    A view holds the image position of every corner of the board, NaN where it was not seen.
    """
    seen = [np.isfinite(view[:, 0]) for view in views]
    object_points = [board_corners[mask].astype(np.float32) for mask in seen]
    image_points = [view[mask].astype(np.float32) for view, mask in zip(views, seen)]
    matrix = guess.matrix.copy() if guess else None
    distortion = guess.distortion.copy() if guess else None
    flags = _FLAGS | (cv2.CALIB_USE_INTRINSIC_GUESS if guess else 0)
    _, matrix, distortion, rotations, translations, _, _, errors = cv2.calibrateCameraExtended(
        object_points, image_points, image_size, matrix, distortion, flags=flags
    )
    poses = [transform(cv2.Rodrigues(r)[0], t) for r, t in zip(rotations, translations)]
    return Lens(image_size, matrix, distortion.ravel()[:5]), poses, np.ravel(errors)


def closest_pinhole(lens: Lens) -> Pinhole:
    """Least squares over the whole image; the camera's axes stay, so it goes with the same extrinsics."""
    pixels, rays = lens.pixel_grid(49, 28), lens.rays(49, 28)
    fx, cx = np.polyfit(rays[:, 0], pixels[:, 0], 1)
    fy, cy = np.polyfit(rays[:, 1], pixels[:, 1], 1)
    error = np.hypot(fx * rays[:, 0] + cx - pixels[:, 0], fy * rays[:, 1] + cy - pixels[:, 1])
    return Pinhole(float(fx), float(fy), float(cx), float(cy), float(error.max()), float(np.sqrt(np.mean(error**2))))


def image_coverage(views: list[np.ndarray], image_size: tuple[int, int]) -> float:
    """The share of the image, in 8 x 6 cells, in which some corner was seen."""
    corners = np.concatenate([view[np.isfinite(view[:, 0])] for view in views])
    cells = np.floor(corners / image_size * (8, 6)).astype(int)
    return len(np.unique(cells, axis=0)) / 48
