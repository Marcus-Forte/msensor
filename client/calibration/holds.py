"""A hold: a time in which neither the board nor the rig moved."""

from dataclasses import dataclass

import numpy as np

from calibration.board import MIN_CORNERS

MAX_FRAME_GAP_NS = 500_000_000


@dataclass(frozen=True)
class HoldSettings:
    max_motion_px: float = 12.0
    """How far the board may move in the image during a hold: about 1 cm at 1 m, the sway of a hand. Both sensors see
    the board's mean pose then, so the motion itself does no harm."""
    trim_s: float = 0.3
    """Left out at both ends: scans and frames are paired by the order in which they come in, which is not exact."""


@dataclass(frozen=True)
class Hold:
    """What both sensors saw in it."""

    corners: np.ndarray  # N x 2, px, the mean; NaN where not seen
    points: np.ndarray  # M x 3, m, of all the scans
    jpeg: bytes  # an image from its middle, to show
    length_s: float


def mean_corners(corners: np.ndarray) -> np.ndarray | None:
    """The mean over the frames (F x N x 2) that show all the corners seen most of the time; None if too few do."""
    seen = np.isfinite(corners[:, :, 0])
    with_board = seen.any(axis=1)
    # In a soft image the board is found only now and then. Always at the same place, it did not move in between.
    if np.count_nonzero(with_board) < max(3, 0.3 * len(corners)):
        return None
    often = seen[with_board].mean(axis=0) >= 0.8
    # A corner missing in some frames would have the mean of another time than the others.
    complete = seen[:, often].all(axis=1) & with_board
    if np.count_nonzero(often) < MIN_CORNERS or np.count_nonzero(complete) < max(3, 0.2 * len(corners)):
        return None
    mean = np.full(corners.shape[1:], np.nan)
    mean[often] = corners[complete][:, often].mean(axis=0)
    return mean


def motion(before: np.ndarray, after: np.ndarray) -> np.ndarray:
    """How far the board's corners moved in the image, px; infinite without common corners.

    Nine tenths of them moved less: a turn moves only the outer ones, and one corner may be found wrongly.
    """
    distance = np.linalg.norm(before - after, axis=-1)
    distance[np.isnan(distance).all(axis=-1)] = np.inf
    return np.nanpercentile(distance, 90, axis=-1, method="lower")
