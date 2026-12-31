"""Finds the holds of a recording: the times when neither the board nor the rig moved."""

from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from threading import local

import cv2
import numpy as np

from calibration.board import MIN_CORNERS, BoardDetector, BoardSpec
from calibration.recording import Recording, RecordingError

_MAX_FRAME_GAP_NS = 500_000_000
_MAX_HOLD_NS = 8_000_000_000


@dataclass(frozen=True)
class HoldSettings:
    max_motion_px: float = 12.0
    """How far the board may move in the image during a hold: about 1 cm at 1 m, the sway of a hand. Both sensors see
    the board's mean pose then, so the motion itself does no harm."""
    trim_s: float = 0.3
    """Left out at both ends: scans and frames are paired by their order in the file, which is not exact."""
    min_length_s: float = 0.8
    """What must be left of a hold then."""


@dataclass(frozen=True)
class Detections:
    """The board in every frame of a recording."""

    image_size: tuple[int, int]  # width, height
    stamps_ns: np.ndarray  # F
    positions: np.ndarray  # F, in the file
    corners: np.ndarray  # F x N x 2, NaN where not seen

    @property
    def num_with_board(self) -> int:
        return int(np.count_nonzero(np.isfinite(self.corners[:, :, 0]).any(axis=1)))


@dataclass(frozen=True)
class Hold:
    recording: Recording
    frame: int  # one from its middle, to show
    start_s: float  # from the first frame of the recording
    length_s: float
    corners: np.ndarray  # N x 2, the mean over the hold; NaN where not seen
    scans: range


def detect_board(
    recording: Recording, spec: BoardSpec, progress: Callable[[float], None] = lambda _: None
) -> Detections:
    if recording.num_frames == 0:
        raise RecordingError(f"{recording.path.name}: no camera frames")
    if len(recording) == 0:
        raise RecordingError(f"{recording.path.name}: no LiDAR scans")
    per_thread = local()

    def detect(index: int):
        frame = recording.frame(index)
        gray = cv2.imdecode(np.frombuffer(frame.jpeg, np.uint8), cv2.IMREAD_GRAYSCALE) if frame.jpeg else None
        if gray is None:
            return frame, None, None
        if not hasattr(per_thread, "detector"):
            per_thread.detector = BoardDetector(spec)
        return frame, gray.shape[::-1], per_thread.detector.detect(gray)

    count = recording.num_frames
    stamps, positions = np.zeros(count, np.int64), np.zeros(count, np.int64)
    corners = np.full((count, spec.num_corners, 2), np.nan)
    sizes = set()
    with ThreadPoolExecutor() as pool:
        for index, (frame, size, found) in enumerate(pool.map(detect, range(count))):
            stamps[index], positions[index] = frame.stamp_ns, frame.position
            if size is not None:
                sizes.add(size)
            if found is not None:
                corners[index] = found
            progress((index + 1) / count)
    if len(sizes) != 1:
        raise RecordingError(f"{recording.path.name}: " + ("images of several sizes" if sizes else "no readable image"))
    return Detections(sizes.pop(), stamps, positions, corners)


def find_holds(recording: Recording, detections: Detections, settings: HoldSettings = HoldSettings()) -> list[Hold]:
    """The holds in the order of the recording, each pose once (the longest hold of it)."""
    needed_ns = int((settings.min_length_s + 2 * settings.trim_s) * 1e9)
    trim_ns = int(settings.trim_s * 1e9)
    stamps, corners = detections.stamps_ns, detections.corners
    last_still = _last_still_frame(detections, settings.max_motion_px)

    holds: list[Hold] = []
    pending = [(0, len(stamps))]
    while pending:
        # The longest window in this stretch; then the same before and after it.
        begin, end = pending.pop()
        if end - begin < 2:
            continue
        lasts = np.minimum(last_still[begin:end], end - 1)
        first = begin + int(np.argmax(stamps[lasts] - stamps[begin:end]))
        last = int(lasts[first - begin])
        if stamps[last] - stamps[first] < needed_ns:
            continue
        pending += [(begin, first), (last + 1, end)]

        kept = np.arange(first, last + 1)
        kept = kept[(stamps[kept] >= stamps[first] + trim_ns) & (stamps[kept] <= stamps[last] - trim_ns)]
        mean, complete = _mean_corners(corners[kept])
        if mean is None:
            continue
        with_board = kept[complete]
        holds.append(
            Hold(
                recording,
                int(with_board[len(with_board) // 2]),
                float(stamps[kept[0]] - stamps[0]) / 1e9,
                float(stamps[kept[-1]] - stamps[kept[0]]) / 1e9,
                mean,
                recording.scans_between(int(detections.positions[kept[0]]), int(detections.positions[kept[-1]])),
            )
        )
    return _each_pose_once(holds, settings.max_motion_px)


def _mean_corners(corners: np.ndarray) -> tuple[np.ndarray | None, np.ndarray]:
    """The mean over the frames that show all the corners seen most of the time, and which frames these are."""
    seen = np.isfinite(corners[:, :, 0])
    with_board = seen.any(axis=1)
    if np.count_nonzero(with_board) < max(3, 0.7 * len(corners)):
        return None, with_board
    often = seen[with_board].mean(axis=0) >= 0.8
    # A corner missing in some frames would have the mean of another time than the others.
    complete = seen[:, often].all(axis=1) & with_board
    if np.count_nonzero(often) < MIN_CORNERS or np.count_nonzero(complete) < max(3, 0.5 * len(corners)):
        return None, complete
    mean = np.full(corners.shape[1:], np.nan)
    mean[often] = corners[complete][:, often].mean(axis=0)
    return mean, complete


def _last_still_frame(detections: Detections, max_motion_px: float) -> np.ndarray:
    """For each frame the last one up to which no two frames differ by more than `max_motion_px`."""
    stamps, corners = detections.stamps_ns, detections.corners
    count = len(stamps)
    seen = np.isfinite(corners[:, :, 0]).any(axis=1)
    last = np.arange(count)
    end = 0
    for begin in range(count):
        if not seen[begin]:
            continue
        # The window of the frame before, without that frame, is still a window: only its end can move.
        end = max(end, begin)
        while end + 1 < count:
            candidate = end + 1
            if stamps[candidate] - stamps[end] > _MAX_FRAME_GAP_NS or stamps[candidate] < stamps[end]:
                break
            if stamps[candidate] - stamps[begin] > _MAX_HOLD_NS:
                break
            if seen[candidate]:
                window = np.arange(begin, candidate)[seen[begin:candidate]]
                if stamps[candidate] - stamps[window[-1]] > _MAX_FRAME_GAP_NS:
                    break
                if np.max(_motion(corners[window], corners[candidate]), initial=0.0) > max_motion_px:
                    break
            end = candidate
        last[begin] = end
    return last


def _motion(before: np.ndarray, after: np.ndarray) -> np.ndarray:
    """How far the board's corners moved in the image, px; infinite without common corners.

    Nine tenths of them moved less: a turn moves only the outer ones, and one corner may be found wrongly.
    """
    distance = np.linalg.norm(before - after, axis=-1)
    distance[np.isnan(distance).all(axis=-1)] = np.inf
    return np.nanpercentile(distance, 90, axis=-1, method="lower")


def _each_pose_once(holds: list[Hold], max_motion_px: float) -> list[Hold]:
    kept: list[Hold] = []
    for hold in sorted(holds, key=lambda hold: -hold.length_s):
        if all(_motion(other.corners[None], hold.corners)[0] > max_motion_px for other in kept):
            kept.append(hold)
    return sorted(kept, key=lambda hold: hold.start_s)
