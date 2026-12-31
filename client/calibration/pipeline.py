"""From recordings to a calibration."""

from collections.abc import Callable
from dataclasses import dataclass, field, replace

import numpy as np

from calibration.board import BoardSpec
from calibration.geometry import apply, inverse, lidar_from_camera, pose_difference
from calibration.holds import Hold, HoldSettings, detect_board, find_holds
from calibration.lens import MIN_VIEWS, Lens, Pinhole, calibrate_lens, closest_pinhole, image_coverage
from calibration.planes import (
    SEARCH,
    BoardPoints,
    PlaneError,
    cut_board,
    plane_error,
    solve_extrinsics,
    weakest_tilt,
)
from calibration.recording import Recording

MIN_TILT = 0.08
"""Of weakest_tilt(): below it a direction is undetermined."""
_GOOD_TILT = 0.15
_GOOD_HOLDS = 12
_GOOD_COVERAGE = 0.4
_GOOD_POSITION = 0.01  # m
_GOOD_PX = 4.0  # what mslam's colouring tolerates
_CHECK_DEPTH = 2.0  # m, of the points whose place in the image is compared

Progress = Callable[[str, float], None]


class CalibrationError(RuntimeError):
    """The recordings do not determine the calibration. The message says what is missing."""


@dataclass(frozen=True)
class Settings:
    board: BoardSpec = BoardSpec()
    holds: HoldSettings = HoldSettings()
    # The first guess of the camera's pose in the LiDAR frame, in mslam's convention.
    guess_translation: tuple[float, float, float] = (0.0, 0.0, 0.0)  # m
    guess_rotation_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)  # roll, pitch, yaw
    # Not estimated, as nothing moves in a hold: only passed on to mslam's block.
    time_offset_ms: float = 0.0


@dataclass(frozen=True)
class HoldResult:
    hold: Hold
    camera_from_board: np.ndarray
    reprojection_px: float  # rms
    board: BoardPoints | None  # None: the LiDAR did not see it, so it only counted for the lens
    weight: float = 0.0  # 1, or less if the hold does not fit the others
    left_out_error: PlaneError | None = None  # against the calibration made without this hold


@dataclass(frozen=True)
class Uncertainty:
    """Standard deviations, from leaving out one hold at a time (jackknife)."""

    translation: np.ndarray  # m, along the LiDAR's axes
    rotation_deg: np.ndarray  # about the LiDAR's axes
    focal_length_px: np.ndarray  # fx, fy
    principal_point_px: np.ndarray  # cx, cy
    # Of a LiDAR point's place in the image, 2 m away: rms over the image, and at its worst place. The errors of lens
    # and pose partly cancel there, so this says more than they do.
    image_px: float
    image_max_px: float


@dataclass(frozen=True)
class Calibration:
    lens: Lens
    pinhole: Pinhole
    lidar_from_camera: np.ndarray
    uncertainty: Uncertainty
    settings: Settings
    holds: list[HoldResult]
    tilt: float  # weakest_tilt()
    coverage: float  # image_coverage()
    halves: tuple[float, float, float] | None  # deg, m and px (rms) between the calibrations from every other hold
    black_offset: float  # m: how much farther the LiDAR sees black squares than the rest of the board
    warnings: list[str] = field(default_factory=list)

    @property
    def with_lidar(self) -> list[HoldResult]:
        return [result for result in self.holds if result.board is not None]


@dataclass(frozen=True)
class _Solution:
    lens: Lens
    camera_from_board: list[np.ndarray]
    reprojection_px: np.ndarray
    lidar_from_camera: np.ndarray
    weights: np.ndarray  # of the holds with LiDAR points


def calibrate(
    recordings: list[Recording], settings: Settings = Settings(), progress: Progress = lambda *_: None
) -> Calibration:
    """Throws RecordingError or CalibrationError, whose messages are meant for the user."""
    holds, image_size = _all_holds(recordings, settings, progress)
    progress("Lens", 0.0)
    holds, lens, poses = _without_bad_views(holds, settings.board, image_size)
    _check_tilt(poses)  # first of all: without tilts the lens is wrong too, and nothing is where it should be

    # LiDAR points on the boards, cut out again with every better pose.
    clouds = []
    for index, hold in enumerate(holds):
        progress("Reading the LiDAR points", index / len(holds))
        clouds.append(hold.recording.points(hold.scans))
    pose = lidar_from_camera(np.array(settings.guess_translation), np.radians(settings.guess_rotation_deg))
    boards: list[BoardPoints | None] = []
    for step, margin in enumerate(SEARCH):
        progress("Fitting the board planes", step / len(SEARCH))
        boards = [
            cut_board(cloud, pose @ board_pose, settings.board, margin, seed=index)
            for index, (cloud, board_pose) in enumerate(zip(clouds, poses))
        ]
        _check_boards(boards, poses)
        pose, _ = _extrinsics(pose, poses, boards)

    solution = _solve(holds, boards, settings.board, lens, pose)
    return _assess(holds, boards, solution, settings, progress)


def _all_holds(recordings: list[Recording], settings: Settings, progress: Progress) -> tuple[list[Hold], tuple]:
    holds, sizes, with_board, frames = [], set(), 0, 0
    for recording in recordings:
        name = f"Looking for the board in {recording.path.name}"
        detections = detect_board(recording, settings.board, lambda fraction: progress(name, fraction))
        holds += find_holds(recording, detections, settings.holds)
        sizes.add(detections.image_size)
        with_board += detections.num_with_board
        frames += recording.num_frames
    if len(sizes) > 1:
        raise CalibrationError("The recordings have images of different sizes: they need a calibration each.")
    if with_board == 0:
        raise CalibrationError(
            f"The board is in none of the {frames} images. Check that its size and marker dictionary are the printed "
            "ones, that it is about 1 m away or closer, and that the images are sharp."
        )
    if len(holds) < MIN_VIEWS:
        raise CalibrationError(
            f"Only {len(holds)} holds found, at least {MIN_VIEWS} are needed and 15 to 20 are good. The board is in "
            f"{with_board} of {frames} images: hold it still for about 3 s in each pose, or allow more motion."
        )
    return holds, sizes.pop()


def _without_bad_views(holds: list[Hold], board: BoardSpec, image_size: tuple) -> tuple[list[Hold], Lens, list]:
    lens, poses, errors = calibrate_lens([hold.corners for hold in holds], board.corners, image_size)
    good = errors <= max(1.0, 3 * float(np.median(errors)))
    if not good.all() and np.count_nonzero(good) >= MIN_VIEWS:
        holds = [hold for hold, is_good in zip(holds, good) if is_good]
        lens, poses, _ = calibrate_lens([hold.corners for hold in holds], board.corners, image_size)
    return holds, lens, poses


def _check_boards(boards: list[BoardPoints | None], poses: list[np.ndarray]) -> None:
    found = [pose for board, pose in zip(boards, poses) if board is not None]
    if len(found) < MIN_VIEWS:
        raise CalibrationError(
            f"The LiDAR points of the board were found in only {len(found)} of {len(poses)} holds, at least "
            f"{MIN_VIEWS} are needed. Hold it in the upper two thirds of the image, 0.7 to 1.1 m away and clear of "
            "the wall. If the camera does not look along the LiDAR's +x, set the first guess."
        )
    _check_tilt(found)


def _check_tilt(poses: list[np.ndarray]) -> None:
    tilt, direction = weakest_tilt(poses)
    if tilt < MIN_TILT:
        raise CalibrationError(
            f"The board was hardly tilted {_tilt_advice(direction)}, so the calibration is not determined. "
            "Add holds with about 30 degrees of it."
        )


def _tilt_advice(direction: np.ndarray) -> str:
    """The turn of the board that would give its normal a component along `direction` (camera axes)."""
    x, y, _ = np.abs(direction)
    if x > 2 * y:
        return "to the left and right (turned about its vertical axis)"
    if y > 2 * x:
        return "up and down (turned about its horizontal axis)"
    return "in one of the diagonal directions"


def _extrinsics(guess: np.ndarray, poses: list[np.ndarray], boards: list[BoardPoints | None]):
    pairs = [(pose, board) for pose, board in zip(poses, boards) if board is not None]
    return solve_extrinsics(guess, [pose for pose, _ in pairs], [board for _, board in pairs])


def _solve(
    holds: list[Hold], boards: list[BoardPoints | None], spec: BoardSpec, lens: Lens, guess: np.ndarray
) -> _Solution:
    lens, poses, errors = calibrate_lens([hold.corners for hold in holds], spec.corners, lens.image_size, lens)
    pose, weights = _extrinsics(guess, poses, boards)
    return _Solution(lens, poses, errors, pose, weights)


def _determined(boards: list[BoardPoints | None], poses: list[np.ndarray]) -> bool:
    found = [pose for board, pose in zip(boards, poses) if board is not None]
    return len(found) >= MIN_VIEWS and weakest_tilt(found)[0] >= MIN_TILT


def _assess(
    holds: list[Hold], boards: list[BoardPoints | None], solution: _Solution, settings: Settings, progress: Progress
) -> Calibration:
    def solve_some(chosen: list[int]) -> _Solution:
        return _solve(
            [holds[i] for i in chosen],
            [boards[i] for i in chosen],
            settings.board,
            solution.lens,
            solution.lidar_from_camera,
        )

    # Without each hold in turn, lens included.
    everything = list(range(len(holds)))
    results, others = [], []
    weights = iter(solution.weights)
    for index, board in enumerate(boards):
        progress("Checking against each hold", index / len(holds))
        others.append(solve_some(everything[:index] + everything[index + 1 :]))
        result = HoldResult(
            holds[index], solution.camera_from_board[index], float(solution.reprojection_px[index]), board
        )
        if board is not None:
            error = plane_error(others[-1].lidar_from_camera, solution.camera_from_board[index], board)
            result = replace(result, weight=float(next(weights)), left_out_error=error)
        results.append(result)

    halves = None
    if all(
        _determined(boards[start::2], solution.camera_from_board[start::2]) and len(holds[start::2]) >= MIN_VIEWS
        for start in (0, 1)
    ):
        first, second = (solve_some(everything[start::2]) for start in (0, 1))
        rotation, translation = pose_difference(first.lidar_from_camera, second.lidar_from_camera)
        shift = image_shift((first.lens, first.lidar_from_camera), (second.lens, second.lidar_from_camera))
        halves = (
            float(np.degrees(np.linalg.norm(rotation))),
            float(np.linalg.norm(translation)),
            float(np.sqrt(np.mean(np.sum(shift**2, axis=1)))),
        )

    found = [pose for board, pose in zip(boards, solution.camera_from_board) if board is not None]
    calibration = Calibration(
        lens=solution.lens,
        pinhole=closest_pinhole(solution.lens),
        lidar_from_camera=solution.lidar_from_camera,
        uncertainty=_jackknife(solution, others),
        settings=settings,
        holds=results,
        tilt=weakest_tilt(found)[0],
        coverage=image_coverage([hold.corners for hold in holds], solution.lens.image_size),
        halves=halves,
        black_offset=_black_offset(results, solution.lidar_from_camera, settings.board),
    )
    calibration.warnings.extend(_warnings(calibration))
    return calibration


def image_shift(first: tuple[Lens, np.ndarray], second: tuple[Lens, np.ndarray]) -> np.ndarray:
    """How far LiDAR points 2 m away move in the image from one lens and lidar_from_camera to another (N x 2, px)."""
    lens, pose = first
    points = lens.rays(12, 7) * _CHECK_DEPTH
    return second[0].project(apply(inverse(second[1]) @ pose, points)) - lens.project(points)


def _jackknife(solution: _Solution, others: list[_Solution]) -> Uncertainty:
    def deviation(values: list[np.ndarray]) -> np.ndarray:
        spread = np.array(values) - np.mean(values, axis=0)
        return np.sqrt((len(values) - 1) / len(values) * np.sum(spread**2, axis=0))

    differences = [pose_difference(solution.lidar_from_camera, other.lidar_from_camera) for other in others]
    best = solution.lens, solution.lidar_from_camera
    shifts = deviation([image_shift(best, (other.lens, other.lidar_from_camera)) for other in others])
    shifts = np.linalg.norm(shifts, axis=1)
    return Uncertainty(
        translation=deviation([translation for _, translation in differences]),
        rotation_deg=np.degrees(deviation([rotation for rotation, _ in differences])),
        focal_length_px=deviation([other.lens.matrix[[0, 1], [0, 1]] for other in others]),
        principal_point_px=deviation([other.lens.matrix[[0, 1], [2, 2]] for other in others]),
        image_px=float(np.sqrt(np.mean(shifts**2))),
        image_max_px=float(shifts.max()),
    )


def _black_offset(results: list[HoldResult], pose: np.ndarray, spec: BoardSpec) -> float:
    square = spec.square_mm / 1000
    differences = []
    for result in results:
        if result.board is None:
            continue
        local = apply(inverse(pose @ result.camera_from_board), result.board.points)
        cell, within = np.divmod(local[:, :2] / square, 1.0)
        inside = ((cell >= 0) & (cell < (spec.columns, spec.rows))).all(axis=1)
        # The top left square is black. Its edge is left out: the LiDAR's spot is not a point.
        black = inside & (cell.sum(axis=1) % 2 == 0) & (np.abs(within - 0.5) < 0.35).all(axis=1)
        if min(np.count_nonzero(black), np.count_nonzero(~black)) >= 50:
            differences.append(local[black, 2].mean() - local[~black, 2].mean())
    return float(np.median(differences)) if differences else float("nan")


def _warnings(calibration: Calibration) -> list[str]:
    warnings = []
    uncertainty, used = calibration.uncertainty, calibration.with_lidar
    if len(used) < _GOOD_HOLDS:
        warnings.append(f"Only {len(used)} holds are seen by both sensors; 15 to 20 are good.")
    if calibration.tilt < _GOOD_TILT:
        directions = weakest_tilt([result.camera_from_board for result in used])[1]
        warnings.append(f"The board was little tilted {_tilt_advice(directions)}: add such holds.")
    if calibration.coverage < _GOOD_COVERAGE:
        warnings.append(
            f"The board was seen in only {calibration.coverage:.0%} of the image: the lens values are a guess elsewhere."
        )
    if uncertainty.image_px > _GOOD_PX or uncertainty.translation.max() > _GOOD_POSITION:
        warnings.append(
            f"The result is uncertain: {uncertainty.image_px:.1f} px in the image and up to "
            f"{uncertainty.translation.max() * 1000:.0f} mm in position. More holds, tilts and a larger panel help."
        )
    bad = [str(i + 1) for i, r in enumerate(calibration.holds) if r.board is not None and r.weight < 0.5]
    if bad:
        warnings.append(f"Holds that do not fit the others and count less: {', '.join(bad)}.")
    if calibration.pinhole.max_error_px > _GOOD_PX:
        warnings.append(
            f"mslam's camera model has no distortion: its block is off by up to {calibration.pinhole.max_error_px:.1f} px."
        )
    for recording in {id(r.hold.recording): r.hold.recording for r in calibration.holds}.values():
        if recording.bytes_left_out:
            warnings.append(
                f"{recording.path.name} ends in a damaged entry; {recording.bytes_left_out} bytes left out."
            )
    return warnings
