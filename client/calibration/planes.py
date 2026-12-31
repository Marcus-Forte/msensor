"""Puts the LiDAR's points of the board on the plane in which the camera sees it."""

from dataclasses import dataclass

import numpy as np

from calibration.board import BoardSpec
from calibration.geometry import apply, inverse, rotation_from_vector, skew, transform

MIN_POINTS = 150
_MAX_POINTS = 20_000  # of a hold; more only cost time
_RANSAC_ROUNDS = 200
_PLANE_DISTANCE = 0.03  # m; the Mid360's noise is about 0.02
_USUAL_ERROR = 0.004  # m, of a hold that is as it should be


@dataclass(frozen=True)
class CutMargin:
    """How far around the expected board points are taken, m, and how much the plane may be turned."""

    side: float
    depth: float
    angle_deg: float


SEARCH = (
    CutMargin(0.15, 0.25, 15.0),
    CutMargin(0.06, 0.12, 8.0),
    CutMargin(0.02, 0.08, 6.0),
    CutMargin(-0.012, 0.06, 5.0),  # inside the edge, where points are smeared between the board and what is behind
    CutMargin(-0.012, 0.06, 5.0),
)


@dataclass(frozen=True)
class BoardPoints:
    """The LiDAR's points on the board in one hold."""

    points: np.ndarray  # N x 3, LiDAR frame
    moments: np.ndarray  # 4 x 4: the mean of [p; 1] [p; 1]^T, all that the distances to a plane depend on
    noise: float  # rms distance to their own best plane, m

    @staticmethod
    def of(points: np.ndarray) -> "BoardPoints":
        ones = np.column_stack([points, np.ones(len(points))]).astype(np.float64)
        centred = points - points.mean(axis=0)
        noise = np.sqrt(max(np.linalg.eigvalsh(centred.T @ centred / len(points))[0], 0.0))
        return BoardPoints(points, ones.T @ ones / len(points), float(noise))


@dataclass(frozen=True)
class PlaneError:
    offset: float  # m, along the board's normal, away from the camera
    angle_deg: float


def cut_board(
    points: np.ndarray, lidar_from_board: np.ndarray, spec: BoardSpec, margin: CutMargin, seed: int = 0
) -> BoardPoints | None:
    """The points of the plane closest to where the board should be, or None if there are too few."""
    local = apply(inverse(lidar_from_board), points) - spec.centre
    half = spec.half_size + margin.side
    near = (np.abs(local[:, :2]) <= half).all(axis=1) & (np.abs(local[:, 2]) <= margin.depth)
    candidates = local[near]
    if len(candidates) < MIN_POINTS:
        return None
    random = np.random.default_rng(seed)
    if len(candidates) > _MAX_POINTS:
        candidates = candidates[random.choice(len(candidates), _MAX_POINTS, replace=False)]

    plane = _ransac_plane(candidates, np.cos(np.radians(margin.angle_deg)), random)
    if plane is None:
        return None
    for _ in range(3):
        normal, middle = plane
        distance = (candidates - middle) @ normal
        spread = 1.4826 * np.median(np.abs(distance[np.abs(distance) < _PLANE_DISTANCE]))
        inliers = np.abs(distance) < np.clip(3 * spread, 0.01, 2 * _PLANE_DISTANCE)
        if np.count_nonzero(inliers) < MIN_POINTS:
            return None
        plane = _fit_plane(candidates[inliers])
    if abs(plane[0][2]) < np.cos(np.radians(margin.angle_deg)):
        return None
    return BoardPoints.of(apply(lidar_from_board, candidates[inliers] + spec.centre))


def _fit_plane(points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    middle = points.mean(axis=0)
    centred = points - middle
    return np.linalg.eigh(centred.T @ centred)[1][:, 0], middle


def _ransac_plane(points: np.ndarray, min_cosine: float, random: np.random.Generator):
    """The plane with the most points among those turned little enough from the board's (z = const)."""
    sample = points[random.integers(0, len(points), (_RANSAC_ROUNDS, 3))]
    normals = np.cross(sample[:, 1] - sample[:, 0], sample[:, 2] - sample[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    usable = lengths > 1e-4
    normals[usable] /= lengths[usable, None]
    usable &= np.abs(normals[:, 2]) >= min_cosine
    if not usable.any():
        return None
    normals, origins = normals[usable], sample[usable, 0]
    some = points if len(points) <= 2000 else points[random.choice(len(points), 2000, replace=False)]
    distance = np.abs(some @ normals.T - np.einsum("ij,ij->i", normals, origins))
    best = int(np.argmax(np.count_nonzero(distance < _PLANE_DISTANCE / 2, axis=0)))
    return normals[best], origins[best]


def _board_plane(camera_from_board: np.ndarray) -> tuple[np.ndarray, float]:
    """The board in the camera frame: normal * x + offset = 0. OpenCV's board has z pointing away from the camera."""
    normal = camera_from_board[:3, 2]
    return normal, -float(normal @ camera_from_board[:3, 3])


def _square_root(moments: np.ndarray) -> np.ndarray:
    """S with S^T S = moments: |S x|^2 is then the mean squared distance to the plane x."""
    values, vectors = np.linalg.eigh(moments)
    return np.sqrt(np.maximum(values, 0.0))[:, None] * vectors.T


def solve_extrinsics(
    lidar_from_camera: np.ndarray, camera_from_board: list[np.ndarray], boards: list[BoardPoints]
) -> tuple[np.ndarray, np.ndarray]:
    """The lidar_from_camera that puts the points on the planes, and the weight each hold ended with.

    Every hold counts the same, however many points it has: what remains is not noise that averages out. Holds that
    do not fit the others count less, and hardly at all if they are far off.
    """
    planes = [_board_plane(pose) for pose in camera_from_board]
    roots = [_square_root(board.moments) for board in boards]
    noise = np.array([board.noise for board in boards])
    pose, weights = inverse(lidar_from_camera), np.ones(len(boards))
    # Huber's weights find the solution from afar; Cauchy's then take the pull of the wrong holds away.
    for weigh in (_huber, _cauchy):
        for _ in range(50):
            step, excess = _step(pose, planes, roots, noise, weights)
            pose = transform(rotation_from_vector(step[:3]) @ pose[:3, :3], pose[:3, 3] + step[3:])
            before, weights = weights, weigh(excess)
            if np.linalg.norm(step) < 1e-9 and np.allclose(weights, before, atol=1e-6):
                break
    return inverse(pose), weights


def _huber(excess: np.ndarray) -> np.ndarray:
    limit = max(_USUAL_ERROR, 1.5 * float(np.median(excess)))
    return np.minimum(1.0, limit / np.maximum(excess, 1e-9))


def _cauchy(excess: np.ndarray) -> np.ndarray:
    limit = max(1.5 * _USUAL_ERROR, 3.0 * float(np.median(excess)))
    return 1.0 / (1.0 + (excess / limit) ** 2)


def _step(
    camera_from_lidar: np.ndarray, planes: list, roots: list[np.ndarray], noise: np.ndarray, weights: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """A Gauss-Newton step (turn, then shift) and how far each hold is off beyond its noise (rms, m)."""
    rotation, translation = camera_from_lidar[:3, :3], camera_from_lidar[:3, 3]
    hessian, gradient, excess = np.zeros((6, 6)), np.zeros(6), np.zeros(len(planes))
    for i, ((normal, offset), root) in enumerate(zip(planes, roots)):
        residual = root @ np.append(rotation.T @ normal, normal @ translation + offset)
        jacobian = np.zeros((4, 6))
        jacobian[:3, :3] = rotation.T @ skew(normal)
        jacobian[3, 3:] = normal
        jacobian = root @ jacobian
        hessian += weights[i] * jacobian.T @ jacobian
        gradient += weights[i] * jacobian.T @ residual
        excess[i] = np.sqrt(max(residual @ residual - noise[i] ** 2, 0.0))
    return -np.linalg.lstsq(hessian, gradient, rcond=1e-12)[0], excess


def plane_error(lidar_from_camera: np.ndarray, camera_from_board: np.ndarray, board: BoardPoints) -> PlaneError:
    """How the LiDAR's plane differs from the camera's."""
    normal, offset = _board_plane(camera_from_board)
    points = apply(inverse(lidar_from_camera), board.points)
    own_normal, middle = _fit_plane(points)
    angle = np.degrees(np.arccos(np.clip(abs(own_normal @ normal), 0.0, 1.0)))
    return PlaneError(float(normal @ middle + offset), float(angle))


def tilt_deg(camera_from_board: np.ndarray) -> float:
    """How far the board is turned from facing along the camera's view."""
    return float(np.degrees(np.arccos(np.clip(abs(camera_from_board[2, 2]), 0.0, 1.0))))


def weakest_tilt(camera_from_board: list[np.ndarray]) -> tuple[float, np.ndarray]:
    """How well the boards' normals span space: the smallest rms component (0 to 0.58) and its camera direction."""
    normals = np.array([pose[:3, 2] for pose in camera_from_board])
    values, vectors = np.linalg.eigh(normals.T @ normals / len(normals))
    return float(np.sqrt(max(values[0], 0.0))), vectors[:, 0]
