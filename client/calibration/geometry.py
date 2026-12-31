"""Rigid transforms as 4 x 4 matrices, named target_from_source, and mslam's angles.

Camera frame: x right, y down, z along the view. LiDAR frame: x forward, y left, z up.
"""

import cv2
import numpy as np

LOOKING_FORWARD = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
"""lidar_from_camera rotation of a camera that looks along the LiDAR's +x with +z up in the image."""


def transform(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    result = np.eye(4)
    result[:3, :3] = rotation
    result[:3, 3] = np.ravel(translation)
    return result


def inverse(pose: np.ndarray) -> np.ndarray:
    return transform(pose[:3, :3].T, -pose[:3, :3].T @ pose[:3, 3])


def apply(pose: np.ndarray, points: np.ndarray) -> np.ndarray:
    return points @ pose[:3, :3].T + pose[:3, 3]


def rotation_from_vector(vector: np.ndarray) -> np.ndarray:
    return cv2.Rodrigues(np.asarray(vector, dtype=np.float64).reshape(3, 1))[0]


def vector_from_rotation(rotation: np.ndarray) -> np.ndarray:
    return cv2.Rodrigues(rotation)[0].ravel()


def skew(vector: np.ndarray) -> np.ndarray:
    x, y, z = vector
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def lidar_from_camera(translation: np.ndarray, roll_pitch_yaw: np.ndarray) -> np.ndarray:
    """From mslam's `translation` and `rotation` (rad): R = Rx * Ry * Rz, 0 is LOOKING_FORWARD."""
    x, y, z = (rotation_from_vector(angle * axis) for angle, axis in zip(roll_pitch_yaw, np.eye(3)))
    return transform(x @ y @ z @ LOOKING_FORWARD, translation)


def roll_pitch_yaw(pose: np.ndarray) -> np.ndarray:
    """mslam's `rotation` (rad) of a lidar_from_camera: the inverse of lidar_from_camera()."""
    r = pose[:3, :3] @ LOOKING_FORWARD.T
    return np.array(
        [np.arctan2(-r[1, 2], r[2, 2]), np.arcsin(np.clip(r[0, 2], -1.0, 1.0)), np.arctan2(-r[0, 1], r[0, 0])]
    )


def pose_difference(first: np.ndarray, second: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """How `second` differs from `first`: rotation vector (rad) and translation (m), about the target's axes."""
    return vector_from_rotation(second[:3, :3] @ first[:3, :3].T), second[:3, 3] - first[:3, 3]
