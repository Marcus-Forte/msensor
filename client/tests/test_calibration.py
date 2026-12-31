"""The calibration against a rig whose calibration is known (synthetic.py)."""

import json
import math
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
from PIL import Image

from calibration import pipeline
from calibration.board import BoardDetector, BoardSpec
from calibration.geometry import inverse, lidar_from_camera, pose_difference, roll_pitch_yaw, transform
from calibration.holds import Detections, Hold, find_holds
from calibration.lens import closest_pinhole
from calibration.output import mslam_values, read_json, to_json
from calibration.pipeline import CalibrationError, Settings, calibrate, image_shift
from calibration.planes import SEARCH, BoardPoints, cut_board, solve_extrinsics
from calibration.recording import Recording, RecordingError
from tests.synthetic import Rig, write_frame, write_scan


class Folder(unittest.TestCase):
    def setUp(self) -> None:
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.folder = Path(temporary.name)


class RecordingTest(Folder):
    def write(self, name: str = "a.pbscan") -> Path:
        path = self.folder / name
        points = np.array([[1, 2, 3], [0, 0, 0], [4, 5, 6]], np.float32)
        with open(path, "wb") as file:
            write_scan(file, 100, points)
            write_frame(file, 150, b"jpeg", (4, 2))
            write_scan(file, 200, points + 1)
        return path

    def test_reads_scans_and_frames_in_file_order(self) -> None:
        recording = Recording(self.write())
        self.assertEqual((len(recording), recording.num_frames, recording.bytes_left_out), (2, 1, 0))
        frame = recording.frame(0)
        self.assertEqual((frame.stamp_ns, frame.jpeg), (150, b"jpeg"))
        np.testing.assert_array_equal(recording.scan_points(0), [[1, 2, 3], [4, 5, 6]])  # without the miss
        self.assertEqual(recording.scans_between(0, frame.position), range(0, 1))
        self.assertEqual(recording.scans_around(frame.position, 5), range(0, 2))

    def test_a_cut_off_file_ends_before_the_damaged_entry(self) -> None:
        path = self.write()
        whole = path.read_bytes()
        path.write_bytes(whole[:-3])
        recording = Recording(path)
        self.assertEqual(len(recording), 1)
        self.assertGreater(recording.bytes_left_out, 0)
        path.write_bytes(whole + bytes(64))  # the hole of zeros a power cut leaves
        recording = Recording(path)
        self.assertEqual((len(recording), recording.bytes_left_out), (2, 64))

    def test_refuses_what_is_no_recording(self) -> None:
        path = self.folder / "b.pbscan"
        path.write_bytes(b"this is not a recording at all")
        with self.assertRaises(RecordingError):
            Recording(path)
        path.write_bytes(b"")
        self.assertEqual(len(Recording(path)), 0)


class BoardTest(Folder):
    def test_the_printed_page_has_the_true_size(self) -> None:
        spec, path = BoardSpec(), self.folder / "board.png"
        spec.write_page(path)
        image = Image.open(path)
        mm = 25.4 / image.info["dpi"][0]
        self.assertAlmostEqual(image.width * mm, 297, delta=0.1)
        found = BoardDetector(spec).detect(np.asarray(image.convert("L").resize((1485, 1050))))
        side = np.nanmean(np.diff(found.reshape(4, 6, 2)[:, :, 0], axis=1)) * 297 / 1485
        self.assertAlmostEqual(side, 38, delta=0.1)

    def test_finds_the_board_in_a_soft_image(self) -> None:
        rig = Rig()
        for pose in rig.board_poses(4, tilt_deg=35):
            pose[:3, 3] *= 1.05 / pose[2, 3]
            image = cv2.GaussianBlur(rig.image(pose), (0, 0), 1.6)
            image = np.clip(image * 0.6 + rig.random.normal(20, 3, image.shape), 0, 255).astype(np.uint8)
            found = BoardDetector(rig.spec).detect(image)
            seen = np.isfinite(found[:, 0])
            self.assertGreaterEqual(np.count_nonzero(seen), 18)
            error = np.linalg.norm(found[seen] - rig.corners(pose, noise_px=0.0)[seen], axis=1)
            self.assertLess(error.max(), 0.6)
        self.assertIsNone(BoardDetector(rig.spec).detect(rig.image(None)))

    def test_refuses_impossible_boards(self) -> None:
        for wrong in (dict(marker_mm=40), dict(columns=2), dict(dictionary="NO"), dict(panel_mm=(100, 100))):
            with self.assertRaises(ValueError, msg=wrong):
                BoardSpec(**wrong)
        with self.assertRaises(ValueError):
            BoardSpec(square_mm=60, marker_mm=40).write_page(self.folder / "too_large.pdf")


class HoldsTest(unittest.TestCase):
    """Frames at 10 Hz; the board's corners as given, one shift (px) per frame."""

    def find(self, shifts: list[float], missing: tuple[int, ...] = ()) -> list[Hold]:
        count = len(shifts)
        corners = np.random.default_rng(0).uniform(200, 600, (1, 24, 2)) + np.array(shifts)[:, None, None]
        corners[list(missing)] = np.nan
        stamps = np.arange(count) * 100_000_000
        recording = SimpleNamespace(scans_between=lambda first, last: range(first, last))
        return find_holds(recording, Detections((1536, 864), stamps, np.arange(count), corners))

    def test_finds_each_hold_and_trims_it(self) -> None:
        moving = [20.0 * i for i in range(1, 11)]
        holds = self.find([0.0] * 30 + moving + [200.0] * 30)
        self.assertEqual(len(holds), 2)
        self.assertEqual(holds[0].scans, range(3, 26))  # 0.3 s less at both ends of 0..29
        self.assertAlmostEqual(holds[1].start_s, 4.2, delta=0.11)

    def test_a_short_stop_or_a_slow_drift_is_no_hold(self) -> None:
        self.assertEqual(self.find([0.0] * 10 + [100.0 * i for i in range(1, 20)]), [])
        self.assertEqual(self.find([1.0 * i for i in range(60)]), [])

    def test_the_sway_of_a_hand_is_a_hold_at_its_mean(self) -> None:
        sway = 4.0 * np.sin(2 * np.pi * np.arange(32) / 13)  # 13 frames: twice in the 26 that are left
        still, swaying = self.find([0.0] * 32), self.find(list(sway))
        self.assertEqual(len(swaying), 1)
        np.testing.assert_allclose(swaying[0].corners, still[0].corners, atol=0.2)

    def test_a_corner_that_is_often_missing_is_left_out(self) -> None:
        count = 30
        corners = np.random.default_rng(0).uniform(200, 600, (1, 24, 2)) + np.zeros((count, 1, 1))
        corners[::2, 5] = np.nan
        corners[4, 6] = np.nan
        stamps = np.arange(count) * 100_000_000
        recording = SimpleNamespace(scans_between=lambda first, last: range(first, last))
        (hold,) = find_holds(recording, Detections((1536, 864), stamps, np.arange(count), corners))
        self.assertEqual(np.flatnonzero(np.isnan(hold.corners[:, 0])).tolist(), [5])

    def test_some_frames_without_the_board_do_not_end_a_hold(self) -> None:
        self.assertEqual(len(self.find([0.0] * 30, missing=(7, 15, 16))), 1)
        self.assertEqual(self.find([0.0] * 30, missing=tuple(range(8, 22))), [])

    def test_the_same_pose_counts_once(self) -> None:
        holds = self.find([0.0] * 20 + [90.0] * 3 + [0.5] * 30)
        self.assertEqual(len(holds), 1)
        self.assertGreater(holds[0].start_s, 2.0)  # the longer one


class GeometryTest(unittest.TestCase):
    def test_mslam_convention(self) -> None:
        # At 0 the camera's z is the LiDAR's x, its x is -y and its y is -z.
        np.testing.assert_allclose(
            lidar_from_camera(np.zeros(3), np.zeros(3))[:3, :3], [[0, 0, 1], [-1, 0, 0], [0, -1, 0]], atol=1e-12
        )
        # R = Rx * Ry * Rz, written out as in mslam's rotationToEuler().
        angles = np.array([0.3, -0.2, 0.5])
        turned = lidar_from_camera(np.zeros(3), angles)[:3, :3] @ np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])
        self.assertAlmostEqual(turned[0, 2], math.sin(-0.2))
        self.assertAlmostEqual(turned[1, 2], -math.sin(0.3) * math.cos(-0.2))
        self.assertAlmostEqual(turned[0, 1], -math.cos(-0.2) * math.sin(0.5))
        np.testing.assert_allclose(roll_pitch_yaw(lidar_from_camera(np.ones(3), angles)), angles, atol=1e-12)


class PlanesTest(unittest.TestCase):
    def setUp(self) -> None:
        self.rig = Rig()
        self.poses = self.rig.board_poses(10)

    def boards(self, rig: Rig) -> list[BoardPoints]:
        random = np.random.default_rng(3)
        boards = []
        for pose in self.poses:
            local = np.column_stack([random.uniform(-0.13, 0.13, (500, 2)), random.normal(0, rig.range_noise, 500)])
            lidar_from_board = rig.lidar_from_camera @ pose
            points = (local + rig.spec.centre) @ lidar_from_board[:3, :3].T + lidar_from_board[:3, 3]
            boards.append(BoardPoints.of(points))
        return boards

    def test_exact_without_noise(self) -> None:
        guess = lidar_from_camera(np.zeros(3), np.zeros(3))
        pose, weights = solve_extrinsics(guess, self.poses, self.boards(Rig(range_noise=0.0)))
        np.testing.assert_allclose(pose, self.rig.lidar_from_camera, atol=1e-6)
        np.testing.assert_allclose(weights, 1.0)

    def test_a_wrong_hold_counts_little(self) -> None:
        boards = self.boards(Rig(range_noise=0.0))
        boards[4] = BoardPoints.of(boards[4].points + [0.08, 0, 0])
        guess = lidar_from_camera(np.zeros(3), np.zeros(3))
        pose, weights = solve_extrinsics(guess, self.poses, boards)
        rotation, translation = pose_difference(self.rig.lidar_from_camera, pose)
        self.assertLess(np.degrees(np.linalg.norm(rotation)), 0.3)
        self.assertLess(np.linalg.norm(translation), 0.006)
        self.assertEqual(int(np.argmin(weights)), 4)
        self.assertLess(weights[4], 0.2)

    def test_cuts_the_board_and_not_the_wall(self) -> None:
        pose = self.poses[0]
        points = np.concatenate([self.rig.scan(pose) for _ in range(20)])
        # Expected 8 cm beside its place and 5 cm too near, as with a poor first guess.
        expected = transform(np.eye(3), [-0.05, 0.08, 0.0]) @ self.rig.lidar_from_camera @ pose
        board = cut_board(points, expected, self.rig.spec, SEARCH[0])
        local = (board.points - (self.rig.lidar_from_camera @ pose)[:3, 3]) @ (self.rig.lidar_from_camera @ pose)[
            :3, :3
        ]
        self.assertLess(abs(local[:, 2].mean()), 0.003)
        self.assertAlmostEqual(board.noise, self.rig.range_noise, delta=0.005)
        self.assertIsNone(cut_board(points, transform(np.eye(3), [0, 0, 2.0]) @ expected, self.rig.spec, SEARCH[0]))


class PipelineTest(unittest.TestCase):
    """From corners and points, without images."""

    def calibrate(self, rig: Rig, poses: list[np.ndarray], settings: Settings = Settings()):
        def cloud(pose: np.ndarray) -> np.ndarray:
            points = np.concatenate([rig.scan(pose) for _ in range(25)])
            return points[np.abs(points).sum(axis=1) > 0]

        clouds = [cloud(pose) for pose in poses]
        recording = SimpleNamespace(
            path=Path("synthetic.pbscan"), bytes_left_out=0, points=lambda scans: clouds[scans.start]
        )
        holds = [Hold(recording, 0, 3.0 * i, 2.0, rig.corners(p), range(i, i + 1)) for i, p in enumerate(poses)]
        found = pipeline._all_holds
        pipeline._all_holds = lambda *_: (holds, rig.lens.image_size)
        self.addCleanup(setattr, pipeline, "_all_holds", found)
        return calibrate([recording], replace(settings, board=rig.spec))

    def test_finds_the_calibration(self) -> None:
        rig = Rig(spec=BoardSpec(panel_mm=(594, 420)))
        result = self.calibrate(rig, rig.board_poses(16, tilt_deg=38), Settings(time_offset_ms=7.0))
        rotation, translation = pose_difference(rig.lidar_from_camera, result.lidar_from_camera)
        self.assertLess(np.degrees(np.linalg.norm(rotation)), 0.6)
        self.assertLess(np.linalg.norm(translation), 0.015)
        shift = image_shift((rig.lens, rig.lidar_from_camera), (result.lens, result.lidar_from_camera))
        self.assertLess(np.sqrt(np.mean(np.sum(shift**2, axis=1))), 6.0)
        self.assertEqual(mslam_values(result)["time_offset_ms"], 7.0)
        self.assertEqual(len(result.with_lidar), 16)

        text = json.dumps(to_json(result), allow_nan=False)
        lens, pose = read_json("a.json", text)
        np.testing.assert_array_equal(pose, result.lidar_from_camera)
        np.testing.assert_array_equal(lens.matrix, result.lens.matrix)
        with self.assertRaises(ValueError):
            read_json("a.json", "{}")

    def test_refuses_boards_without_a_tilt(self) -> None:
        rig = Rig()
        with self.assertRaisesRegex(CalibrationError, "hardly tilted"):
            self.calibrate(rig, rig.board_poses(10, tilt_deg=3))

    def test_refuses_when_the_lidar_does_not_see_the_board(self) -> None:
        rig = Rig()
        below = [transform(np.eye(3), [0, 0.35, 0]) @ pose for pose in rig.board_poses(8)]
        with self.assertRaisesRegex(CalibrationError, "LiDAR points of the board"):
            self.calibrate(rig, below)

    def test_the_closest_pinhole_of_a_lens_without_distortion_is_itself(self) -> None:
        lens = replace(Rig().lens, distortion=np.zeros(5))
        pinhole = closest_pinhole(lens)
        np.testing.assert_allclose((pinhole.fx, pinhole.fy, pinhole.cx, pinhole.cy), (1130, 1128, 775, 425), atol=1e-6)
        self.assertLess(pinhole.max_error_px, 1e-6)
        self.assertGreater(closest_pinhole(Rig().lens).max_error_px, 1.0)


class EndToEndTest(Folder):
    def test_from_a_recording(self) -> None:
        rig = Rig()
        poses = rig.board_poses(9, tilt_deg=38)
        path = self.folder / "rig.pbscan"
        rig.write_recording(path, poses, hold_s=1.8, pause_s=0.3)
        steps = set()
        result = calibrate([Recording(path)], progress=lambda step, _: steps.add(step))
        self.assertEqual(len(result.holds), 9)
        for hold, pose in zip(result.holds, poses):
            self.assertLess(np.linalg.norm((inverse(pose) @ hold.camera_from_board)[:3, 3]), 0.02)
        rotation, translation = pose_difference(rig.lidar_from_camera, result.lidar_from_camera)
        self.assertLess(np.degrees(np.linalg.norm(rotation)), 1.0)
        self.assertLess(np.linalg.norm(translation), 0.025)
        self.assertGreater(len(steps), 3)

    def test_says_when_there_is_no_board(self) -> None:
        rig, path = Rig(), self.folder / "empty.pbscan"
        rig.write_recording(path, [], 0, 0)
        with self.assertRaisesRegex(RecordingError, "no camera frames"):
            calibrate([Recording(path)])
        with open(path, "wb") as file:
            jpeg = cv2.imencode(".jpg", rig.image(None))[1].tobytes()
            for index in range(5):
                write_scan(file, index * 100, rig.scan(None, 100))
                write_frame(file, index * 100 + 50, jpeg, rig.lens.image_size)
        with self.assertRaisesRegex(CalibrationError, "none of the 5 images"):
            calibrate([Recording(path)])


if __name__ == "__main__":
    unittest.main()
