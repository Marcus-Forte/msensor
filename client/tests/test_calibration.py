"""The calibration against a rig whose calibration is known (synthetic.py)."""

import json
import math
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np
from PIL import Image

from calibration.board import BoardDetector, BoardSpec
from calibration.geometry import (
    apply,
    inverse,
    lidar_from_camera,
    pose_difference,
    roll_pitch_yaw,
    rotation_from_vector,
    transform,
)
from calibration.holds import Hold, mean_corners, motion
from calibration.lens import closest_pinhole
from calibration.output import hold_table, mslam_values, read_json, to_json, verdict
from calibration.overlay import color_points, draw_hold, draw_points
from calibration.pipeline import (
    CalibrationError,
    FoundHolds,
    Settings,
    calibrate,
    first_guess,
    image_shift,
    place_holds,
)
from calibration.planes import SEARCH, BoardPoints, cut_board, solve_extrinsics, tilt_deg
from tests.synthetic import Rig


class BoardTest(unittest.TestCase):
    def setUp(self) -> None:
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.folder = Path(temporary.name)

    def test_the_printed_page_has_the_true_size(self) -> None:
        spec, path = BoardSpec(), self.folder / "board.png"
        spec.write_page(path)
        image = Image.open(path)
        mm = 25.4 / image.info["dpi"][0]
        self.assertAlmostEqual(image.width * mm, 297, delta=0.1)
        found = BoardDetector(spec).detect(np.asarray(image.convert("L").resize((1485, 1050))))
        side = np.nanmean(np.diff(found.reshape(4, 6, 2)[:, :, 0], axis=1)) * 297 / 1485
        self.assertAlmostEqual(side, 38, delta=0.1)

    def test_the_corners_have_no_offset(self) -> None:
        rig = Rig()
        errors = [
            BoardDetector(rig.spec).detect(rig.image(pose)) - rig.corners(pose, noise_px=0.0)
            for pose in rig.board_poses(4)
        ]
        self.assertLess(np.abs(np.nanmean(np.concatenate(errors), axis=0)).max(), 0.05)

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
    def setUp(self) -> None:
        self.corners = np.random.default_rng(0).uniform(200, 600, (1, 24, 2)) + np.zeros((30, 1, 1))

    def test_a_corner_that_is_often_missing_is_left_out(self) -> None:
        self.corners[::2, 5] = np.nan
        self.corners[4, 6] = np.nan
        mean = mean_corners(self.corners)
        self.assertEqual(np.flatnonzero(np.isnan(mean[:, 0])).tolist(), [5])

    def test_a_board_that_is_seldom_seen_has_no_mean(self) -> None:
        self.corners[np.arange(30) % 3 > 0] = np.nan
        self.assertIsNotNone(mean_corners(self.corners))
        self.corners[np.arange(30) % 6 > 0] = np.nan
        self.assertIsNone(mean_corners(self.corners))

    def test_motion_ignores_one_wrong_corner(self) -> None:
        moved = self.corners[0] + (3.0, 4.0)
        moved[7] += 100
        self.assertAlmostEqual(float(motion(self.corners[:1], moved)[0]), 5.0)
        self.assertEqual(float(motion(self.corners[:1], np.full((24, 2), np.nan))[0]), np.inf)


class OverlayTest(unittest.TestCase):
    def test_the_points_of_the_board_land_on_it(self) -> None:
        rig = Rig(range_noise=0.0)
        (pose,) = rig.board_poses(1)
        points = np.concatenate([rig.scan(pose) for _ in range(10)])
        image = cv2.cvtColor(rig.image(pose), cv2.COLOR_GRAY2BGR)
        far = np.linalg.norm(points, axis=1) > 2.0
        colors = color_points(image, points, rig.lens, rig.lidar_from_camera, (1, 2, 3))
        seen = (colors != (1, 2, 3)).any(axis=1)
        self.assertGreater(np.count_nonzero(seen & ~far), 500)
        # The wall is gray (110), the board black and white.
        self.assertTrue((colors[seen & far] == 110).mean() > 0.95)
        self.assertLess((colors[seen & ~far] == 110).mean(), 0.05)
        drawn = draw_points(image, points[~far], rig.lens, rig.lidar_from_camera)
        rows, columns = np.nonzero((drawn != image).any(axis=2))
        corners = rig.corners(pose, noise_px=0.0)
        self.assertLess(abs(columns.mean() - corners[:, 0].mean()), 15)
        self.assertLess(abs(rows.mean() - corners[:, 1].mean()), 15)
        np.testing.assert_array_equal(draw_points(image, np.empty((0, 3)), rig.lens, rig.lidar_from_camera), image)

    def test_zooms_in_on_the_board(self) -> None:
        rig = Rig(range_noise=0.0)
        (pose,) = rig.board_poses(1)
        points = np.concatenate([rig.scan(pose) for _ in range(20)])
        on_board = points[np.linalg.norm(points, axis=1) < 2.0]
        jpeg = cv2.imencode(".jpg", rig.image(pose))[1].tobytes()
        corners = rig.corners(pose, noise_px=0.0)
        hold = Hold(corners, on_board, jpeg, 2.0)
        without = draw_hold(replace(hold, points=on_board[:0]), rig.lens, rig.lidar_from_camera, zoom=True)
        drawn = draw_hold(hold, rig.lens, rig.lidar_from_camera, zoom=True)
        self.assertEqual(drawn.shape, (864, 1536, 3))
        rows, columns = np.nonzero((drawn != without).any(axis=2))
        gray = cv2.cvtColor(without, cv2.COLOR_BGR2GRAY).astype(int)
        board_rows, board_columns = np.nonzero(np.abs(gray - 110) > 60)
        for drawn_at, board_at in ((rows, board_rows), (columns, board_columns)):
            # The image shows 10 mm more on each side, which are white: about 30 px here.
            before, after = drawn_at.min() - board_at.min(), board_at.max() - drawn_at.max()
            self.assertTrue(15 < before < 45 and 15 < after < 45, (before, after))

    def test_an_enlarged_lens_shows_the_same(self) -> None:
        lens, factor = Rig().lens, 2.5
        points = lens.rays(5, 4)
        # The image's edge is half a pixel before the centre of the first one.
        np.testing.assert_allclose(lens.enlarged(factor).project(points), (lens.project(points) + 0.5) * factor - 0.5)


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

    def found(self, rig: Rig, poses: list[np.ndarray]) -> FoundHolds:
        def cloud(pose: np.ndarray) -> np.ndarray:
            points = np.concatenate([rig.scan(pose) for _ in range(25)])
            return points[np.abs(points).sum(axis=1) > 0]

        holds = [Hold(rig.corners(pose), cloud(pose), b"", 2.0) for pose in poses]
        return FoundHolds(holds, rig.lens.image_size)

    def calibrate(self, rig: Rig, poses: list[np.ndarray], settings: Settings = Settings()):
        return calibrate(self.found(rig, poses), replace(settings, board=rig.spec))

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

    def test_tells_whether_more_holds_are_needed(self) -> None:
        rig = Rig(spec=BoardSpec(panel_mm=(594, 420)), range_noise=0.002)
        few = self.calibrate(rig, rig.board_poses(7, tilt_deg=38))
        self.assertIn("in 7 holds; 12 or more", few.needs[0])
        text = verdict(7, 10, few, "")
        self.assertIn("More holds needed\n\n7 taken, about 10 to go.", text)
        self.assertIn(few.needs[0], text)

        poses = rig.board_poses(16, tilt_deg=38)
        many = self.calibrate(rig, poses)
        self.assertEqual(len(many.needs), 1, many.needs)
        self.assertIn("near the corners", many.needs[0])
        for x, y in ((250, 150), (1280, 150), (250, 700), (1280, 700)):
            turned = poses[0][:3, :3]
            middle = np.append((np.array([x, y]) - rig.lens.matrix[:2, 2]) / rig.lens.matrix[[0, 1], [0, 1]], 1.0)
            poses.append(transform(turned, middle - turned @ rig.spec.centre))
        enough = self.calibrate(rig, poses)
        self.assertEqual(enough.needs, [])
        self.assertIn("Enough holds", verdict(20, 3, enough, ""))

    def test_refuses_boards_without_a_tilt(self) -> None:
        rig = Rig()
        with self.assertRaisesRegex(CalibrationError, "10 holds, but the tilts .* are missing"):
            self.calibrate(rig, rig.board_poses(10, tilt_deg=3))

    def test_names_the_missing_tilt_for_who_holds_the_board(self) -> None:
        """All the holds are turned about one axis, so the tilts about the other one are missing."""
        rig = Rig()
        for axis, words in (
            ([0, 1, 0], "Lean the top"),
            ([1, 0, 0], "Push your left hand"),
            ([1, 1, 0], "towards the camera and push your right hand"),
            ([1, -1, 0], "towards the camera and push your left hand"),
        ):
            poses = []
            for index, pose in enumerate(rig.board_poses(8, tilt_deg=0)):
                turn = rotation_from_vector(
                    np.radians(35 if index % 2 else -35) * np.array(axis) / np.linalg.norm(axis)
                )
                middle = apply(pose, rig.spec.centre)
                poses.append(transform(turn, middle - turn @ rig.spec.centre))
            with self.assertRaisesRegex(CalibrationError, words):
                self.calibrate(rig, poses)

    def test_refuses_when_the_lidar_does_not_see_the_board(self) -> None:
        rig = Rig()
        below = [transform(np.eye(3), [0, 0.35, 0]) @ pose for pose in rig.board_poses(8)]
        with self.assertRaisesRegex(CalibrationError, "LiDAR points of the board"):
            self.calibrate(rig, below)

    def test_places_holds_that_are_too_few_to_calibrate(self) -> None:
        rig = Rig()
        poses = rig.board_poses(4)
        found = self.found(rig, poses)
        with self.assertRaisesRegex(CalibrationError, "4 holds; the first result comes with 6"):
            calibrate(found, Settings(board=rig.spec))
        for lens, pose, limit in (
            (rig.lens, rig.lidar_from_camera, 0.005),
            (*first_guess(Settings(), found.image_size), 0.1),
        ):
            results = place_holds(found, rig.spec, lens, pose)
            self.assertEqual(len(results), 4)
            for result, truth in zip(results, poses):
                centres = [apply(pose, rig.spec.centre) for pose in (truth, result.camera_from_board)]
                self.assertLess(np.linalg.norm(centres[0] - centres[1]), limit)
                self.assertAlmostEqual(tilt_deg(truth), tilt_deg(result.camera_from_board), delta=100 * limit)
                self.assertIsNotNone(result.board)
        self.assertEqual(len(hold_table(results, rig.spec).splitlines()), 2 + 4)

    def test_the_closest_pinhole_of_a_lens_without_distortion_is_itself(self) -> None:
        lens = replace(Rig().lens, distortion=np.zeros(5))
        pinhole = closest_pinhole(lens)
        np.testing.assert_allclose((pinhole.fx, pinhole.fy, pinhole.cx, pinhole.cy), (1130, 1128, 775, 425), atol=1e-6)
        self.assertLess(pinhole.max_error_px, 1e-6)
        self.assertGreater(closest_pinhole(Rig().lens).max_error_px, 1.0)


class EndToEndTest(unittest.TestCase):
    def test_from_images(self) -> None:
        rig = Rig()
        poses = rig.board_poses(9, tilt_deg=38)
        holds = []
        for pose in poses:
            corners = BoardDetector(rig.spec).detect(rig.image(pose))
            holds.append(Hold(corners, np.concatenate([rig.scan(pose) for _ in range(25)]), b"", 1.4))
        result = calibrate(FoundHolds(holds, rig.lens.image_size))
        self.assertEqual(len(result.holds), 9)
        for hold, pose in zip(result.holds, poses):
            self.assertLess(np.linalg.norm((inverse(pose) @ hold.camera_from_board)[:3, 3]), 0.02)
        rotation, translation = pose_difference(rig.lidar_from_camera, result.lidar_from_camera)
        self.assertLess(np.degrees(np.linalg.norm(rotation)), 1.0)
        self.assertLess(np.linalg.norm(translation), 0.025)


if __name__ == "__main__":
    unittest.main()
