"""The guide against a user who does what it says, without images and faster than real time."""

import unittest

import numpy as np

from calibration.board import BoardSpec
from calibration.geometry import rotation_from_vector, transform
from calibration.guide import TARGETS, Advice, Guide, Mood, Target
from calibration.lens import lens_guess
from calibration.planes import weakest_tilt

STEP_NS = 100_000_000


class User:
    """Holds the board; moves it, with a hand that shakes a little, where the guide's target is."""

    def __init__(self, guide: Guide, spec: BoardSpec = BoardSpec()):
        self.random = np.random.default_rng(1)
        self.guide, self.spec, self.lens = guide, spec, lens_guess((1536, 864), 68.0)
        self.time_ns = 1_000_000_000
        self.position = 0
        self.now = np.array([0.0, 0.0, 0.5, 0.42, 1.0])  # nod, turn, place, distance (of the wanted one)

    def pose(self, shake: float = 1.0) -> np.ndarray:
        """camera_from_board"""
        nod, turn, across, down, distance = self.now
        nod, turn = np.radians([nod, turn] + shake * self.random.normal(0, 0.3, 2))
        rotation = rotation_from_vector([0, turn, 0]) @ rotation_from_vector([nod, 0, 0])
        pixel = np.array([across, down]) * self.lens.image_size + shake * self.random.normal(0, 1.0, 2)
        focal, centre = self.lens.matrix[0, 0], self.lens.matrix[:2, 2]
        middle = np.append((pixel - centre) / focal, 1.0) * self.guide.distance * distance
        return transform(rotation, middle - rotation @ self.spec.centre)

    def show(self, visible: bool = True) -> Advice:
        """The next frame."""
        corners = None
        if visible:
            pose = self.pose()
            corners = self.lens.project(self.spec.corners @ pose[:3, :3].T + pose[:3, 3])
            corners += self.random.normal(0, 0.2, corners.shape)
        self.time_ns += STEP_NS
        self.position += 3
        return self.guide.see(self.time_ns, self.position, corners)

    def go_to(self, target: Target, speed: float = 0.3) -> None:
        wanted = np.array([target.nod, target.turn, *target.place, 1.0])
        self.now = self.now + speed * (wanted - self.now)


class GuideTest(unittest.TestCase):
    def setUp(self) -> None:
        self.guide = Guide(BoardSpec(), lens_guess((1536, 864), 68.0))
        self.user = User(self.guide)

    def hold(self, frames: int, **now: float) -> list[Advice]:
        for name, value in now.items():
            self.user.now[("nod", "turn", "across", "down", "distance").index(name)] = value
        return [self.user.show() for _ in range(frames)]

    def test_leads_through_all_poses(self) -> None:
        captures, poses, advice = [], [], self.user.show()
        while self.guide.targets_left:
            self.assertLess(self.user.time_ns, 200e9)
            if advice.target is not None and advice.mood is not Mood.HOLD:
                self.user.go_to(advice.target)
            advice = self.user.show()
            if advice.capture is not None:
                captures.append(advice.capture)
                poses.append(self.user.pose(shake=0))
        self.assertEqual(len(captures), len(TARGETS))
        self.assertGreater(weakest_tilt(poses)[0], 0.15)  # good for the calibration
        self.assertGreater(weakest_tilt(poses[:6])[0], 0.08)  # enough for a first one
        for before, after in zip(captures, captures[1:]):
            self.assertLess(before.last_position, after.first_position)
        self.assertGreater(captures[0].length_s, 1.0)
        self.guide.ask_for_more()
        self.assertGreater(self.guide.targets_left, 5)

    def test_asks_for_the_same_poses_again_when_there_are_no_others(self) -> None:
        self.hold(30)
        self.assertFalse(any(a.capture for a in self.hold(30)))
        for _ in range(2):
            self.guide.ask_for_more()
        self.assertGreater(self.guide.targets_left, len(TARGETS))
        self.assertEqual(sum(a.capture is not None for a in self.hold(60)), 1)

    def test_a_pose_counts_once(self) -> None:
        advice = self.hold(80)
        self.assertEqual(sum(a.capture is not None for a in advice), 1)
        self.assertIs(advice[-1].mood, Mood.MOVE)
        self.assertEqual(advice[-1].headline, "Lean the top towards the camera")
        self.assertRegex(advice[-1].detail, r"Top towards the camera, (2|3)\d degrees more")

    def test_no_hold_while_the_board_moves_or_is_too_far(self) -> None:
        for step in range(60):
            advice = self.hold(1, across=0.3 + 0.007 * step)[0]
            self.assertIsNone(advice.capture)
        advice = self.hold(40, across=0.5, distance=1.5)
        self.assertTrue(all(a.capture is None for a in advice))
        self.assertEqual(advice[-1].headline, "Come closer")
        self.assertEqual(self.hold(20, distance=0.5)[-1].headline, "Step back")

    def test_a_few_lost_frames_do_not_end_a_hold(self) -> None:
        advice = [self.user.show(visible=index % 5 != 4) for index in range(30)]
        self.assertEqual(sum(a.capture is not None for a in advice), 1)
        advice = [self.user.show(visible=False) for _ in range(30)]
        self.assertIs(advice[-1].mood, Mood.LOST)

    def test_the_directions_are_the_users(self) -> None:
        """Who faces the camera has the left hand at the right of the image."""
        self.hold(30)
        self.assertIn("Top towards", self.hold(10, nod=5)[-1].detail)
        self.hold(35, nod=30)
        self.hold(35, nod=-30)
        self.assertEqual(self.hold(10, nod=0)[-1].headline, "Push your left hand forward")
        pose = self.user.pose(shake=0)
        self.user.now[1] = 30
        right_edge = np.array([BoardSpec().columns * 0.038, 0, 0])
        turned = self.user.pose(shake=0)
        self.assertLess((turned[:3, :3] @ right_edge + turned[:3, 3])[2], (pose[:3, :3] @ right_edge + pose[:3, 3])[2])
        self.assertRegex(self.hold(8, turn=-20)[-1].detail, r"Left hand forward, [45]\d degrees more")
        self.assertIn("to your left", self.hold(8, turn=30, across=0.2)[-1].detail)

    def test_goes_on_when_a_pose_is_not_possible(self) -> None:
        self.hold(30)
        headlines = {a.headline for a in self.hold(900)}
        self.assertGreater(len(headlines), 3)

    def test_a_flickering_board_is_a_hold_too(self) -> None:
        advice = [self.user.show(visible=index % 3 == 0) for index in range(30)]
        self.assertEqual(sum(a.capture is not None for a in advice), 1)

    def test_a_board_that_goes_away_is_no_hold(self) -> None:
        advice = self.hold(15) + [self.user.show(visible=False) for _ in range(20)]
        self.assertTrue(all(a.capture is None for a in advice))

    def test_goes_on_after_a_pause_or_a_jump_back_in_time(self) -> None:
        self.hold(30)
        for jump_s in (600, -300):
            left = self.guide.targets_left
            self.user.time_ns += int(jump_s * 1e9)
            advice = self.hold(1)
            self.assertIsNot(advice[-1].mood, Mood.GOOD)
            self.assertEqual(self.guide.targets_left, left)  # nobody was stuck meanwhile
            self.user.go_to(self.guide._next(), speed=1.0)
            self.assertEqual(sum(a.capture is not None for a in self.hold(30)), 1)
            self.assertEqual(self.guide.targets_left, left - 1)

    def test_undo_asks_again(self) -> None:
        self.hold(30)
        left = self.guide.targets_left
        self.guide.undo()
        self.assertEqual(self.guide.targets_left, left + 1)
        self.assertTrue(any(a.capture for a in self.hold(40)))


if __name__ == "__main__":
    unittest.main()
