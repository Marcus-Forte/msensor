"""The live calibration over gRPC, in real time: a server that streams the synthetic rig."""

import threading
import time
import unittest
from collections.abc import Callable
from dataclasses import replace

import cv2
import numpy as np

from calibration.board import BoardSpec
from calibration.live import LiveSession, Task
from calibration.page import _CHECK, _GUIDE, _IMAGE, _SCENE, Page
from calibration.pipeline import Settings
from calibration.sensors import SensorFeed
from tests.fake_server import FakeServer
from tests.synthetic import Rig, frame_message, scan_message


class Streams:
    """The rig in front of a board that stays at each pose for a while."""

    def __init__(self, count: int = 3, hold_s: float = 2.7):
        self.rig, self.hold_s = Rig(), hold_s
        self.poses = self.rig.board_poses(count, tilt_deg=36)
        self.jpegs = [cv2.imencode(".jpg", self.rig.image(pose))[1].tobytes() for pose in self.poses]
        self.scans_of = [[self.rig.scan(pose) for _ in range(5)] for pose in self.poses]
        self.start = time.monotonic()

    @property
    def index(self) -> int:
        return int((time.monotonic() - self.start) / self.hold_s) % len(self.jpegs)

    def frames(self):
        while True:
            yield frame_message(time.time_ns(), self.jpegs[self.index], self.rig.lens.image_size)
            time.sleep(0.1)

    def scans(self):
        turn = 0
        while True:
            turn += 1
            yield scan_message(time.time_ns(), self.scans_of[self.index][turn % 5])
            time.sleep(0.05)


class LiveTest(unittest.TestCase):
    def setUp(self) -> None:
        self.changed = threading.Condition()
        self.pictures: list[np.ndarray] = []
        self.said: list[str] = []

    def serve(self, streams: Streams) -> FakeServer:
        server = FakeServer(streams.frames, streams.scans)
        self.addCleanup(server.stop)
        return server

    def session(self) -> LiveSession:
        def picture(image: np.ndarray) -> None:
            with self.changed:
                self.pictures.append(image)
                self.changed.notify_all()

        def result() -> None:
            with self.changed:
                self.changed.notify_all()

        def say(words: str) -> None:
            with self.changed:
                self.said.append(words)
                self.changed.notify_all()

        session = LiveSession(picture, result, say)
        self.addCleanup(session.close)
        return session

    def wait_for(self, condition: Callable[[], bool], timeout: float = 12) -> None:
        with self.changed:
            self.assertTrue(self.changed.wait_for(condition, timeout))

    def test_stops_goes_on_and_begins_again(self) -> None:
        streams, session = Streams(), self.session()
        address = self.serve(streams).address

        def count() -> int:
            return len(session.found.holds) if session.found else 0

        session.start(address, Settings())
        self.wait_for(lambda: session.problem.startswith("1 hold;"))
        hold = session.found.holds[0]
        self.assertGreater(hold.length_s, 1.0)
        self.assertGreater(len(hold.points), 50_000)
        self.assertEqual(cv2.imdecode(np.frombuffer(hold.jpeg, np.uint8), 0).shape, (864, 1536))
        self.wait_for(lambda: any(words.startswith("Got it. ") for words in self.said))

        session.stop()
        self.assertFalse(session.running)
        shown = len(self.pictures)
        time.sleep(0.3)
        self.assertEqual((len(self.pictures), count()), (shown, 1))
        with self.assertRaisesRegex(ValueError, "another pattern"):
            session.start(address, Settings(board=BoardSpec(columns=8)))
        # Another size is no other pattern: the holds are used with it.
        session.start(address, Settings(board=BoardSpec(square_mm=38.2)))
        self.assertIs(session.found.holds[0], hold)
        self.wait_for(lambda: session.problem.startswith("2 holds;"))

        session.undo()
        self.assertEqual(count(), 1)
        session.reset()
        self.assertTrue(session.running)
        self.assertEqual((count(), session.problem, session.calibration), (0, "", None))
        self.wait_for(lambda: count() == 1)
        session.stop()
        session.reset()
        self.assertIsNone(session.found)

    def test_checks_a_calibration_by_eye(self) -> None:
        """The points must be on the board in the picture with the right calibration, and beside it with a wrong one."""
        streams, session = Streams(count=1), self.session()
        rig = streams.rig
        session.task = Task.CHECK
        session.start(self.serve(streams).address, Settings())
        corners = rig.corners(streams.poses[0], noise_px=0.0) * 1280 / 1536
        left, top = corners.min(axis=0).astype(int)
        right, bottom = corners.max(axis=0).astype(int)

        def near_ones() -> tuple[int, int]:
            """Red points on the board and elsewhere."""
            picture = self.pictures[-1].astype(int)
            red = picture[:720, :, 0] - picture[:720, :, 2] > 60
            on_board = np.count_nonzero(red[top:bottom, left:right])
            return on_board, np.count_nonzero(red) - on_board

        wrong = rig.lidar_from_camera.copy()
        wrong[:3, 3] += (0, 0.25, 0)
        for pose, is_right in ((rig.lidar_from_camera, True), (wrong, False)):
            session.opened = rig.lens, pose
            seen = len(self.pictures) + 12  # by then there are enough scans
            self.wait_for(lambda: len(self.pictures) > seen)
            on_board, elsewhere = near_ones()
            self.assertGreater(on_board + elsewhere, 300)
            self.assertEqual(on_board > elsewhere, is_right, (on_board, elsewhere))
        self.assertEqual(self.pictures[-1].shape, (770, 1280, 3))
        self.assertIsNone(session.found)  # it takes no holds meanwhile
        session.task = Task.WAIT
        time.sleep(0.3)
        shown = len(self.pictures)
        time.sleep(0.3)
        self.assertEqual(len(self.pictures), shown)
        session.task = Task.GUIDE
        self.wait_for(lambda: session.found is not None and len(session.found.holds) == 1)

    def test_says_what_is_missing(self) -> None:
        streams = Streams(count=1)
        servers = [FakeServer(streams.frames, None), FakeServer(None, streams.scans)]
        feeds = {}
        for server in servers:
            self.addCleanup(server.stop)
        for address, problem in (
            (servers[0].address, "has no LiDAR"),
            (servers[1].address, "has no camera"),
            ("127.0.0.1:9", "No server at 127.0.0.1:9"),
        ):
            feeds[problem] = SensorFeed(address)
            self.addCleanup(feeds[problem].close)
        for problem, feed in feeds.items():
            deadline = time.monotonic() + 8
            while problem not in feed.problem and time.monotonic() < deadline:
                time.sleep(0.05)
            self.assertIn(problem, feed.problem)

    def test_on_the_page(self) -> None:
        page = Page(replace(Settings(), guess_translation=(0.05, 0.0, 0.0)), port=18083)
        self.addCleanup(page.close)
        page._speak.value = False
        page._address.value = self.serve(Streams()).address
        page.start()
        self.assertEqual((page._start.visible, page._stop.visible), (False, True))
        deadline = time.monotonic() + 15
        while "2 taken" not in page._verdict.content and time.monotonic() < deadline:
            time.sleep(0.05)
        self.assertRegex(
            page._verdict.content, r"More holds needed\s+2 taken, about \d+ to go.\s+- 2 holds; the first result"
        )
        self.assertTrue(0 < page._bar.value < 50)
        self.assertEqual(page._show.options, (_GUIDE, _CHECK, _IMAGE, _SCENE))
        self.assertTrue(page._is_live)
        page.show(_CHECK)
        self.assertTrue(page._session.task is Task.CHECK and page._scans.visible)

        # A hold can be looked at while it runs, and then the guide waits.
        page.choose_hold(1)
        self.assertEqual((page._show.value, page._session.task), (_IMAGE, Task.WAIT))
        self.assertIn("The guide waits", page._view_note.content)
        whole = page._still
        page._zoom.value = True
        self.assertEqual(page._still.shape, whole.shape)
        self.assertGreater(np.abs(page._still.astype(int) - whole).mean(), 5)
        page.show(_GUIDE)
        self.assertTrue(page._is_live and page._session.task is Task.GUIDE)
        self.assertIsNone(page._still)

        page.stop()
        self.assertEqual((page._start.visible, page._stop.visible), (True, False))
        self.assertEqual((page._show.options, page._show.value), ((_IMAGE, _SCENE), _IMAGE))
        self.assertFalse(page._download.visible)
        self.assertIn("Press Start to go on", page._verdict.content)
        self.assertIn("first guess", page._view_note.content)
        self.assertEqual(len(page._hold.options), 2)
        self.assertTrue(page._hold.value.startswith("2: "))  # still the chosen one
        page.show(_SCENE)
        self.assertIsNone(page._still)
        page._only_chosen.value = True
        self.assertEqual([board.visible for board in page._boards], [False, True])
        page.choose_hold(2)  # round to the first one
        self.assertEqual([board.visible for board in page._boards], [True, False])

        page._session.undo()  # also without the sensors
        deadline = time.monotonic() + 5
        while len(page._hold.options) != 1 and time.monotonic() < deadline:
            time.sleep(0.05)
        self.assertEqual(len(page._hold.options), 1)
        page._session.reset()
        self.assertFalse(page._views.visible)
        self.assertTrue(page._undo.disabled)
        self.assertIn("Press Start", page._verdict.content)
        self.assertFalse(page._bar.visible)


if __name__ == "__main__":
    unittest.main()
