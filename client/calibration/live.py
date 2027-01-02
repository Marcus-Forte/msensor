"""A calibration with running sensors: watches the board, takes the good holds and says what to do next."""

import logging
import shutil
import subprocess
import threading
from collections.abc import Callable
from enum import Enum

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from calibration.board import BoardDetector
from calibration.guide import Advice, Capture, Guide, Mood
from calibration.holds import Hold
from calibration.lens import Lens
from calibration.overlay import draw_points
from calibration.pipeline import (
    GOOD_PX,
    Calibration,
    CalibrationError,
    FoundHolds,
    Settings,
    calibrate,
    first_guess,
)
from calibration.sensors import Frame, SensorFeed, points_of

logger = logging.getLogger(__name__)

_PICTURE_WIDTH = 1280
_COLORS = {
    Mood.LOST: (190, 50, 40),
    Mood.MOVE: (40, 60, 90),
    Mood.HOLD: (200, 120, 0),
    Mood.GOOD: (30, 140, 60),
    Mood.DONE: (30, 140, 60),
}
_CYAN, _GREEN, _WHITE = (0, 220, 255), (60, 230, 90), (255, 255, 255)


class Task(Enum):
    """What a session does while it runs. It takes holds only while it guides."""

    GUIDE = "guide"
    CHECK = "check"  # the LiDAR's points in the live picture
    WAIT = "wait"  # no pictures


class LiveSession:
    """The holds taken between start() and stop(), as often as wanted, and their calibration, until reset().

    The callbacks come on its own threads or on the caller's.
    """

    def __init__(
        self,
        on_picture: Callable[[np.ndarray], None],  # RGB, about 10 times a second
        on_result: Callable[[], None],  # the holds, the calibration or the problem are new
        say: Callable[[str], None] = lambda _: None,
    ):
        self._on_picture, self._on_result, self._say = on_picture, on_result, say
        self.task = Task.GUIDE
        self.num_scans = 20  # that are shown then: 1 s of a Mid360
        self.opened: tuple[Lens, np.ndarray] | None = None
        """A lens and lidar_from_camera from elsewhere, to check them. A new calibration takes their place."""
        self.settings = Settings()
        self._changed = threading.Condition()  # guards all below
        self._begin()
        self._closed = False
        self._feed: SensorFeed | None = None
        self._watcher: threading.Thread | None = None
        self._calibrator = threading.Thread(target=self._calibrate, daemon=True)
        self._calibrator.start()

    def _begin(self) -> None:
        self.calibration: Calibration | None = None
        self.problem = ""  # why there is no calibration yet
        self._holds: list[Hold] = []
        self._guide: Guide | None = None  # from the first frame on
        self._image_size = (0, 0)
        self._up_to_date = True  # the calibration, with the holds

    @property
    def running(self) -> bool:
        return self._feed is not None

    @property
    def found(self) -> FoundHolds | None:
        """The holds until now; None before the first frame."""
        with self._changed:
            return FoundHolds(list(self._holds), self._image_size) if self._guide is not None else None

    @property
    def done(self) -> bool:
        """The calibration is good enough, so no more holds are taken."""
        with self._changed:
            return self._up_to_date and self.calibration is not None and not self.calibration.needs

    @property
    def holds_to_go(self) -> int:
        """How many poses the guide still wants. It may be more in the end."""
        with self._changed:
            return self._guide.targets_left if self._guide is not None else 0

    def start(self, address: str, settings: Settings) -> None:
        """Goes on with the holds there are. Throws ValueError if they do not go with the settings."""
        if self.running:
            return
        with self._changed:
            before, now = self.settings.board, settings.board
            if self._holds and (before.columns, before.rows, before.dictionary) != (
                now.columns,
                now.rows,
                now.dictionary,
            ):
                raise ValueError("The holds are of a board with another pattern. Press Reset first.")
            self.settings = settings
            if self._guide is not None:
                self._guide.use(settings.board, settings.holds)
                self._guide.interrupt()
                self._recalibrate()
        self._feed = SensorFeed(address)
        self._watcher = threading.Thread(target=self._watch, args=(self._feed,), daemon=True)
        self._watcher.start()

    def stop(self) -> None:
        """Keeps the holds, and waits for the calibration with all of them."""
        if not self.running:
            return
        self._feed.close()
        self._watcher.join(timeout=30)
        self._feed = self._watcher = None
        with self._changed:
            self._changed.wait_for(lambda: self._up_to_date, timeout=30)

    def reset(self) -> None:
        """Back to the beginning, whether it runs or not."""
        with self._changed:
            self.opened = None
            self._begin()
        self._on_result()

    def undo(self) -> None:
        """Drops the last hold."""
        with self._changed:
            if not self._holds:
                return
            self._holds.pop()
            self._guide.undo()
            self._recalibrate()

    def close(self) -> None:
        self.stop()
        with self._changed:
            self._closed = True
            self._changed.notify_all()
        self._calibrator.join(timeout=30)

    def alignment(self, image_size: tuple[int, int]) -> tuple[Lens, np.ndarray, str]:
        """The best lens and lidar_from_camera there are for images of this size, and what they are."""
        with self._changed:
            if self.opened is not None and tuple(self.opened[0].image_size) == tuple(image_size):
                return *self.opened, "the opened calibration"
            result = self.calibration
            if result is not None and tuple(result.lens.image_size) == tuple(image_size):
                return result.lens, result.lidar_from_camera, f"the calibration from {len(result.holds)} holds"
            return *first_guess(self.settings, image_size), "only the first guess under Options"

    # The sensors

    def _watch(self, feed: SensorFeed) -> None:
        detector = _Tracker(BoardDetector(self.settings.board))
        painter, position, spoken = _Painter(), 0, ""
        while not feed.closed:
            frame = feed.next_frame(position, timeout=1.0)
            problem = feed.problem
            if frame is None or problem:
                position = frame.position if frame else position
                if self.task is Task.WAIT:
                    continue
                self._on_picture(painter.paint(None, Advice(Mood.LOST, "Waiting for the sensors", problem)))
                continue
            position = frame.position
            if self.task is Task.WAIT:
                continue
            image = cv2.imdecode(np.frombuffer(frame.jpeg, np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                continue
            try:
                if self.task is Task.CHECK:
                    image, name = self._with_points(image, feed)
                    self._on_picture(caption(image, f"The LiDAR's points, with {name}"))
                    continue
                corners = detector.detect(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
                advice, outlines = self._advise(feed, frame, corners, image.shape[1::-1])
                if advice.mood is Mood.DONE:
                    self._on_picture(painter.paint(self._with_points(image, feed)[0], advice))
                else:
                    self._on_picture(painter.paint(image, advice, corners, *outlines))
            except Exception:  # one bad frame must not end the session
                logger.exception("a frame failed")
                continue
            words = _words(advice)
            if words and words != spoken:
                spoken = words
                self._say(words)

    def _with_points(self, image: np.ndarray, feed: SensorFeed) -> tuple[np.ndarray, str]:
        lens, pose, name = self.alignment(image.shape[1::-1])
        return draw_points(image, points_of(feed.last_scans(self.num_scans)), lens, pose), name

    def _advise(self, feed: SensorFeed, frame: Frame, corners: np.ndarray | None, size: tuple[int, int]):
        with self._changed:
            if self._guide is None or size != self._image_size:
                if self._holds:
                    detail = "The holds are from images of {}x{}. Press Reset to start again".format(*self._image_size)
                    return Advice(Mood.LOST, "The images have another size now", detail), (None, None)
                self._guide = Guide(self.settings.board, first_guess(self.settings, size)[0], self.settings.holds)
                self._image_size = size
            guide = self._guide
            if self.done:
                return Advice(Mood.DONE, "Done!", "Do the LiDAR's points fit the picture? Then press Stop"), (
                    None,
                    None,
                )
            advice = guide.see(frame.stamp_ns, frame.position, corners)
            if advice.capture is not None:
                self._holds.append(_hold(advice.capture, feed))
                self._recalibrate()
            elif self._up_to_date and guide.targets_left == 0:
                guide.ask_for_more()
            wanted = guide.outline(advice.target) if advice.target is not None else None
            seen = guide.board_outline(corners) if corners is not None else None
        return advice, (wanted, seen)

    # The calibration

    def _recalibrate(self) -> None:
        self._up_to_date = False
        self._changed.notify_all()

    def _calibrate(self) -> None:
        """Again after every change; the holds that come meanwhile are taken together."""
        while True:
            with self._changed:
                self._changed.wait_for(lambda: self._closed or not self._up_to_date)
                if self._closed:
                    return
                holds, size, settings = list(self._holds), self._image_size, self.settings
            result, problem = None, ""
            try:
                if holds:
                    result = calibrate(FoundHolds(holds, size), settings)
            except CalibrationError as error:
                problem = str(error)
            except Exception:
                logger.exception("calibration failed")
                problem = "An error in the program, see the terminal."
            with self._changed:
                if len(holds) > len(self._holds) or any(a is not b for a, b in zip(holds, self._holds)):
                    continue  # one of them was dropped meanwhile
                self.calibration, self.problem = result, problem
                if result is not None:
                    self.opened = None
                    if result.uncertainty.image_px < 2 * GOOD_PX:
                        self._guide.lens = result.lens
                self._up_to_date = len(holds) == len(self._holds) and settings is self.settings
                self._changed.notify_all()
            self._on_result()


def _hold(capture: Capture, feed: SensorFeed) -> Hold:
    frames, scans = feed.cut(capture.first_position, capture.last_position)
    return Hold(capture.corners, points_of(scans), frames[len(frames) // 2].jpeg, capture.length_s)


class _Tracker:
    """Looks around the board's last place first, which is much faster than in the whole image."""

    def __init__(self, detector: BoardDetector):
        self._detector = detector
        self._last: np.ndarray | None = None

    def detect(self, gray: np.ndarray) -> np.ndarray | None:
        found = None
        if self._last is not None:
            low, high = np.nanmin(self._last, axis=0), np.nanmax(self._last, axis=0)
            margin = 0.4 * (high - low).max()
            left, top = np.maximum(low - margin, 0).astype(int)
            right, bottom = (high + margin).astype(int)
            found = self._detector.detect(gray[top:bottom, left:right])
            if found is not None:
                found = found + (left, top)
        if found is None:
            found = self._detector.detect(gray)
        self._last = found
        return found


def _words(advice: Advice) -> str:
    """What to say aloud. Not the numbers, which change all the time."""
    if advice.mood is Mood.GOOD:
        return f"Got it. {advice.target.text}" if advice.target else "Got it"
    if advice.mood is Mood.HOLD:
        return "Hold still"
    if advice.mood is Mood.MOVE:
        return advice.headline
    return advice.headline if advice.mood is Mood.DONE else ""


class Speaker:
    """Speaks through the system's own program; silent on a system without one."""

    def __init__(self) -> None:
        self._program = next((path for name in ("say", "spd-say") if (path := shutil.which(name))), None)
        self._speaking: subprocess.Popen | None = None

    def say(self, words: str) -> None:
        """What is being said is cut off: it is out of date."""
        self.stop()
        if self._program is not None:
            self._speaking = subprocess.Popen([self._program, words], stderr=subprocess.DEVNULL)

    def stop(self) -> None:
        if self._speaking is not None:
            self._speaking.terminate()
            self._speaking.wait()
            self._speaking = None


class _Painter:
    """The live picture, mirrored: who holds the board sees themselves as in a mirror."""

    def __init__(self) -> None:
        self._headline = ImageFont.load_default(size=58)
        self._detail = ImageFont.load_default(size=36)

    def paint(
        self,
        image: np.ndarray | None,
        advice: Advice,
        corners: np.ndarray | None = None,
        wanted: np.ndarray | None = None,
        seen: np.ndarray | None = None,
    ) -> np.ndarray:
        """`wanted` and `seen` are the outlines of the board, px in the image. Returns RGB."""
        if image is None:
            image = np.zeros((720, _PICTURE_WIDTH, 3), np.uint8)
        width, scale = image.shape[1], _PICTURE_WIDTH / image.shape[1]
        canvas = np.ascontiguousarray(_fit(image)[:, ::-1])

        def place(points: np.ndarray) -> np.ndarray:
            return np.column_stack([width - 1 - points[:, 0], points[:, 1]]) * scale

        if wanted is not None and advice.mood is not Mood.HOLD:
            _outline(canvas, place(wanted), _CYAN, 5)
        if seen is not None:
            _outline(canvas, place(seen), _GREEN if advice.mood in (Mood.HOLD, Mood.GOOD) else _WHITE, 2)
        if corners is not None:
            for x, y in place(corners[np.isfinite(corners[:, 0])]):
                cv2.circle(canvas, (round(x), round(y)), 3, _GREEN, -1, cv2.LINE_AA)

        # The words go over the lower part, where the board is seldom asked for.
        picture = Image.fromarray(canvas)
        draw = ImageDraw.Draw(picture, "RGBA")
        top = picture.height - 150
        draw.rectangle((0, top, picture.width, picture.height), fill=(*_COLORS[advice.mood], 215))
        if advice.progress > 0:
            draw.rectangle((0, top - 22, round(picture.width * advice.progress), top), fill=(*_GREEN, 255))
        draw.text((picture.width / 2, top + 48), advice.headline, _WHITE, self._headline, anchor="mm")
        draw.text((picture.width / 2, top + 112), advice.detail, _WHITE, self._detail, anchor="mm")
        return np.asarray(picture)


def caption(image: np.ndarray, words: str) -> np.ndarray:
    """The BGR image as it is, not mirrored, with a line below. Returns RGB."""
    picture = Image.fromarray(cv2.copyMakeBorder(_fit(image), 0, 50, 0, 0, cv2.BORDER_CONSTANT))
    place = picture.width / 2, picture.height - 25
    ImageDraw.Draw(picture).text(place, words, _WHITE, ImageFont.load_default(size=28), anchor="mm")
    return np.asarray(picture)


def _fit(image: np.ndarray) -> np.ndarray:
    """In the size of the picture, as RGB."""
    height, width = image.shape[:2]
    size = _PICTURE_WIDTH, round(height * _PICTURE_WIDTH / width)
    return cv2.cvtColor(cv2.resize(image, size, interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)


def _outline(canvas: np.ndarray, points: np.ndarray, color: tuple[int, int, int], thickness: int) -> None:
    cv2.polylines(canvas, [np.rint(points).astype(np.int32)], True, color, thickness, cv2.LINE_AA)
