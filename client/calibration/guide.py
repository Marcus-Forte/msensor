"""Leads the user from one board pose to the next, and tells when a hold is good. No sensors and no drawing here."""

from collections import deque
from dataclasses import dataclass, replace
from enum import Enum

import numpy as np

from calibration.board import BoardSpec
from calibration.geometry import apply, rotation_from_vector, transform
from calibration.holds import MAX_FRAME_GAP_NS, HoldSettings, mean_corners, motion
from calibration.lens import Lens

HOLD_S = 2.0
"""How long the board must be still. Its ends are left out of the hold, see HoldSettings."""
_BOARD_WIDTH = 0.2  # of the image, that the pattern should take up
_FAR, _NEAR = 1.3, 0.65  # times the distance at which it does
_TILT_DEG = 30.0
_TILT_TOLERANCE_DEG = 13.0
_PLACE_TOLERANCE = 0.1  # of the image's width
_NEW_TILT_DEG = 10.0  # a pose is a new one from here,
_NEW_PLACE = 0.1  # or from here, of the image's width
_LOST_S = 0.7
_PAUSE_S = 5.0  # without a frame
_PRAISE_S = 1.8
_GIVE_UP_S = 25.0  # on a target, for now
_MAX_TRIES = 2


@dataclass(frozen=True)
class Target:
    """A pose to ask for. The words are for somebody who holds the board and faces the camera."""

    nod: float = 0.0  # deg; positive: the top edge is nearer to the camera
    turn: float = 0.0  # deg; positive: the edge at the right of the image, at the user's left hand, is nearer
    place: tuple[float, float] = (0.5, 0.42)  # of the board's middle, in widths and heights of the image
    tries: int = 0

    @property
    def text(self) -> str:
        parts = []
        if self.nod:
            parts.append(f"lean the top {'towards' if self.nod > 0 else 'away from'} the camera")
        if self.turn:
            parts.append(f"push your {'left' if self.turn > 0 else 'right'} hand forward")
        words = " and ".join(parts) or "hold the board upright, facing the camera"
        # The image is not mirrored here: its left is at the user's right.
        sides = [
            side
            for side, wanted in (
                ("up", self.place[1] < 0.3),
                ("down", self.place[1] > 0.6),
                ("to your right", self.place[0] < 0.4),
                ("to your left", self.place[0] > 0.6),
            )
            if wanted
        ]
        return (words + (", " + " and ".join(sides) if sides else "")).capitalize()


_LEFT, _MIDDLE, _RIGHT = (0.3, 0.42), (0.5, 0.42), (0.7, 0.42)
_T, _D = _TILT_DEG, _TILT_DEG / 2**0.5
TARGETS = (
    # First the four tilts: with them there is a first calibration after six holds.
    Target(),
    Target(nod=_T),
    Target(nod=-_T),
    Target(turn=_T),
    Target(turn=-_T),
    Target(nod=_D, turn=_D),
    Target(nod=-_D, turn=-_D),
    Target(nod=_T, place=_LEFT),
    Target(nod=-_T, place=_RIGHT),
    Target(turn=_T, place=_RIGHT),
    Target(turn=-_T, place=_LEFT),
    Target(nod=-_D, turn=_D, place=_LEFT),
    Target(nod=_D, turn=-_D, place=_RIGHT),
    # For the lens. The LiDAR sees little below its horizon.
    Target(place=(0.2, 0.2)),
    Target(place=(0.8, 0.2)),
    Target(place=(0.2, 0.75)),
    Target(place=(0.8, 0.75)),
)
_MORE = (
    Target(nod=_T, place=_RIGHT),
    Target(nod=-_T, place=_LEFT),
    Target(turn=_T, place=_LEFT),
    Target(turn=-_T, place=_RIGHT),
    Target(nod=_D, turn=_D, place=_LEFT),
    Target(nod=-_D, turn=-_D, place=_RIGHT),
    Target(nod=-_D, turn=_D, place=_RIGHT),
    Target(nod=_D, turn=-_D, place=_LEFT),
    Target(nod=_D, turn=_D, place=_RIGHT),
    Target(nod=-_D, turn=-_D, place=_LEFT),
)
"""If the result is still uncertain after TARGETS: the same tilts where they have not been yet."""


class Mood(Enum):
    LOST = "lost"  # nothing to work with
    MOVE = "move"
    HOLD = "hold"
    GOOD = "good"
    DONE = "done"


@dataclass(frozen=True)
class Capture:
    """A good hold, as places in what was seen."""

    corners: np.ndarray  # the mean, as in Hold
    first_position: int
    last_position: int
    length_s: float


@dataclass(frozen=True)
class Advice:
    mood: Mood
    headline: str
    detail: str = ""
    progress: float = 0.0  # of the hold
    target: Target | None = None
    capture: Capture | None = None


@dataclass(frozen=True)
class _Pose:
    """How the board is held, in the terms of a Target."""

    nod: float
    turn: float
    place: np.ndarray
    distance: float
    normal: np.ndarray


@dataclass(frozen=True)
class _Seen:
    stamp_ns: int
    position: int
    corners: np.ndarray  # all NaN without the board


class Guide:
    """Give it every frame in turn; it answers with what to do."""

    def __init__(self, spec: BoardSpec, lens: Lens, settings: HoldSettings = HoldSettings()):
        self.lens = lens  # replace it when a better one is known
        self.use(spec, settings)
        self._targets = deque(TARGETS)
        self._more = deque(_MORE)
        self._captured: list[_Pose] = []
        self._round = 0  # where in them the poses begin that need not be asked for again
        self._ticked: list[Target | None] = []  # by each of them
        self._window: list[_Seen] = []  # the frames in which the board has been still until now
        self._poses: deque[_Pose] = deque(maxlen=5)
        self._last_ns: int | None = None  # of the last frame; None: the next one does not follow it
        self._board_ns = self._target_ns = self._praise_ns = 0  # when seen last, asked for, over

    def use(self, spec: BoardSpec, settings: HoldSettings) -> None:
        """Keeps the holds, so the pattern must stay the same; its size may change."""
        self._spec, self._settings = spec, settings

    def interrupt(self) -> None:
        """Call it before the first frame after a pause."""
        self._last_ns = None

    @property
    def distance(self) -> float:
        """How far away the board should be, m."""
        width = self._spec.columns * self._spec.square_mm / 1000
        return float(self.lens.matrix[0, 0] * width / (_BOARD_WIDTH * self.lens.image_size[0]))

    @property
    def targets_left(self) -> int:
        return len(self._targets)

    def ask_for_more(self) -> None:
        """Goes on after the last target: with other poses, and after them with all of them again."""
        if not self._more:
            self._more = deque(TARGETS + _MORE)
            self._round = len(self._captured)
        self._targets, self._more = self._more, deque()

    def undo(self) -> None:
        """Forgets the last hold and asks for it again."""
        if self._captured:
            self._captured.pop()
            target = self._ticked.pop()
            if target is not None:
                self._targets.appendleft(target)
            self._window.clear()

    def outline(self, target: Target) -> np.ndarray:
        """Where the board's edge should be in the image (4 x 2, px)."""
        rotation = rotation_from_vector([0, np.radians(target.turn), 0]) @ rotation_from_vector(
            [np.radians(target.nod), 0, 0]
        )
        pixel = np.array(target.place) * self.lens.image_size
        focal, centre = self.lens.matrix[[0, 1], [0, 1]], self.lens.matrix[:2, 2]
        middle = np.append((pixel - centre) / focal, 1.0) * self.distance
        pose = transform(rotation, middle - rotation @ self._spec.centre)
        return self.lens.project(apply(pose, self._edge()))

    def board_outline(self, corners: np.ndarray) -> np.ndarray:
        """The same of a board that was found."""
        return self.lens.project(apply(self.lens.board_pose(corners, self._spec.corners)[0], self._edge()))

    def _edge(self) -> np.ndarray:
        half = np.array([self._spec.columns, self._spec.rows]) * self._spec.square_mm / 2000
        return np.column_stack([np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * half, np.zeros(4)]) + self._spec.centre

    def see(self, stamp_ns: int, position: int, corners: np.ndarray | None) -> Advice:
        """`corners` as BoardDetector.detect() gives them; `position` as in Frame."""
        if self._last_ns is None or not 0 <= stamp_ns - self._last_ns <= _PAUSE_S * 1e9:
            # After a pause, or a recording that is played again.
            self._window.clear()
            self._poses.clear()
            self._target_ns, self._praise_ns = stamp_ns, 0
        self._last_ns = stamp_ns
        self._follow(stamp_ns, position, corners)
        if corners is not None:
            self._board_ns = stamp_ns
            self._poses.append(self._pose(corners))
        if stamp_ns < self._praise_ns:
            return self._praise()
        if not self._targets:
            return Advice(Mood.MOVE, "Wait ...", "Checking the result")
        if not self._poses or stamp_ns - self._board_ns > _LOST_S * 1e9:
            self._poses.clear()
            detail = f"Show the whole pattern, {self.distance:.1f} m from the camera, with light on it"
            return self._skip_if_stuck(
                stamp_ns, Advice(Mood.LOST, "I can't see the board", detail, target=self._next())
            )

        pose = self._steady_pose()
        still_s = (self._board_ns - self._window[0].stamp_ns) / 1e9 if self._window else 0.0
        # Another pose than the one asked for is taken as well, but first the words must have time to be read.
        pause_s = 0.3 if self._fits(pose, self._targets[0]) else 1.0
        if self._is_new(pose) and still_s > pause_s and _NEAR < pose.distance / self.distance < _FAR:
            if still_s >= HOLD_S and corners is not None:  # without the board it may be on its way already
                capture = self._capture()
                if capture is not None:
                    self._tick(pose, stamp_ns)
                    return replace(self._praise(), capture=capture)
            return Advice(Mood.HOLD, "Hold still", "", min(still_s / HOLD_S, 1.0), self._next())
        return self._skip_if_stuck(stamp_ns, self._correction(pose))

    # What the board does

    def _follow(self, stamp_ns: int, position: int, corners: np.ndarray | None) -> None:
        """Keeps the window such that no two of its frames differ by more than a hold may."""
        with_board = [seen for seen in self._window if np.isfinite(seen.corners[:, 0]).any()]
        if with_board and not 0 <= stamp_ns - with_board[-1].stamp_ns <= MAX_FRAME_GAP_NS:
            self._window, with_board = [], []
        if corners is None:
            if self._window:
                self._window.append(_Seen(stamp_ns, position, np.full((self._spec.num_corners, 2), np.nan)))
            return
        if with_board:
            moved = motion(np.array([seen.corners for seen in with_board]), corners) > self._settings.max_motion_px
            if moved.any():
                last = with_board[int(np.flatnonzero(moved)[-1])].stamp_ns
                self._window = [seen for seen in self._window if seen.stamp_ns > last]
                while self._window and not np.isfinite(self._window[0].corners[:, 0]).any():
                    self._window.pop(0)
        self._window.append(_Seen(stamp_ns, position, corners))

    def _capture(self) -> Capture | None:
        trim_ns = self._settings.trim_s * 1e9
        begin, end = self._window[0].stamp_ns + trim_ns, self._window[-1].stamp_ns - trim_ns
        kept = [seen for seen in self._window if begin <= seen.stamp_ns <= end]
        if len(kept) < 3:
            return None
        mean = mean_corners(np.array([seen.corners for seen in kept]))
        if mean is None:
            return None
        return Capture(mean, kept[0].position, kept[-1].position, (kept[-1].stamp_ns - kept[0].stamp_ns) / 1e9)

    def _pose(self, corners: np.ndarray) -> _Pose:
        pose, _ = self.lens.board_pose(corners, self._spec.corners)
        normal = pose[:3, 2] if pose[2, 2] > 0 else -pose[:3, 2]
        middle = apply(pose, self._spec.centre)
        return _Pose(
            nod=float(np.degrees(np.arcsin(np.clip(-normal[1], -1, 1)))),
            turn=float(np.degrees(np.arcsin(np.clip(normal[0], -1, 1)))),
            place=self.lens.project(middle[None])[0] / self.lens.image_size,
            distance=float(np.linalg.norm(middle)),
            normal=normal,
        )

    def _steady_pose(self) -> _Pose:
        """The median of the last ones: a single small board gives a jumpy tilt."""
        normal = np.median([pose.normal for pose in self._poses], axis=0)
        return _Pose(
            nod=float(np.median([pose.nod for pose in self._poses])),
            turn=float(np.median([pose.turn for pose in self._poses])),
            place=np.median([pose.place for pose in self._poses], axis=0),
            distance=float(np.median([pose.distance for pose in self._poses])),
            normal=normal / np.linalg.norm(normal),
        )

    # What it should do

    def _next(self) -> Target | None:
        return self._targets[0] if self._targets else None

    def _praise(self) -> Advice:
        count, target = len(self._captured), self._next()
        detail = f"Next: {target.text[0].lower()}{target.text[1:]}" if target is not None else ""
        return Advice(Mood.GOOD, f"Got it! {count} of about {count + len(self._targets)}", detail, target=target)

    def _is_new(self, pose: _Pose) -> bool:
        return all(
            np.degrees(np.arccos(np.clip(pose.normal @ other.normal, -1, 1))) > _NEW_TILT_DEG
            or self._apart(pose.place, other.place) > _NEW_PLACE
            for other in self._captured[self._round :]
        )

    def _apart(self, first: np.ndarray, second: np.ndarray) -> float:
        width, height = self.lens.image_size
        return float(np.hypot(first[0] - second[0], (first[1] - second[1]) * height / width))

    def _fits(self, pose: _Pose, target: Target) -> bool:
        return (
            abs(pose.nod - target.nod) < _TILT_TOLERANCE_DEG
            and abs(pose.turn - target.turn) < _TILT_TOLERANCE_DEG
            and self._apart(pose.place, np.array(target.place)) < _PLACE_TOLERANCE
        )

    def _tick(self, pose: _Pose, stamp_ns: int) -> None:
        """Any new pose is worth a hold, but only one that was asked for ends the asking."""
        target = next((target for target in self._targets if self._fits(pose, target)), None)
        if target is not None:
            self._targets.remove(target)
        self._captured.append(pose)
        self._ticked.append(target)
        self._window.clear()
        self._praise_ns = stamp_ns + int(_PRAISE_S * 1e9)
        self._target_ns = self._praise_ns

    def _skip_if_stuck(self, stamp_ns: int, advice: Advice) -> Advice:
        """Something may be in the way of a target: it comes again at the end, and then no more."""
        if stamp_ns - self._target_ns > _GIVE_UP_S * 1e9 and advice.mood is not Mood.LOST:
            target = self._targets.popleft()
            if target.tries + 1 < _MAX_TRIES:
                self._targets.append(replace(target, tries=target.tries + 1))
            self._target_ns = stamp_ns
        return advice

    def _correction(self, pose: _Pose) -> Advice:
        """The one thing that is most wrong."""
        target = self._targets[0]
        if pose.distance > _FAR * self.distance:
            detail = f"{pose.distance:.1f} m away, {self.distance:.1f} m is good"
            return Advice(Mood.MOVE, "Come closer", detail, target=target)
        if pose.distance < _NEAR * self.distance:
            detail = f"{pose.distance:.1f} m away, {self.distance:.1f} m is good"
            return Advice(Mood.MOVE, "Step back", detail, target=target)

        nod, turn = target.nod - pose.nod, target.turn - pose.turn
        across, down = np.array(target.place) - pose.place
        height = self.lens.image_size[1] / self.lens.image_size[0]
        wrong = [
            (
                abs(nod) / _TILT_TOLERANCE_DEG,
                f"Top {'towards' if nod > 0 else 'away from'} the camera, {abs(nod):.0f} degrees more",
            ),
            (
                abs(turn) / _TILT_TOLERANCE_DEG,
                f"{'Left' if turn > 0 else 'Right'} hand forward, {abs(turn):.0f} degrees more",
            ),
            (abs(across) / _PLACE_TOLERANCE, f"Move to your {'left' if across > 0 else 'right'}"),
            (abs(down) * height / _PLACE_TOLERANCE, f"Move {'down' if down > 0 else 'up'}"),
        ]
        amount, detail = max(wrong)
        if amount < 1:
            detail = "Like this. Hold still" if self._is_new(pose) else "A bit more"
        return Advice(Mood.MOVE, target.text, detail, target=target)
