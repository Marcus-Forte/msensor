"""The browser page: leads a live calibration, and shows the result."""

import json
import tempfile
import threading
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import viser
import viser.transforms as vtf

from calibration.board import BoardSpec
from calibration.geometry import apply
from calibration.holds import HoldSettings
from calibration.lens import Lens
from calibration.live import LiveSession, Speaker, Task, caption
from calibration.output import hold_table, mslam_block, read_json, summary, to_json, verdict
from calibration.overlay import color_points, draw_hold
from calibration.pipeline import FoundHolds, HoldResult, Settings, place_holds
from calibration.planes import tilt_deg

# What the largest place on the page shows.
_GUIDE, _CHECK = "Guide me", "Live: image + LiDAR points"
_IMAGE, _SCENE = "Hold: image + LiDAR points", "Hold: 3D"
_MAX_CLOUD = 60_000
_CLOUD_RANGE = 4.0  # m
_BLUE, _ORANGE, _GRAY = (30, 90, 220), (230, 90, 20), (150, 150, 150)


@dataclass(frozen=True)
class _View:
    """What the scene is drawn with."""

    lens: Lens
    lidar_from_camera: np.ndarray
    board: BoardSpec
    holds: list[HoldResult]
    source: str  # of lens and pose


class Page:
    def __init__(self, settings: Settings, port: int, address: str = "localhost:50051"):
        # Only for this computer: whoever sees the page sees the camera.
        self.server = viser.ViserServer(host="127.0.0.1", port=port, label="Camera-LiDAR calibration", verbose=False)
        self.server.gui.configure_theme(control_layout="fixed", control_width="large", show_share_button=False)
        self.server.scene.set_up_direction("+z")
        self.server.initial_camera.position = (-0.7, 0.9, 0.7)
        self.server.initial_camera.look_at = (0.6, 0.0, 0.1)
        self._updating = threading.RLock()  # the page: the callbacks come on several threads
        self._shown, self._chosen = _GUIDE, 0  # the hold as its index
        self._painting = threading.Lock()  # guards these three
        self._is_live = False
        self._still: np.ndarray | None = None  # a picture that stays
        self._aspects: dict[int, float] = {}  # of the clients' scenes, for which it was painted
        self._view: _View | None = None
        self._boards: list[viser.FrameHandle] = []  # of the view's holds, in the scene
        self._speaker = Speaker()
        self._session = LiveSession(self._show_picture, self._update, self._say_if_wanted)

        self._add_settings(settings)
        self._add_live(address)
        self._add_result()
        self._add_view()
        self.server.on_client_connect(self._welcome)
        self._update()

    def run(self) -> None:
        print(f"Open http://localhost:{self.server.get_port()} (Ctrl-C stops)")
        self.server.sleep_forever()

    def close(self) -> None:
        self._session.close()
        self._speaker.stop()
        self.server.stop()

    # Controls

    def _add_live(self, address: str) -> None:
        gui = self.server.gui
        with gui.add_folder("2. Live"):
            self._address = gui.add_text(
                "Server", address, hint="host:port of a sensor_publisher or playback_publisher"
            )
            self._speak = gui.add_checkbox("Speak", initial_value=True, hint="Says aloud what to do")
            self._start = gui.add_button("Start", color="blue")
            self._stop = gui.add_button("Stop", color="blue", hint="Shows the holds; Start goes on with them")
            self._undo = gui.add_button("Drop the last hold", color="gray")
            self._reset = gui.add_button("Reset", color="red", hint="Drops all holds and begins again")
        self._start.on_click(lambda _: self.start())
        self._stop.on_click(lambda _: self.stop())
        self._undo.on_click(lambda _: self._session.undo())
        self._reset.on_click(lambda _: self._session.reset())
        self._speak.on_update(lambda _: self._speaker.stop())

    def _add_settings(self, settings: Settings) -> None:
        gui, board = self.server.gui, settings.board
        panel = board.panel_mm or (0.0, 0.0)
        self._dictionary = board.dictionary
        with gui.add_folder("1. Board, as printed"):
            self._squares = gui.add_vector2("Squares", (board.columns, board.rows), min=(3, 3), step=1)
            self._square = gui.add_number("Square, mm", board.square_mm, min=1.0, step=0.1)
            self._marker = gui.add_number("Marker, mm", board.marker_mm, min=1.0, step=0.1)
            self._panel = gui.add_vector2(
                "Panel, mm",
                panel,
                min=(0.0, 0.0),
                step=1.0,
                hint="The flat panel the sheet is in the middle of; 0 = none",
            )
            gui.add_button("Download the board (A4 PDF)").on_click(self._send_board)
        with gui.add_folder("Options", expand_by_default=False):
            self._position = gui.add_vector3(
                "Camera at, m", settings.guess_translation, step=0.01, hint="First guess, in the LiDAR frame"
            )
            self._angles = gui.add_vector3(
                "Turned, deg", settings.guess_rotation_deg, step=0.5, hint="Roll, pitch, yaw; 0 looks along LiDAR +x"
            )
            self._field_of_view = gui.add_number(
                "Field of view, deg",
                settings.guess_field_of_view_deg,
                min=10.0,
                max=150.0,
                step=1.0,
                hint="Horizontal; only to show holds that do not give a calibration",
            )
            self._motion = gui.add_number("Motion in a hold, px", settings.holds.max_motion_px, min=0.5, step=0.5)
            self._time_offset = gui.add_number(
                "Time offset, ms", settings.time_offset_ms, step=0.1, hint="Not estimated: only passed on to mslam"
            )

    def _add_result(self) -> None:
        gui = self.server.gui
        with gui.add_folder("3. Result"):
            self._bar = gui.add_progress_bar(0.0, visible=False)
            self._verdict = gui.add_markdown("")
            self._download = gui.add_button("Download camera_calibration.json", visible=False)
            self._details = gui.add_folder("Details, and the block for mslam", expand_by_default=False, visible=False)
            with self._details:
                self._status = gui.add_markdown("")
            self._open = gui.add_upload_button(
                "Open a calibration (.json)", mime_type="application/json", hint="To check it by eye"
            )
            self._opened_note = gui.add_markdown("")
        self._download.on_click(self._send_result)
        self._open.on_upload(lambda _: self._open_result())

    def _add_view(self) -> None:
        gui = self.server.gui
        self._views = gui.add_folder("4. View", visible=False)
        with self._views:
            self._show = gui.add_dropdown("Show", (_GUIDE,), hint="New holds are taken only while it guides")
            self._scans = gui.add_slider(
                "Scans", min=1, max=100, step=1, initial_value=20, hint="Use few while something moves"
            )
            self._hold = gui.add_dropdown("Hold", ("-",))
            self._step = gui.add_button_group(" ", ("Previous", "Next"))
            self._zoom = gui.add_checkbox("Zoom in on the board", initial_value=False)
            self._only_chosen = gui.add_checkbox("Only this hold", initial_value=False)
            self._view_note = gui.add_markdown("")
            self._table = gui.add_markdown("")
        self._show.on_update(lambda event: self.show(self._show.value) if event.client else None)
        self._scans.on_update(lambda _: setattr(self._session, "num_scans", int(self._scans.value)))
        self._hold.on_update(
            lambda event: self.choose_hold(self._hold.options.index(self._hold.value)) if event.client else None
        )
        self._step.on_click(lambda _: self.choose_hold(self._chosen + (1 if self._step.value == "Next" else -1)))
        self._zoom.on_update(lambda _: self._draw())
        self._only_chosen.on_update(lambda _: self._hide_others())

    def _settings(self) -> Settings:
        panel = self._panel.value if min(self._panel.value) > 0 else None
        columns, rows = (round(value) for value in self._squares.value)
        return Settings(
            board=BoardSpec(columns, rows, self._square.value, self._marker.value, self._dictionary, panel),
            holds=HoldSettings(max_motion_px=self._motion.value),
            guess_translation=self._position.value,
            guess_rotation_deg=self._angles.value,
            guess_field_of_view_deg=self._field_of_view.value,
            time_offset_ms=self._time_offset.value,
        )

    # The session

    def start(self) -> None:
        self._start.disabled = True  # a second click must not start it twice
        try:
            self._session.start(self._address.value, self._settings())
        except ValueError as error:
            self._verdict.content = f"**Not started.** {error}"
            self._start.disabled = False
            return
        self._shown = _GUIDE
        self._update()

    def stop(self) -> None:
        self._stop.disabled = True
        self._speaker.stop()
        self._session.stop()
        self._update()

    def _update(self) -> None:
        """Brings the page in line with the session."""
        with self._updating:
            session = self._session
            running, found, result = session.running, session.found, session.calibration
            has_holds = found is not None and bool(found.holds)
            self._start.visible, self._stop.visible = not running, running
            self._start.disabled = self._stop.disabled = False
            self._undo.disabled = not has_holds
            self._download.visible = self._details.visible = result is not None
            self._opened_note.content = self._describe_opened(found)
            self._bar.visible = has_holds
            self._verdict.content = "" if running else "Press Start, and hold the board to the camera."
            if has_holds:
                count, to_go = len(found.holds), session.holds_to_go
                is_enough = result is not None and not result.needs
                self._bar.value = 100.0 if is_enough else min(100 * count / (count + to_go), 95.0)
                self._bar.color = "green" if is_enough else "orange"
                self._verdict.content = verdict(count, to_go, result, session.problem)
                if not running and not is_enough:
                    self._verdict.content += "\n\nPress Start to go on."
            if result is not None:
                self._status.content = f"**For mslam.jsonc**\n\n```\n{mslam_block(result)}\n```\n\n{summary(result)}"

            self._view = self._view_of(found if has_holds else None)
            shows = (_GUIDE, _CHECK) * running + (_IMAGE, _SCENE) * has_holds
            self._views.visible = bool(shows)
            if shows:
                if self._shown not in shows:
                    self._shown = shows[0]
                self._show.options = shows
                self._show.value = self._shown
            for control in (self._hold, self._step, self._table):
                control.visible = has_holds
            if has_holds:
                self._chosen = min(self._chosen, count - 1)
                self._hold.options = tuple(
                    f"{index + 1}: {np.linalg.norm(apply(hold.camera_from_board, self._view.board.centre)):.2f} m away, "
                    f"tilted by {tilt_deg(hold.camera_from_board):.0f} deg"
                    for index, hold in enumerate(self._view.holds)
                )
                self._table.content = hold_table(self._view.holds, self._view.board)
            self._draw()

    def _view_of(self, found: FoundHolds | None) -> _View | None:
        session = self._session
        if found is None:
            if session.opened is None:
                return None
            return _View(*session.opened, session.settings.board, [], "the opened calibration")
        lens, pose, name = session.alignment(found.image_size)
        result = session.calibration
        if result is not None and pose is result.lidar_from_camera:
            return _View(lens, pose, result.settings.board, result.holds, name)
        board = session.settings.board
        return _View(lens, pose, board, place_holds(found, board, lens, pose), name)

    def _describe_opened(self, found: FoundHolds | None) -> str:
        if self._session.opened is None:
            return ""
        width, height = self._session.opened[0].image_size
        if found is not None and tuple(found.image_size) != (width, height):
            return f"**Not used:** the opened calibration is for images of {width}x{height}."
        return "Opened: it is shown until there is a new result."

    # The view

    def show(self, what: str) -> None:
        with self._updating:
            self._shown = self._show.value = what
            self._draw()

    def choose_hold(self, index: int) -> None:
        """Shows it, in place of the live picture too."""
        with self._updating:
            if self._view is None or not self._view.holds:
                return
            self._chosen = index % len(self._view.holds)
            if self._shown == _SCENE:
                self._hold.value = self._hold.options[self._chosen]
                self._show_hold()
            else:
                self.show(_IMAGE)

    def _draw(self) -> None:
        """What is chosen under "Show"."""
        with self._updating:
            view, shown, running = self._view, self._shown, self._session.running
            has_holds = view is not None and bool(view.holds)
            is_live = running and shown in (_GUIDE, _CHECK)
            self._session.task = {_GUIDE: Task.GUIDE, _CHECK: Task.CHECK}.get(shown, Task.WAIT)
            self._scans.visible = is_live and shown == _CHECK
            self._zoom.visible = has_holds and shown == _IMAGE
            self._only_chosen.visible = has_holds and shown == _SCENE
            waits = "The guide waits: choose it under Show to go on. " if running and not is_live else ""
            colors = {
                _CHECK: "Red points are near, blue ones far.",
                _IMAGE: f"Shown with {view.source if view else ''}. Red points are near, blue ones far.",
                _SCENE: f"Shown with {view.source if view else ''}. The pattern is where the camera sees the board, the "
                "orange points are where the LiDAR sees it. The other points have the colours of the image.",
            }
            self._view_note.content = waits + colors.get(shown, "")
            for name in ("/lidar", "/camera", "/holds", "/chosen"):
                self.server.scene.remove_by_name(name)
            self._boards = []
            if has_holds:
                self._hold.value = self._hold.options[self._chosen]
            if is_live:
                self._put_picture(None, is_live=True)
            elif has_holds and shown == _IMAGE:
                hold = view.holds[self._chosen].hold
                picture = draw_hold(hold, view.lens, view.lidar_from_camera, self._zoom.value)
                words = f"Hold {self._chosen + 1} of {len(view.holds)}, with {view.source}"
                self._put_picture(caption(picture, words))
            else:
                self._put_picture(None)
                if view is not None:
                    self._show_scene()

    def _put_picture(self, picture: np.ndarray | None, is_live: bool = False) -> None:
        """A picture that stays, or None for the scene or for the live pictures that follow."""
        with self._painting:
            self._is_live, self._still = is_live, picture
            if not is_live:
                for client in self.server.get_clients().values():
                    self._paint(client, picture)

    def _show_picture(self, picture: np.ndarray) -> None:
        with self._painting:
            if self._is_live:  # else it is one that was still on its way
                for client in self.server.get_clients().values():
                    self._paint(client, picture)

    def _paint(self, client: viser.ClientHandle, picture: np.ndarray | None) -> None:
        """Behind the empty scene, which is the largest place on the page."""
        if picture is None:
            client.scene.set_background_image(None)
            return
        # The background is stretched to the size of the scene, so the picture gets borders first.
        height, width = picture.shape[:2]
        aspect = self._aspects[client.client_id] = client.camera.aspect
        across = max(0, round(height * aspect) - width) // 2
        down = max(0, round(width / aspect) - height) // 2
        framed = cv2.copyMakeBorder(picture, down, down, across, across, cv2.BORDER_CONSTANT, value=(20, 20, 20))
        client.scene.set_background_image(framed, format="jpeg", jpeg_quality=85)

    def _welcome(self, client: viser.ClientHandle) -> None:
        """A picture that stays must come to a page that is opened later, and fit when its window changes."""

        def repaint(_) -> None:
            with self._painting:
                if self._still is not None and client.camera.aspect != self._aspects.get(client.client_id):
                    self._paint(client, self._still)

        client.camera.on_update(repaint)
        repaint(None)

    def _say_if_wanted(self, words: str) -> None:
        if self._speak.value:
            self._speaker.say(words)

    # Files

    def _send_board(self, event: viser.GuiEvent) -> None:
        try:
            with tempfile.TemporaryDirectory() as folder:
                path = Path(folder) / "charuco_a4.pdf"
                self._settings().board.write_page(path)
                event.client.send_file_download(path.name, path.read_bytes(), save_immediately=True)
        except ValueError as error:
            self._verdict.content = f"**No board:** {error}"

    def _send_result(self, event: viser.GuiEvent) -> None:
        result = self._session.calibration
        if result is not None:
            text = json.dumps(to_json(result), indent=2) + "\n"
            event.client.send_file_download("camera_calibration.json", text.encode(), save_immediately=True)

    def _open_result(self) -> None:
        try:
            self._session.opened = read_json(self._open.value.name, self._open.value.content.decode())
        except ValueError as error:
            self._opened_note.content = f"**Not opened.** {error}"
            return
        self._update()

    # The scene

    def _show_scene(self) -> None:
        """The LiDAR's and the camera's frame, and the boards of the holds."""
        scene, view = self.server.scene, self._view
        scene.add_frame("/lidar", axes_length=0.15, axes_radius=0.004)
        scene.add_label("/lidar/name", "LiDAR", position=(0.0, 0.0, -0.05))
        pose = view.lidar_from_camera
        wxyz, position = vtf.SO3.from_matrix(pose[:3, :3]).wxyz, pose[:3, 3]
        scene.add_frame("/camera", axes_length=0.1, axes_radius=0.003, wxyz=wxyz, position=position)
        scene.add_label("/camera/name", "Camera", position=(0.0, -0.1, 0.0))
        self._add_camera_view(None)
        if not view.holds:
            return

        picture = cv2.cvtColor(view.board.picture(24), cv2.COLOR_GRAY2RGB)
        width, height = (count * view.board.square_mm / 1000 for count in (view.board.columns, view.board.rows))
        for index, result in enumerate(view.holds):
            board = pose @ result.camera_from_board
            wxyz, position = vtf.SO3.from_matrix(board[:3, :3]).wxyz, board[:3, 3]
            name = f"/holds/{index + 1}"
            self._boards.append(
                scene.add_frame(name, axes_length=0.05, axes_radius=0.002, wxyz=wxyz, position=position)
            )
            scene.add_label(f"{name}/name", str(index + 1), position=(0.0, -0.03, 0.0))
            image = scene.add_image(f"{name}/board", picture, width, height, position=view.board.centre)
            image.on_click(lambda _, index=index: self.choose_hold(index))

        self._show_hold()

    def _hide_others(self) -> None:
        for index, board in enumerate(self._boards):
            board.visible = index == self._chosen or not self._only_chosen.value

    def _show_hold(self) -> None:
        """The chosen hold as both sensors saw it: its image in the camera, its scans in the colours of that image, its
        board outlined and the LiDAR's points of it in orange.
        """
        self._hide_others()
        scene, view = self.server.scene, self._view
        result = view.holds[self._chosen]
        hold, lens, pose = result.hold, view.lens, view.lidar_from_camera
        image = cv2.imdecode(np.frombuffer(hold.jpeg, np.uint8), cv2.IMREAD_COLOR)
        self._add_camera_view(cv2.cvtColor(cv2.resize(image, None, fx=0.5, fy=0.5), cv2.COLOR_BGR2RGB))
        points = hold.points[:: 1 + len(hold.points) // _MAX_CLOUD]
        points = points[np.linalg.norm(points, axis=1) < _CLOUD_RANGE]
        colors = color_points(image, points, lens, pose, _GRAY)
        scene.add_point_cloud("/chosen/scans", points, colors=colors, point_size=0.004, precision="float32")
        on_board = result.board.points if result.board is not None else np.empty((0, 3))
        scene.add_point_cloud("/chosen/board", on_board, colors=_ORANGE, point_size=0.0025, precision="float32")
        board = pose @ result.camera_from_board
        outline = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * view.board.half_size
        outline = np.column_stack([outline, np.zeros(4)]) + view.board.centre
        scene.add_line_segments(
            "/chosen/outline",
            np.stack([outline, np.roll(outline, -1, axis=0)], axis=1),
            colors=_BLUE,
            thickness=0.005,
            wxyz=vtf.SO3.from_matrix(board[:3, :3]).wxyz,
            position=board[:3, 3],
        )

    def _add_camera_view(self, image: np.ndarray | None) -> None:
        lens = self._view.lens
        width, height = lens.image_size
        self.server.scene.add_camera_frustum(
            "/camera/view",
            fov=2 * float(np.arctan(height / 2 / lens.matrix[1, 1])),
            aspect=width / height,
            scale=0.2,
            thickness=0.003,
            color=_BLUE,
            image=image,
        )
