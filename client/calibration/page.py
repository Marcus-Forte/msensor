"""The browser page: pick recordings, calibrate, look at the result."""

import json
import logging
import tempfile
import threading
from pathlib import Path

import cv2
import numpy as np
import viser
import viser.transforms as vtf

from calibration.board import BoardSpec
from calibration.geometry import apply
from calibration.holds import HoldSettings
from calibration.lens import Lens
from calibration.output import mslam_block, read_json, summary, to_json
from calibration.overlay import draw_frame
from calibration.pipeline import Calibration, CalibrationError, Settings, calibrate
from calibration.recording import Recording, RecordingError, find_recordings

logger = logging.getLogger(__name__)

_EXPECTED_ERRORS = (CalibrationError, RecordingError, OSError, ValueError)
_MAX_CLOUD = 60_000


class Page:
    def __init__(self, paths: list[Path], settings: Settings, port: int):
        # Only for this computer: the page can open any recording on it.
        self.server = viser.ViserServer(host="127.0.0.1", port=port, label="Camera-LiDAR calibration", verbose=False)
        self.server.gui.configure_theme(control_layout="fixed", control_width="large", show_share_button=False)
        self.server.scene.set_up_direction("+z")
        self.server.initial_camera.position = (-0.7, 0.9, 0.7)
        self.server.initial_camera.look_at = (0.6, 0.0, 0.1)
        self._busy = threading.Lock()  # one calibration or drawing at a time
        self._paths = paths
        self._recordings: dict[Path, Recording] = {}
        self._choices: dict[Path, viser.GuiCheckboxHandle] = {}
        self._files_by_label: dict[str, Path] = {}  # as in the dropdown
        self._calibration: Calibration | None = None
        self._result: tuple[Lens, np.ndarray] | None = None  # to draw with: calibrated or loaded

        self._add_recordings()
        self._add_settings(settings)
        self._add_run()
        self._add_check()
        self._list_recordings()

    def run(self) -> None:
        print(f"Open http://localhost:{self.server.get_port()} (Ctrl-C stops)")
        self.server.sleep_forever()

    # Controls

    def _add_recordings(self) -> None:
        gui = self.server.gui
        self._files = gui.add_folder("1. Recordings")
        with self._files:
            self._folder = gui.add_text("Folder or file", str(self._paths[0].resolve()))
            gui.add_button("List").on_click(lambda _: self._use_folder())
            self._list_note = gui.add_markdown("")

    def _add_settings(self, settings: Settings) -> None:
        gui, board = self.server.gui, settings.board
        panel = board.panel_mm or (0.0, 0.0)
        self._dictionary = board.dictionary
        with gui.add_folder("2. Board, as printed"):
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
            self._motion = gui.add_number("Motion in a hold, px", settings.holds.max_motion_px, min=0.5, step=0.5)
            self._time_offset = gui.add_number(
                "Time offset, ms", settings.time_offset_ms, step=0.1, hint="Not estimated: only passed on to mslam"
            )

    def _add_run(self) -> None:
        gui = self.server.gui
        with gui.add_folder("3. Calibrate"):
            self._start = gui.add_button("Calibrate", color="blue")
            self._bar = gui.add_progress_bar(0.0, visible=False, animated=True)
            self._status = gui.add_markdown("")
            self._download = gui.add_button("Download camera_calibration.json", visible=False)
        self._start.on_click(lambda _: self.calibrate())
        self._download.on_click(self._send_result)

    def _add_check(self) -> None:
        gui = self.server.gui
        with gui.add_folder("4. Check by eye"):
            self._load = gui.add_upload_button("Open a calibration (.json)", mime_type="application/json")
            self._check_file = gui.add_dropdown("Recording", ("-",))
            self._frame = gui.add_slider("Frame", min=0, max=1, step=1, initial_value=0)
            self._hold = gui.add_dropdown("Go to hold", ("-",), visible=False)
            self._scans = gui.add_slider(
                "Scans", min=1, max=40, step=1, initial_value=5, hint="Drawn around the frame; use few if the rig moves"
            )
            self._image = gui.add_image(np.zeros((9, 16, 3), np.uint8), format="jpeg", visible=False)
            self._check_note = gui.add_markdown("Red points are near, blue ones far.")
        self._load.on_upload(lambda _: self._open_result())
        self._check_file.on_update(lambda event: self._use_check_file() if event.client else None)
        self._frame.on_update(lambda event: self.draw() if event.client else None)
        self._scans.on_update(lambda event: self.draw() if event.client else None)
        self._hold.on_update(lambda event: self._go_to_hold() if event.client else None)

    def _settings(self) -> Settings:
        panel = self._panel.value if min(self._panel.value) > 0 else None
        columns, rows = (round(value) for value in self._squares.value)
        return Settings(
            board=BoardSpec(columns, rows, self._square.value, self._marker.value, self._dictionary, panel),
            holds=HoldSettings(max_motion_px=self._motion.value),
            guess_translation=self._position.value,
            guess_rotation_deg=self._angles.value,
            time_offset_ms=self._time_offset.value,
        )

    # Recordings

    def _use_folder(self) -> None:
        self._paths = [Path(self._folder.value).expanduser()]
        self._list_recordings()

    def _list_recordings(self) -> None:
        for checkbox in self._choices.values():
            checkbox.remove()
        files = [path for path in find_recordings(self._paths) if path.is_file()]
        self._list_note.content = "" if files else "No .pbscan file there."
        with self._files:
            self._choices = {
                path: self.server.gui.add_checkbox(
                    f"{path.name} ({path.stat().st_size / 1e6:.0f} MB)", initial_value=len(files) == 1
                )
                for path in files
            }
        names = [path.name for path in files]
        self._files_by_label = {
            path.name if names.count(path.name) == 1 else f"{path.parent.name}/{path.name}": path for path in files
        }
        self._check_file.options = tuple(self._files_by_label) or ("-",)
        self._use_check_file()

    def _open(self, path: Path) -> Recording:
        if path not in self._recordings:
            self._recordings[path] = Recording(path)
        return self._recordings[path]

    # Calibration

    def calibrate(self) -> None:
        """Runs on the thread of the button's callback."""
        if not self._busy.acquire(blocking=False):
            return
        self._start.disabled = True
        self._bar.visible = True
        try:
            chosen = [self._open(path) for path, checkbox in self._choices.items() if checkbox.value]
            if not chosen:
                raise RecordingError("Pick at least one recording.")
            self._calibration = calibrate(chosen, self._settings(), self._progress)
            self._result = self._calibration.lens, self._calibration.lidar_from_camera
            self._status.content = (
                f"{summary(self._calibration)}\n\n**For mslam.jsonc**\n\n```\n{mslam_block(self._calibration)}\n```"
            )
            self._download.visible = True
        except _EXPECTED_ERRORS as error:
            self._status.content = f"**Not calibrated.** {error}"
            return
        except Exception:
            logger.exception("calibration failed")
            self._status.content = "**Not calibrated:** an error in the program, see the terminal."
            return
        finally:
            self._bar.visible = False
            self._start.disabled = False
            self._busy.release()
        self._show_scene()
        holds = [f"{i + 1}: {r.hold.recording.path.name}" for i, r in enumerate(self._calibration.holds)]
        self._hold.options = tuple(holds)
        self._hold.visible = True
        self._go_to_hold()

    def _progress(self, step: str, fraction: float) -> None:
        self._status.content = f"{step} ..."
        self._bar.value = 100 * fraction

    def _send_board(self, event: viser.GuiEvent) -> None:
        try:
            with tempfile.TemporaryDirectory() as folder:
                path = Path(folder) / "charuco_a4.pdf"
                self._settings().board.write_page(path)
                event.client.send_file_download(path.name, path.read_bytes(), save_immediately=True)
        except ValueError as error:
            self._status.content = f"**No board:** {error}"

    def _send_result(self, event: viser.GuiEvent) -> None:
        text = json.dumps(to_json(self._calibration), indent=2) + "\n"
        event.client.send_file_download("camera_calibration.json", text.encode(), save_immediately=True)

    # Check

    def _open_result(self) -> None:
        try:
            self._result = read_json(self._load.value.name, self._load.value.content.decode())
        except ValueError as error:
            self._check_note.content = f"**Not opened.** {error}"
            return
        self._hold.visible = False
        self.draw()

    def _use_check_file(self) -> None:
        path = self._files_by_label.get(self._check_file.value)
        if path is None:
            return
        try:
            count = self._open(path).num_frames
        except (RecordingError, OSError) as error:
            self._check_note.content = f"**{error}**"
            return
        self._frame.max = max(count - 1, 1)
        self._frame.value = min(self._frame.value, max(count - 1, 0))
        self.draw()

    def _go_to_hold(self) -> None:
        hold = self._calibration.holds[self._hold.options.index(self._hold.value)].hold
        labels = [label for label, path in self._files_by_label.items() if path == hold.recording.path]
        if not labels:  # another folder was listed since
            self._check_note.content = "List the folder of this hold's recording again."
            return
        self._check_file.value = labels[0]
        self._frame.max = max(hold.recording.num_frames - 1, 1)
        self._frame.value = hold.frame
        self.draw()

    def draw(self) -> None:
        """The chosen frame with the points around it."""
        path = self._files_by_label.get(self._check_file.value)
        if self._result is None or path is None:
            return
        with self._busy:
            try:
                recording = self._open(path)
                image = draw_frame(recording, int(self._frame.value), *self._result, int(self._scans.value))
            except (RecordingError, OSError) as error:
                self._check_note.content = f"**{error}**"
                self._image.visible = False
                return
        image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        self._image.image, self._image.visible = image, True
        self._check_note.content = "Red points are near, blue ones far."

    def _show_scene(self) -> None:
        """The LiDAR frame with the camera and what each hold contributed."""
        scene, calibration = self.server.scene, self._calibration
        scene.add_frame("/lidar", axes_length=0.15, axes_radius=0.004)
        pose = calibration.lidar_from_camera
        width, height = calibration.lens.image_size
        scene.add_camera_frustum(
            "/camera",
            fov=2 * float(np.arctan(height / 2 / calibration.lens.matrix[1, 1])),
            aspect=width / height,
            scale=0.12,
            color=(30, 90, 220),
            wxyz=vtf.SO3.from_matrix(pose[:3, :3]).wxyz,
            position=pose[:3, 3],
        )
        half = calibration.settings.board.half_size
        outline = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * half
        outline = np.column_stack([outline, np.zeros(4)]) + calibration.settings.board.centre
        lines, points = [], []
        for result in calibration.holds:
            corners = apply(pose @ result.camera_from_board, outline)
            lines.append(np.stack([corners, np.roll(corners, -1, axis=0)], axis=1))
            if result.board is not None:
                points.append(result.board.points)
        scene.add_line_segments("/boards", np.concatenate(lines), colors=(30, 90, 220), thickness=0.003)
        cloud = np.concatenate(points)[:: max(1, sum(map(len, points)) // _MAX_CLOUD)]
        scene.add_point_cloud("/points", cloud, colors=(230, 90, 20), point_size=0.004, precision="float32")
