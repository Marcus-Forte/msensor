"""Calibrates a camera and a LiDAR from .pbscan recordings of a printed board. See README.md, "Calibration"."""

import argparse
import logging
import sys
from pathlib import Path

import cv2

from calibration.board import BoardSpec
from calibration.holds import HoldSettings
from calibration.output import mslam_block, summary, write_json
from calibration.overlay import draw_frame
from calibration.pipeline import Calibration, CalibrationError, Settings, calibrate
from calibration.recording import Recording, RecordingError, find_recordings


def numbers(count: int, separator: str):
    def parse(text: str) -> tuple[float, ...]:
        values = tuple(float(value) for value in text.split(separator))
        if len(values) != count:
            raise ValueError
        return values

    parse.__name__ = separator.join(["number"] * count)  # argparse shows it in its message
    return parse


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="*", type=Path, help="recordings, or folders of them (default: this folder)")
    parser.add_argument("--port", type=int, default=8082, help="of the page (default: 8082)")
    parser.add_argument("--no-ui", action="store_true", help="calibrate from all the recordings and exit")
    parser.add_argument("-o", "--output", type=Path, default=Path("camera_calibration.json"), help="with --no-ui")
    parser.add_argument("--overlays", type=Path, metavar="DIR", help="with --no-ui: write an image of each hold")
    parser.add_argument("--make-board", type=Path, metavar="FILE", help="write the board as .pdf or .png and exit")

    board = parser.add_argument_group("board, as printed")
    board.add_argument("--squares", type=numbers(2, "x"), default=(7, 5), metavar="CxR", help="default: 7x5")
    board.add_argument("--square-mm", type=float, default=38.0, help="side of a square (default: 38)")
    board.add_argument("--marker-mm", type=float, default=27.0, help="side of a marker (default: 27)")
    board.add_argument("--dictionary", default="DICT_4X4_50", help="of the markers (default: DICT_4X4_50)")
    board.add_argument(
        "--panel-mm", type=numbers(2, "x"), metavar="WxH", help="the flat panel the sheet is in the middle of"
    )

    options = parser.add_argument_group("options")
    options.add_argument(
        "--guess-position",
        type=numbers(3, ","),
        default=(0, 0, 0),
        metavar="X,Y,Z",
        help="camera in the LiDAR frame, m",
    )
    options.add_argument(
        "--guess-angles",
        type=numbers(3, ","),
        default=(0, 0, 0),
        metavar="R,P,Y",
        help="roll, pitch, yaw in degrees; 0 looks along the LiDAR's +x",
    )
    options.add_argument("--max-motion-px", type=float, default=12.0, help="of the board in a hold (default: 12)")
    options.add_argument("--time-offset-ms", type=float, default=0.0, help="not estimated, only passed on to mslam")
    return parser.parse_args()


def settings_of(args: argparse.Namespace) -> Settings:
    columns, rows = (int(count) for count in args.squares)
    return Settings(
        board=BoardSpec(columns, rows, args.square_mm, args.marker_mm, args.dictionary, args.panel_mm),
        holds=HoldSettings(max_motion_px=args.max_motion_px),
        guess_translation=args.guess_position,
        guess_rotation_deg=args.guess_angles,
        time_offset_ms=args.time_offset_ms,
    )


def write_overlays(calibration: Calibration, folder: Path) -> None:
    folder.mkdir(parents=True, exist_ok=True)
    for index, result in enumerate(calibration.holds):
        hold = result.hold
        image = draw_frame(hold.recording, hold.frame, calibration.lens, calibration.lidar_from_camera, hold.scans)
        cv2.imwrite(str(folder / f"hold_{index + 1:02d}.jpg"), image)


def run_once(args: argparse.Namespace, settings: Settings) -> None:
    recordings = [Recording(path) for path in find_recordings(args.paths or [Path(".")])]
    if not recordings:
        raise RecordingError("No .pbscan file there.")
    step = ""

    def progress(name: str, _: float) -> None:
        nonlocal step
        if name != step:
            step = name
            print(f"{name} ...", file=sys.stderr)

    calibration = calibrate(recordings, settings, progress)
    write_json(calibration, args.output)
    print(f"{summary(calibration)}\n\nFor mslam.jsonc:\n\n{mslam_block(calibration)}\n\nWritten: {args.output}")
    if args.overlays:
        write_overlays(calibration, args.overlays)
        print(f"Overlays: {args.overlays}")


def main() -> int:
    logging.basicConfig(level=logging.WARNING, format="%(levelname)s [%(name)s] %(message)s")
    args = parse_args()
    try:
        settings = settings_of(args)
        if args.make_board:
            settings.board.write_page(args.make_board)
            print(f"{args.make_board}: print it at 100 %, not fitted to the page, and measure a square.")
        elif args.no_ui:
            run_once(args, settings)
        else:
            from calibration.page import Page

            Page(args.paths or [Path(".")], settings, args.port).run()
    except (CalibrationError, RecordingError, OSError, ValueError) as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
