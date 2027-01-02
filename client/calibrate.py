"""Calibrates the camera and the LiDAR of a running msensor server with a printed board. See README.md, "Calibration"."""

import argparse
import logging
import sys
from pathlib import Path

from calibration.board import BoardSpec
from calibration.holds import HoldSettings
from calibration.pipeline import Settings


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
    parser.add_argument(
        "--server", default="localhost:50051", metavar="HOST:PORT", help="with the sensors (default: localhost:50051)"
    )
    parser.add_argument("--port", type=int, default=8082, help="of the page (default: 8082)")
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


def main() -> int:
    logging.basicConfig(level=logging.WARNING, format="%(levelname)s [%(name)s] %(message)s")
    args = parse_args()
    try:
        settings = settings_of(args)
        if args.make_board:
            settings.board.write_page(args.make_board)
            print(f"{args.make_board}: print it at 100 %, not fitted to the page, and measure a square.")
        else:
            from calibration.page import Page

            Page(settings, args.port, args.server).run()
    except (OSError, ValueError) as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
