"""The ChArUco board: its size, how to print it and how to find it in an image."""

from dataclasses import dataclass
from functools import cached_property
from pathlib import Path

import cv2
import numpy as np
from PIL import Image

_A4_MM = (297.0, 210.0)
_PIXELS_PER_MM = 20
_MM_PER_INCH = 25.4
_ENLARGE = 2  # before the detection
_MAX_OFF_PLANE_PX = 2.0
MIN_CORNERS = 8
"""Of the board's inner corners, for a frame to count."""


@dataclass(frozen=True)
class BoardSpec:
    """Measures in mm, as they are on the printed sheet."""

    columns: int = 7
    rows: int = 5
    square_mm: float = 38.0
    marker_mm: float = 27.0
    dictionary: str = "DICT_4X4_50"
    # The flat panel the sheet is glued to the middle of, along the columns and the rows. None: only the sheet.
    panel_mm: tuple[float, float] | None = None

    def __post_init__(self) -> None:
        if self.columns < 3 or self.rows < 3:
            raise ValueError("the board needs at least 3 columns and 3 rows")
        if not 0 < self.marker_mm < self.square_mm:
            raise ValueError("a marker must be smaller than its square, and larger than 0")
        if not hasattr(cv2.aruco, self.dictionary):
            raise ValueError(f"unknown marker dictionary {self.dictionary}")
        if self.panel_mm is not None and (
            self.panel_mm[0] < self.columns * self.square_mm or self.panel_mm[1] < self.rows * self.square_mm
        ):
            raise ValueError("the panel must not be smaller than the printed pattern")

    @cached_property
    def charuco(self) -> cv2.aruco.CharucoBoard:
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, self.dictionary))
        return cv2.aruco.CharucoBoard(
            (self.columns, self.rows), self.square_mm / 1000, self.marker_mm / 1000, dictionary
        )

    @property
    def num_corners(self) -> int:
        return (self.columns - 1) * (self.rows - 1)

    @cached_property
    def corners(self) -> np.ndarray:
        """The inner corners in the board's frame (N x 3, m); z is 0."""
        return np.asarray(self.charuco.getChessboardCorners(), dtype=np.float64)

    @property
    def centre(self) -> np.ndarray:
        """The middle of the pattern in the board's frame, m."""
        return np.array([self.columns, self.rows, 0.0]) * self.square_mm / 2000

    @property
    def half_size(self) -> np.ndarray:
        """Half the size of the flat surface the LiDAR can use, m."""
        size = self.panel_mm or (self.columns * self.square_mm, self.rows * self.square_mm)
        return np.array(size) / 2000

    def picture(self, square_px: int) -> np.ndarray:
        """The pattern alone, gray, its top left square first."""
        return self.charuco.generateImage((self.columns * square_px, self.rows * square_px), marginSize=0)

    def write_page(self, path: Path) -> None:
        """An A4 page (landscape) with the board in its true size, as PDF or PNG."""
        if path.suffix.lower() not in (".pdf", ".png"):
            raise ValueError("the board can be written as .pdf or .png")
        page = np.full([round(side * _PIXELS_PER_MM) for side in reversed(_A4_MM)], 255, np.uint8)
        size = [round(count * self.square_mm * _PIXELS_PER_MM) for count in (self.columns, self.rows)]
        if size[0] > page.shape[1] or size[1] > page.shape[0]:
            raise ValueError("the board does not fit on an A4 page")
        left, top = (page.shape[1] - size[0]) // 2, (page.shape[0] - size[1]) // 2
        page[top : top + size[1], left : left + size[0]] = self.charuco.generateImage(size, marginSize=0)
        text = (
            f"{self.columns}x{self.rows}, square {self.square_mm:g} mm, marker {self.marker_mm:g} mm, "
            f"{self.dictionary}. Print at 100 %, then measure a square."
        )
        cv2.putText(page, text, (left, page.shape[0] - 110), cv2.FONT_HERSHEY_SIMPLEX, 2.0, 0, 4, cv2.LINE_AA)
        image = Image.fromarray(page).convert("1", dither=Image.Dither.NONE)
        dots_per_inch = _PIXELS_PER_MM * _MM_PER_INCH
        if path.suffix.lower() == ".pdf":
            image.save(path, resolution=dots_per_inch)
        else:
            image.save(path, dpi=(dots_per_inch, dots_per_inch))


class BoardDetector:
    """Finds the board's corners. One per thread: OpenCV does not promise more.

    Made for soft images: a cell of a marker can be only 3 px wide, and a camera's noise filter smears it.
    """

    def __init__(self, spec: BoardSpec):
        self._spec = spec
        markers = cv2.aruco.DetectorParameters()
        markers.perspectiveRemovePixelPerCell = 8
        markers.perspectiveRemoveIgnoredMarginPerCell = 0.3  # the smeared edges of a cell
        markers.errorCorrectionRate = 1.0
        markers.adaptiveThreshWinSizeMax = 63
        markers.polygonalApproxAccuracyRate = 0.06
        corners = cv2.aruco.CharucoParameters()
        corners.minMarkers = 1  # next to a corner; the default wants both
        corners.tryRefineMarkers = True
        self._detector = cv2.aruco.CharucoDetector(spec.charuco, corners, markers)

    def detect(self, gray: np.ndarray) -> np.ndarray | None:
        """The image position of every inner corner (N x 2, NaN where it is not seen), or None without a board."""
        enlarged = cv2.resize(gray, None, fx=_ENLARGE, fy=_ENLARGE, interpolation=cv2.INTER_CUBIC)
        corners, ids, _, _ = self._detector.detectBoard(enlarged)
        if ids is None or len(ids) < MIN_CORNERS:
            return None
        ids = ids.ravel()
        corners = (corners.reshape(-1, 2) + 0.5) / _ENLARGE - 0.5  # the centre of the first pixel is 0
        # A marker that is read wrongly puts its corners elsewhere. The lens bends a board by less than this.
        plane = self._spec.corners[ids, :2].astype(np.float32)
        _, fits = cv2.findHomography(plane, corners, cv2.RANSAC, _MAX_OFF_PLANE_PX)
        if fits is None or np.count_nonzero(fits) < MIN_CORNERS:
            return None
        fits = fits.ravel().astype(bool)
        found = np.full((self._spec.num_corners, 2), np.nan)
        found[ids[fits]] = corners[fits]
        return found
