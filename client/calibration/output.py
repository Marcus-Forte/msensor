"""Writes a calibration as JSON, as mslam's `camera_calibration` block and as a report."""

import json

import numpy as np

from calibration.board import BoardSpec
from calibration.geometry import apply, roll_pitch_yaw
from calibration.lens import Lens
from calibration.pipeline import Calibration, HoldResult
from calibration.planes import tilt_deg


def mslam_values(calibration: Calibration) -> dict:
    """The block `camera_calibration` of mslam's configuration."""
    pinhole, pose = calibration.pinhole, calibration.lidar_from_camera
    width, height = calibration.lens.image_size
    return {
        "width": width,
        "height": height,
        "fx": round(pinhole.fx, 2),
        "fy": round(pinhole.fy, 2),
        "cx": round(pinhole.cx, 2),
        "cy": round(pinhole.cy, 2),
        "translation": [round(value, 4) for value in pose[:3, 3].tolist()],
        "rotation": [round(value, 5) for value in roll_pitch_yaw(pose).tolist()],
        "time_offset_ms": calibration.settings.time_offset_ms,
    }


def mslam_block(calibration: Calibration) -> str:
    """The same as text to paste into mslam.jsonc."""
    lines = [f'    "{key}": {json.dumps(value)}' for key, value in mslam_values(calibration).items()]
    return '"camera_calibration": {\n' + ",\n".join(lines) + "\n}"


def to_json(calibration: Calibration) -> dict:
    board, uncertainty = calibration.settings.board, calibration.uncertainty
    holds = []
    for result in calibration.holds:
        hold = result.hold
        entry = {
            "length_s": round(hold.length_s, 2),
            "reprojection_px": round(result.reprojection_px, 3),
            "lidar_points": 0 if result.board is None else len(result.board.points),
        }
        if result.board is not None and result.left_out_error is not None:
            entry |= {
                "weight": round(result.weight, 3),
                "left_out_offset_mm": round(result.left_out_error.offset * 1000, 2),
                "left_out_angle_deg": round(result.left_out_error.angle_deg, 3),
                "lidar_noise_mm": round(result.board.noise * 1000, 1),
            }
        holds.append(entry)
    return {
        "image_size": list(calibration.lens.image_size),
        "camera_matrix": calibration.lens.matrix.tolist(),
        "distortion_k1_k2_p1_p2_k3": calibration.lens.distortion.tolist(),
        "lidar_from_camera": calibration.lidar_from_camera.tolist(),
        "standard_deviation": {
            "translation_m": uncertainty.translation.tolist(),
            "rotation_deg": uncertainty.rotation_deg.tolist(),
            "focal_length_px": uncertainty.focal_length_px.tolist(),
            "principal_point_px": uncertainty.principal_point_px.tolist(),
            "image_at_2m_px": uncertainty.image_px,
        },
        "mslam_camera_calibration": mslam_values(calibration),
        "mslam_max_error_px": round(calibration.pinhole.max_error_px, 2),
        "board": {
            "columns": board.columns,
            "rows": board.rows,
            "square_mm": board.square_mm,
            "marker_mm": board.marker_mm,
            "dictionary": board.dictionary,
            "panel_mm": board.panel_mm,
        },
        "holds": holds,
        "warnings": calibration.needs + calibration.warnings,
    }


def read_json(name: str, text: str) -> tuple[Lens, np.ndarray]:
    """The lens and lidar_from_camera of the text that to_json() gave; `name` is for the message."""
    try:
        values = json.loads(text)
        lens = Lens(
            tuple(values["image_size"]),
            np.array(values["camera_matrix"], dtype=np.float64).reshape(3, 3),
            np.array(values["distortion_k1_k2_p1_p2_k3"], dtype=np.float64).reshape(5),
        )
        return lens, np.array(values["lidar_from_camera"], dtype=np.float64).reshape(4, 4)
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f"{name} is not a calibration of this app: {error!r}") from error


def hold_table(holds: list[HoldResult], spec: BoardSpec) -> str:
    """The holds as Markdown."""
    judged = any(result.left_out_error for result in holds)
    head = ["Hold", "Away, m", "Tilt, deg", "LiDAR points"] + ["Off, mm"] * judged
    lines = [head, ["---:"] * len(head)]
    for index, result in enumerate(holds):
        away = float(np.linalg.norm(apply(result.camera_from_board, spec.centre)))
        line = [str(index + 1), f"{away:.2f}", f"{tilt_deg(result.camera_from_board):.0f}"]
        line.append(str(len(result.board.points)) if result.board else "none")
        if judged:
            line.append(f"{result.left_out_error.offset * 1000:+.1f}" if result.left_out_error else "")
        lines.append(line)
    return "\n".join(f"| {' | '.join(line)} |" for line in lines)


def verdict(holds: int, to_go: int, calibration: Calibration | None, problem: str) -> str:
    """Whether more holds are needed, as Markdown. `problem` is why there is no calibration yet."""
    if calibration is not None and not calibration.needs:
        return f"### Enough holds\n\n{holds} taken, and the result is good: download it below."
    count = f"{holds} taken, " + (f"about {to_go} to go." if to_go else "a few more to go.")
    reasons = calibration.needs if calibration is not None else [problem]
    return "\n".join(["### More holds needed", "", count, "", *(f"- {reason}" for reason in reasons if reason)])


def summary(calibration: Calibration) -> str:
    """The result as Markdown."""
    matrix, uncertainty = calibration.lens.matrix, calibration.uncertainty
    position, turn = calibration.lidar_from_camera[:3, 3], np.degrees(roll_pitch_yaw(calibration.lidar_from_camera))
    used = calibration.with_lidar
    offsets = np.array([result.left_out_error.offset for result in used]) * 1000
    lines = [
        f"**Extrinsics** (camera in the LiDAR frame), from {len(used)} holds",
        "",
        *(
            f"- {axis}: {value * 1000:.1f} ± {deviation * 1000:.1f} mm"
            for axis, value, deviation in zip("xyz", position, uncertainty.translation)
        ),
        *(
            f"- {name}: {value:.3f} ± {deviation:.3f} deg"
            for name, value, deviation in zip(("roll", "pitch", "yaw"), turn, uncertainty.rotation_deg)
        ),
        "",
        f"**Intrinsics**, from {len(calibration.holds)} holds, {calibration.coverage:.0%} of the image",
        "",
        f"- fx, fy: {matrix[0, 0]:.1f}, {matrix[1, 1]:.1f} ± {uncertainty.focal_length_px.max():.1f} px",
        f"- cx, cy: {matrix[0, 2]:.1f}, {matrix[1, 2]:.1f} ± {uncertainty.principal_point_px.max():.1f} px",
        f"- k1, k2, p1, p2: {', '.join(f'{value:.4f}' for value in calibration.lens.distortion[:4])}",
        f"- corners off by {np.sqrt(np.mean([r.reprojection_px**2 for r in calibration.holds])):.2f} px (rms)",
        "",
        "**Checks**",
        "",
        f"- a LiDAR point 2 m away lands within ± {uncertainty.image_px:.1f} px of its place in the image "
        f"(± {uncertainty.image_max_px:.1f} px at the worst place)",
        f"- holds against a calibration made without them: {np.sqrt(np.mean(offsets**2)):.1f} mm (rms), "
        f"{np.abs(offsets).max():.1f} mm at most",
    ]
    if calibration.halves is not None:
        angle, distance, pixels = calibration.halves
        lines.append(f"- every other hold against the rest: {angle:.2f} deg, {distance * 1000:.1f} mm, {pixels:.1f} px")
    if np.isfinite(calibration.black_offset):
        lines.append(f"- the LiDAR sees black squares {calibration.black_offset * 1000:+.1f} mm from the rest")
    lines.append(f"- mslam's model without distortion: off by up to {calibration.pinhole.max_error_px:.1f} px")
    if calibration.warnings:
        lines += ["", "**Warnings**", "", *(f"- {warning}" for warning in calibration.warnings)]
    return "\n".join(lines)
