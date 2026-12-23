"""Geometry and corner detection for a rectangular ArUco marker grid."""
from __future__ import annotations

from collections.abc import Mapping
import math
import operator

import cv2
import numpy as np


LAB_MARKER_LENGTH_MM = 38.0
LAB_MARKER_GAP_MM = 8.0


def is_marker_board(board) -> bool:
    return isinstance(board, Mapping) and board.get("type") == "aruco_grid"


def _dictionary(name):
    if not isinstance(name, str) or not name.startswith("DICT_"):
        raise ValueError("ArUco board dictionary must be an OpenCV DICT_ name")
    enum_value = getattr(cv2.aruco, name, None)
    if enum_value is None:
        raise ValueError(f"unknown OpenCV ArUco dictionary {name!r}")
    return cv2.aruco.getPredefinedDictionary(enum_value)


def _integer(value, field: str, minimum: int) -> int:
    message = f"ArUco board {field} must be an integer >= {minimum}"
    if isinstance(value, (bool, np.bool_)):
        raise ValueError(message)
    try:
        number = operator.index(value)
    except TypeError as error:
        raise ValueError(message) from error
    if number < minimum:
        raise ValueError(message)
    return number


def _positive_length(value, field: str) -> float:
    message = f"ArUco board {field} must be positive and finite"
    if isinstance(value, (bool, np.bool_)):
        raise ValueError(message)
    try:
        length = float(value)
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError(message) from error
    if not math.isfinite(length) or length <= 0:
        raise ValueError(message)
    return length


def marker_pattern(board) -> dict:
    """Return the validated, serializable geometry recorded with results."""
    if not is_marker_board(board):
        raise ValueError("ArUco board requires type aruco_grid")
    dictionary_name = board.get("dictionary")
    dictionary = _dictionary(dictionary_name)
    columns = _integer(board.get("columns"), "columns", 1)
    rows = _integer(board.get("rows"), "rows", 1)
    if columns * rows < 3:
        raise ValueError("an ArUco calibration board must contain at least three markers")
    first_id = _integer(board.get("first_id"), "first_id", 0)
    last_id = first_id + columns * rows - 1
    max_id = dictionary.bytesList.shape[0] - 1
    if last_id > max_id:
        raise ValueError(
            f"ArUco board IDs {first_id}–{last_id} exceed {dictionary_name} (maximum ID {max_id})"
        )
    length = _positive_length(board.get("marker_length_m"), "marker_length_m")
    gap = _positive_length(board.get("marker_gap_m"), "marker_gap_m")
    return {
        "type": "aruco_grid",
        "dictionary": dictionary_name,
        "columns": columns,
        "rows": rows,
        "first_id": first_id,
        "marker_length_m": length,
        "marker_gap_m": gap,
    }


def lab_board(marker_mm: float | None = None, gap_mm: float | None = None) -> dict:
    """Build the lab board with IDs 36–47 in their printed orientation."""
    marker_mm = LAB_MARKER_LENGTH_MM if marker_mm is None else marker_mm
    gap_mm = LAB_MARKER_GAP_MM if gap_mm is None else gap_mm
    return marker_pattern({
        "type": "aruco_grid",
        "dictionary": "DICT_6X6_50",
        "columns": 4,
        "rows": 3,
        "first_id": 36,
        "marker_length_m": _positive_length(marker_mm, "marker size in mm") / 1000,
        "marker_gap_m": _positive_length(gap_mm, "marker gap in mm") / 1000,
    })


def board_points(board) -> np.ndarray:
    """List planar points in logical corner-row, then corner-column order."""
    pattern = marker_pattern(board)
    length = pattern["marker_length_m"]
    pitch = length + pattern["marker_gap_m"]
    return np.array(
        [
            [
                (column // 2) * pitch + (column % 2) * length,
                (row // 2) * pitch + (row % 2) * length,
                0.0,
            ]
            for row in range(2 * pattern["rows"])
            for column in range(2 * pattern["columns"])
        ],
        dtype=np.float32,
    )


def detect(gray: np.ndarray, board) -> tuple[np.ndarray | None, list[int], list[int]]:
    """Return visible corners, their board point indices, and ascending tag IDs.

    OpenCV orders each tag's four consecutive points as top left, top right,
    bottom right, and bottom left.
    """
    pattern = marker_pattern(board)
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(_dictionary(pattern["dictionary"]), params)
    raw_corners, raw_ids, _ = detector.detectMarkers(gray)
    if raw_ids is None:
        return None, [], []

    columns = pattern["columns"]
    first_id = pattern["first_id"]
    end_id = first_id + columns * pattern["rows"]
    visible = {}
    for raw_id, corners in zip(raw_ids.ravel(), raw_corners):
        marker_id = int(raw_id)
        if first_id <= marker_id < end_id:
            if marker_id in visible:
                return None, [], []
            visible[marker_id] = corners.reshape(4, 2)
    if not visible:
        return None, [], []

    marker_ids = sorted(visible)
    points = np.concatenate([visible[marker_id] for marker_id in marker_ids], dtype=np.float32)
    stride = 2 * columns
    point_indices = []
    for marker_id in marker_ids:
        row, column = divmod(marker_id - first_id, columns)
        top_left = 2 * row * stride + 2 * column
        point_indices.extend([top_left, top_left + 1, top_left + stride + 1, top_left + stride])
    return points, point_indices, marker_ids
