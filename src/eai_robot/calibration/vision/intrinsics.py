"""Read and calibrate OpenCV pinhole camera intrinsics.

``load_intrinsics`` uses only standard library and numpy so runtime/workstation
loaders never pull in ``cv2``.  Detection and calibration routines lazy-import
``cv2`` on demand and are fully testable offline.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np


@dataclass(frozen=True)
class CharucoSpec:
    """Physical geometry of a printed ChArUco calibration board."""

    squares_x: int = 7
    squares_y: int = 5
    square_length_m: float = 0.036
    marker_length_m: float = 0.026
    dictionary: str = "DICT_4X4_50"

    def __post_init__(self) -> None:
        if self.squares_x < 3 or self.squares_y < 3:
            raise ValueError("ChArUco board requires at least 3x3 squares")
        if self.square_length_m <= 0 or self.marker_length_m <= 0:
            raise ValueError("square_length_m and marker_length_m must be positive")
        if self.marker_length_m >= self.square_length_m:
            raise ValueError("marker_length_m must be smaller than square_length_m")

    @property
    def max_corners(self) -> int:
        return (self.squares_x - 1) * (self.squares_y - 1)

    def to_pattern_dict(self) -> dict[str, Any]:
        return {
            "type": "charuco",
            "squares": {"columns": self.squares_x, "rows": self.squares_y},
            "square_size_mm": round(self.square_length_m * 1000.0, 3),
            "marker_size_mm": round(self.marker_length_m * 1000.0, 3),
            "dictionary": self.dictionary,
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "CharucoSpec":
        squares = data.get("squares", {})
        if isinstance(squares, Mapping):
            sx = int(squares.get("columns", data.get("squares_x", 7)))
            sy = int(squares.get("rows", data.get("squares_y", 5)))
        else:
            sx = int(data.get("squares_x", 7))
            sy = int(data.get("squares_y", 5))
        if "square_length_m" in data:
            sq_m = float(data["square_length_m"])
        else:
            sq_m = float(data.get("square_size_mm", 36.0)) / 1000.0
        if "marker_length_m" in data:
            mk_m = float(data["marker_length_m"])
        else:
            mk_m = float(data.get("marker_size_mm", 26.0)) / 1000.0
        dictionary = str(data.get("dictionary", "DICT_4X4_50"))
        return cls(sx, sy, sq_m, mk_m, dictionary)


DEFAULT_CHARUCO = CharucoSpec()


@dataclass(frozen=True)
class IntrinsicsCalibrationResult:
    """Offline-verifiable pinhole intrinsics fit and residual diagnostics."""

    image_size: tuple[int, int]
    camera_matrix: np.ndarray
    distortion: np.ndarray
    rms_px: float
    per_view_rms_px: tuple[float, ...]
    train_indices: tuple[int, ...]
    holdout_indices: tuple[int, ...]
    holdout_per_view_rms_px: tuple[float, ...]
    normal_span_xy: tuple[float, float]
    fix_k3: bool

    @property
    def mean_per_view_px(self) -> float:
        return float(np.mean(self.per_view_rms_px))

    @property
    def max_per_view_px(self) -> float:
        return float(np.max(self.per_view_rms_px))

    @property
    def holdout_rms_px(self) -> float | None:
        if not self.holdout_per_view_rms_px:
            return None
        return float(np.sqrt(np.mean(np.square(self.holdout_per_view_rms_px))))

    @property
    def holdout_max_px(self) -> float | None:
        if not self.holdout_per_view_rms_px:
            return None
        return float(np.max(self.holdout_per_view_rms_px))

    def to_artifact_dict(
        self,
        *,
        asset_id: str,
        status: str = "candidate",
        frame: str = "cam_wrist",
        pattern: Mapping[str, Any] | None = None,
        provenance: Mapping[str, Any] | None = None,
        validity: Mapping[str, Any] | None = None,
    ) -> dict[str, Any]:
        width, height = self.image_size
        dist = [float(v) for v in np.asarray(self.distortion, dtype=float).ravel()[:5]]
        if len(dist) == 4:
            dist.append(0.0)
        prov: dict[str, Any] = {
            "views": len(self.train_indices),
            "holdout_views": len(self.holdout_indices),
            "rms_px": float(self.rms_px),
            "mean_per_view_px": self.mean_per_view_px,
            "max_per_view_px": self.max_per_view_px,
            "fix_k3": self.fix_k3,
            "normal_span_xy": [float(self.normal_span_xy[0]), float(self.normal_span_xy[1])],
        }
        if self.holdout_rms_px is not None:
            prov["holdout_rms_px"] = self.holdout_rms_px
            prov["holdout_max_px"] = self.holdout_max_px
        if provenance:
            prov.update(provenance)
        payload: dict[str, Any] = {
            "schema_version": 1,
            "kind": "camera_intrinsics",
            "asset_id": asset_id,
            "status": status,
            "model": "opencv_pinhole",
            "distortion_model": "opencv_pinhole",
            "frame": frame,
            "image_size": {"width": int(width), "height": int(height)},
            "camera_matrix": [[float(x) for x in row] for row in self.camera_matrix],
            "distortion": dist,
            "distortion_order": ["k1", "k2", "p1", "p2", "k3"],
            "rms": float(self.rms_px),
            "mean_reprojection_error_px": self.mean_per_view_px,
            "provenance": prov,
        }
        if pattern is not None:
            payload["pattern"] = dict(pattern)
        if validity is not None:
            payload["validity"] = dict(validity)
        return payload


def load_intrinsics(path):
    """Read rehearsal or collaborator pinhole results without changing the file."""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("intrinsics must be a JSON object")

    def field(primary, alternate):
        if primary in data and alternate in data and data[primary] != data[alternate]:
            raise ValueError(f"conflicting intrinsics fields: {primary} and {alternate}")
        if primary in data:
            return data[primary]
        if alternate in data:
            return data[alternate]
        raise ValueError(f"missing intrinsics field: {primary} or {alternate}")

    if field("distortion_model", "model") != "opencv_pinhole":
        raise ValueError("distortion_model must be opencv_pinhole")
    if "schema_version" in data and (type(data["schema_version"]) is not int
                                     or data["schema_version"] != 1):
        raise ValueError("unsupported intrinsics schema_version (expected 1)")
    try:
        size_data = data["image_size"]
        if isinstance(size_data, dict):
            size = (size_data["width"], size_data["height"])
        elif isinstance(size_data, list):
            size = tuple(size_data)
        else:
            raise ValueError("image_size must be [width, height] or a width/height object")
        matrix = np.asarray(data["camera_matrix"], dtype=float)
        distortion = np.asarray(field("distortion", "distortion_coefficients"), dtype=float)
    except (KeyError, TypeError) as exc:
        raise ValueError("missing or invalid intrinsics fields") from exc
    if (len(size) != 2 or any(type(v) is not int or v <= 0 for v in size)
            or matrix.shape != (3, 3) or not np.all(np.isfinite(matrix))
            or matrix[0, 0] <= 0 or matrix[1, 1] <= 0
            or not np.allclose(matrix[2], [0, 0, 1])
            or matrix[0, 1] != 0 or matrix[1, 0] != 0
            or distortion.ndim != 1 or distortion.size not in (4, 5, 8, 12, 14)
            or not np.all(np.isfinite(distortion))):
        raise ValueError("invalid pinhole intrinsics, distortion, or image_size")
    return size, matrix, distortion


def _build_charuco_detector(spec: CharucoSpec):
    import cv2

    aruco = cv2.aruco
    if not hasattr(aruco, spec.dictionary):
        raise ValueError(f"Unknown ArUco dictionary: {spec.dictionary}")
    dictionary = aruco.getPredefinedDictionary(getattr(aruco, spec.dictionary))
    board = aruco.CharucoBoard(
        (spec.squares_x, spec.squares_y),
        spec.square_length_m,
        spec.marker_length_m,
        dictionary,
    )
    return board, aruco.CharucoDetector(board)


def detect_charuco_corners(
    image: np.ndarray,
    spec: CharucoSpec = DEFAULT_CHARUCO,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Detect ChArUco inner corners on a raw BGR/gray image.

    Returns ``(object_points_m [N, 3], image_points_px [N, 2], corner_ids [N])``.
    """
    board, detector = _build_charuco_detector(spec)
    corners, ids, _, _ = detector.detectBoard(image)
    if ids is None or corners is None or len(ids) == 0:
        return (
            np.empty((0, 3), dtype=np.float32),
            np.empty((0, 2), dtype=np.float32),
            np.empty((0,), dtype=np.int32),
        )
    corner_ids = ids.ravel().astype(np.int32)
    object_points = np.asarray(board.getChessboardCorners()[corner_ids], dtype=np.float32)
    image_points = np.asarray(corners.reshape(-1, 2), dtype=np.float32)
    return object_points, image_points, corner_ids


def reprojection_rms_px(
    object_points_m: np.ndarray,
    image_points_px: np.ndarray,
    rvec: np.ndarray,
    tvec: np.ndarray,
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
) -> float:
    """Compute per-view reprojection RMS in pixels."""
    import cv2

    projected, _ = cv2.projectPoints(
        np.asarray(object_points_m, dtype=np.float64),
        np.asarray(rvec, dtype=np.float64),
        np.asarray(tvec, dtype=np.float64),
        np.asarray(camera_matrix, dtype=np.float64),
        np.asarray(distortion, dtype=np.float64),
    )
    diff = projected.reshape(-1, 2) - np.asarray(image_points_px, dtype=np.float64).reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum(diff * diff, axis=1))))


def calibrate_intrinsics(
    views: Sequence[tuple[np.ndarray, np.ndarray]],
    image_size: tuple[int, int],
    *,
    fix_k3: bool = True,
    min_views: int = 10,
    min_corners: int = 10,
    min_tilt_span: float = 0.25,
    holdout_indices: Sequence[int] | None = None,
) -> IntrinsicsCalibrationResult:
    """Fit pinhole intrinsics with degeneracy checks and optional holdout views.

    ``views`` is a sequence of ``(object_points_m [N, 3], image_points_px [N, 2])``
    in raw camera pixel coordinates.
    """
    import cv2

    width, height = int(image_size[0]), int(image_size[1])
    if width <= 0 or height <= 0:
        raise ValueError("image_size must have positive width and height")

    total = len(views)
    holdout_set = set(holdout_indices or ())
    if any(i < 0 or i >= total for i in holdout_set):
        raise ValueError("holdout_indices out of range")

    train_idx = [i for i in range(total) if i not in holdout_set]
    holdout_idx = sorted(holdout_set)

    if len(train_idx) < min_views:
        raise ValueError(f"Need at least {min_views} training views, got {len(train_idx)}")

    train_obj: list[np.ndarray] = []
    train_img: list[np.ndarray] = []
    for idx in train_idx:
        obj, img = views[idx]
        obj_arr = np.asarray(obj, dtype=np.float32).reshape(-1, 3)
        img_arr = np.asarray(img, dtype=np.float32).reshape(-1, 2)
        if len(obj_arr) != len(img_arr) or len(obj_arr) < min_corners:
            raise ValueError(
                f"View {idx} has {len(obj_arr)} corners; at least {min_corners} required"
            )
        train_obj.append(obj_arr)
        train_img.append(img_arr)

    flags = cv2.CALIB_FIX_K3 if fix_k3 else 0
    rms, camera_matrix, distortion, rvecs, tvecs = cv2.calibrateCamera(
        train_obj,
        train_img,
        (width, height),
        None,
        None,
        flags=flags,
    )

    if (
        not np.isfinite(rms)
        or not np.all(np.isfinite(camera_matrix))
        or not np.all(np.isfinite(distortion))
        or camera_matrix[0, 0] <= 0
        or camera_matrix[1, 1] <= 0
    ):
        raise ValueError("calibrateCamera produced non-finite or invalid intrinsics")

    normals = np.array([cv2.Rodrigues(r)[0][:, 2] for r in rvecs], dtype=float)
    span_x = float(np.ptp(normals[:, 0]))
    span_y = float(np.ptp(normals[:, 1]))
    if span_x < min_tilt_span or span_y < min_tilt_span:
        raise ValueError(
            f"Insufficient board tilt diversity (normal XY span=({span_x:.3f}, {span_y:.3f}) "
            f"< {min_tilt_span:.3f}); tilt the board in both pitch and roll"
        )

    per_view = tuple(
        reprojection_rms_px(obj, img, r, t, camera_matrix, distortion)
        for obj, img, r, t in zip(train_obj, train_img, rvecs, tvecs)
    )

    holdout_errors: list[float] = []
    for idx in holdout_idx:
        obj, img = views[idx]
        obj_arr = np.asarray(obj, dtype=np.float64).reshape(-1, 3)
        img_arr = np.asarray(img, dtype=np.float64).reshape(-1, 2)
        if len(obj_arr) < min_corners:
            raise ValueError(f"Holdout view {idx} has fewer than {min_corners} corners")
        ok, rvec, tvec = cv2.solvePnP(obj_arr, img_arr, camera_matrix, distortion)
        if not ok or float(tvec[2, 0]) <= 0:
            raise ValueError(f"Holdout view {idx} failed solvePnP")
        holdout_errors.append(
            reprojection_rms_px(obj_arr, img_arr, rvec, tvec, camera_matrix, distortion)
        )

    dist_flat = np.asarray(distortion, dtype=float).ravel()
    if dist_flat.size < 5:
        dist_flat = np.pad(dist_flat, (0, 5 - dist_flat.size))
    return IntrinsicsCalibrationResult(
        image_size=(width, height),
        camera_matrix=np.asarray(camera_matrix, dtype=float),
        distortion=dist_flat[:5],
        rms_px=float(rms),
        per_view_rms_px=per_view,
        train_indices=tuple(train_idx),
        holdout_indices=tuple(holdout_idx),
        holdout_per_view_rms_px=tuple(holdout_errors),
        normal_span_xy=(span_x, span_y),
        fix_k3=fix_k3,
    )
