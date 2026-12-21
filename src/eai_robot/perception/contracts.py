"""Unified perception contracts: detections, masks, spatial measurements, and protocols."""
from __future__ import annotations

from dataclasses import dataclass, replace
import math
from typing import Any, Protocol, Sequence, runtime_checkable

import numpy as np

from eai_robot.perception.geometry.targets import (
    TargetGeometry, convex_hull, mean_edge_px, quad_from_points,
)

SELECTION_POLICIES = ("score", "area", "central")


class PerceptionError(RuntimeError):
    """Structured perception failure carrying a machine-readable error code."""

    def __init__(self, message: str, *, code: str = "perception_error"):
        self.code = code
        super().__init__(message)


class PerceptionUnavailable(PerceptionError):
    """A requested perception backend or remote service is unavailable."""

    def __init__(self, message: str, *, code: str = "perception_unavailable"):
        super().__init__(message, code=code)


def encode_mask_rle(mask: np.ndarray) -> dict[str, object]:
    """Encode a 2D boolean mask into a compact JSON-safe run-length payload."""
    arr = np.asarray(mask, dtype=bool)
    if arr.ndim != 2:
        raise ValueError("mask must be two-dimensional")
    height, width = arr.shape
    flat = arr.reshape(-1)
    if flat.size == 0:
        return {"size": [height, width], "starts_with": 0, "counts": []}
    changes = np.flatnonzero(flat[1:] != flat[:-1]) + 1
    indices = np.concatenate(([0], changes, [flat.size]))
    counts = np.diff(indices).tolist()
    return {
        "size": [int(height), int(width)],
        "starts_with": int(bool(flat[0])),
        "counts": [int(c) for c in counts],
    }


def decode_mask_rle(payload: dict[str, Any]) -> np.ndarray:
    """Decode a run-length payload created by :func:`encode_mask_rle`."""
    size = payload["size"]
    height, width = int(size[0]), int(size[1])
    if height < 0 or width < 0:
        raise ValueError("mask size must be non-negative")
    counts = payload["counts"]
    starts_with = int(payload.get("starts_with", 0))
    if starts_with not in (0, 1):
        raise ValueError("starts_with must be 0 or 1")
    total = height * width
    flat = np.zeros(total, dtype=bool)
    cursor = 0
    value = bool(starts_with)
    for run in counts:
        run_len = int(run)
        if run_len < 0 or cursor + run_len > total:
            raise ValueError("invalid RLE run length")
        if value:
            flat[cursor:cursor + run_len] = True
        cursor += run_len
        value = not value
    if cursor != total:
        raise ValueError("RLE counts do not match mask size")
    return flat.reshape((height, width))


def _normalize_major_axis(corners: np.ndarray) -> tuple[float, float, float]:
    """Return (length_px, width_px, angle_deg in [-90, 90)) from 4 ordered minAreaRect corners."""
    e0 = corners[1] - corners[0]
    e1 = corners[2] - corners[1]
    l0 = float(np.hypot(e0[0], e0[1]))
    l1 = float(np.hypot(e1[0], e1[1]))
    if l0 >= l1:
        length, width, vec = l0, l1, e0
    else:
        length, width, vec = l1, l0, e1
    dx, dy = float(vec[0]), float(vec[1])
    if dx < 0.0 or (dx == 0.0 and dy < 0.0):
        dx, dy = -dx, -dy
    angle_deg = math.degrees(math.atan2(dy, dx)) if length > 0.0 else 0.0
    if angle_deg >= 90.0:
        angle_deg -= 180.0
    return length, width, angle_deg


def compute_mask_geometry(mask: np.ndarray) -> dict[str, Any] | None:
    """Derive oriented bounding box, fill/solidity, and topology diagnostics from a 2D boolean mask."""
    arr = np.asarray(mask, dtype=bool)
    if arr.ndim != 2:
        raise ValueError("mask must be two-dimensional")
    ys, xs = np.nonzero(arr)
    area_px = int(xs.size)
    if area_px == 0:
        return None
    import cv2

    height, width = arr.shape
    pts = np.column_stack((xs, ys)).astype(np.float32)
    rect = cv2.minAreaRect(pts)
    corners = cv2.boxPoints(rect).astype(float)
    length_px, width_px, angle_deg = _normalize_major_axis(corners)
    # Include the 1-pixel extent of discrete mask coordinates so a filled rect gives fill_ratio ~= 1.
    rect_area = max(1.0, (length_px + 1.0) * (width_px + 1.0))
    fill_ratio = float(np.clip(area_px / rect_area, 0.0, 1.0))

    hull = cv2.convexHull(pts)
    hull_area = float(cv2.contourArea(hull))
    # For single-row/col masks contourArea can be 0; fall back to mask area so solidity stays in (0, 1].
    solidity = float(np.clip(area_px / hull_area, 0.0, 1.0)) if hull_area >= 1.0 else 1.0

    mask_u8 = arr.astype(np.uint8)
    num_labels, _, stats, _ = cv2.connectedComponentsWithStats(mask_u8, connectivity=8)
    num_components = max(1, int(num_labels - 1))
    if num_labels > 1:
        largest_area = int(stats[1:, cv2.CC_STAT_AREA].max())
    else:
        largest_area = area_px
    largest_component_ratio = float(largest_area / max(1, area_px))

    touches_border = bool(arr[0, :].any() or arr[-1, :].any() or arr[:, 0].any() or arr[:, -1].any())
    cx = float(xs.mean())
    cy = float(ys.mean())
    ix = int(np.clip(round(cx), 0, width - 1))
    iy = int(np.clip(round(cy), 0, height - 1))
    center_in_mask = bool(arr[iy, ix])

    return {
        "oriented_box_px": {
            "cx": round(float(rect[0][0]), 1),
            "cy": round(float(rect[0][1]), 1),
            "length_px": round(length_px, 1),
            "width_px": round(width_px, 1),
            "angle_deg": round(angle_deg, 1),
            "corners_px": [[round(float(c[0]), 1), round(float(c[1]), 1)] for c in corners],
        },
        "fill_ratio": round(fill_ratio, 4),
        "solidity": round(solidity, 4),
        "num_components": num_components,
        "largest_component_ratio": round(largest_component_ratio, 4),
        "touches_border": touches_border,
        "center_in_mask": center_in_mask,
    }


@dataclass(frozen=True)
class Detection:
    """One detected or segmented candidate in pixel coordinates."""

    box_px: tuple[float, float, float, float]
    score: float
    label: str = ""
    mask: np.ndarray | None = None
    keypoints_px: np.ndarray | None = None
    object_id: str | None = None
    camera: str | None = None
    frame_id: tuple[str, int] | None = None
    rotation_deg: int | None = None
    captured_at: float | None = None
    backend: str | None = None

    def __post_init__(self) -> None:
        box = np.asarray(self.box_px, dtype=float).reshape(4)
        if not np.all(np.isfinite(box)):
            raise ValueError("detection box must be finite")
        if box[2] <= 0 or box[3] <= 0:
            raise ValueError("detection box must have positive size")
        if not np.isfinite(self.score):
            raise ValueError("detection score must be finite")
        object.__setattr__(self, "box_px", tuple(float(value) for value in box))
        if self.keypoints_px is not None:
            points = np.asarray(self.keypoints_px, dtype=float).reshape(-1, 2)
            if not len(points) or not np.all(np.isfinite(points)):
                raise ValueError("keypoints must be finite (N, 2)")
            object.__setattr__(self, "keypoints_px", points)
        if self.mask is not None:
            mask = np.asarray(self.mask, dtype=bool)
            if mask.ndim != 2:
                raise ValueError("mask must be two-dimensional")
            object.__setattr__(self, "mask", mask)

    @property
    def area_px(self) -> float:
        if self.mask is not None:
            pixels = int(np.count_nonzero(self.mask))
            if pixels > 0:
                return float(pixels)
        return float(self.box_px[2] * self.box_px[3])

    @property
    def center_px(self) -> np.ndarray:
        if self.mask is not None:
            ys, xs = np.nonzero(self.mask)
            if xs.size > 0:
                return np.array([float(xs.mean()), float(ys.mean())])
        x, y, width, height = self.box_px
        return np.array([x + width / 2.0, y + height / 2.0])

    def with_context(
        self,
        *,
        object_id: str | None = None,
        camera: str | None = None,
        frame_id: tuple[str, int] | None = None,
        rotation_deg: int | None = None,
        captured_at: float | None = None,
        backend: str | None = None,
    ) -> "Detection":
        return replace(
            self,
            object_id=self.object_id if object_id is None else object_id,
            camera=self.camera if camera is None else camera,
            frame_id=self.frame_id if frame_id is None else frame_id,
            rotation_deg=self.rotation_deg if rotation_deg is None else rotation_deg,
            captured_at=self.captured_at if captured_at is None else captured_at,
            backend=self.backend if backend is None else backend,
        )

    def to_geometry(self, image_size, captured_at: float, target_id: str,
                    *, source: str = "detector") -> TargetGeometry:
        """Convert to the servo representation, preferring the richest evidence."""
        if self.mask is not None:
            return TargetGeometry.from_mask(
                self.mask, captured_at, target_id, source=source,
                confidence=float(np.clip(self.score, 0.0, 1.0)))
        if self.keypoints_px is not None and len(self.keypoints_px) >= 4:
            hull = convex_hull(self.keypoints_px)
            quad = quad_from_points(hull)
            return TargetGeometry.from_support_points(
                quad, mean_edge_px(quad), image_size, captured_at, target_id,
                source=source, confidence=float(np.clip(self.score, 0.0, 1.0)),
                extent_name="side")
        return TargetGeometry.from_box(
            self.box_px, image_size, captured_at, target_id, source=source,
            confidence=float(np.clip(self.score, 0.0, 1.0)))

    def describe(self) -> dict[str, object]:
        cx, cy = self.center_px
        payload: dict[str, object] = {
            "label": self.label,
            "score": round(float(self.score), 4),
            "box_px": [round(float(value), 1) for value in self.box_px],
            "center_px": [round(float(cx), 1), round(float(cy), 1)],
            "area_px": round(float(self.area_px), 1),
            "has_mask": self.mask is not None,
            "has_keypoints": self.keypoints_px is not None,
        }
        if self.mask is not None:
            geom = compute_mask_geometry(self.mask)
            if geom is not None:
                payload.update(geom)
        if self.object_id is not None:
            payload["object_id"] = self.object_id
        if self.camera is not None:
            payload["camera"] = self.camera
        if self.frame_id is not None:
            payload["frame_id"] = [self.frame_id[0], int(self.frame_id[1])]
        if self.rotation_deg is not None:
            payload["rotation_deg"] = int(self.rotation_deg)
        if self.captured_at is not None:
            payload["captured_at"] = round(float(self.captured_at), 6)
        if self.backend is not None:
            payload["backend"] = self.backend
        return payload


@dataclass(frozen=True)
class Measurement:
    """Calibrated spatial estimate for a detection; never fabricates depth."""

    position_mm: tuple[float, float, float]
    frame: str
    height_source: str
    workspace_id: str
    camera: str
    label: str = ""
    object_id: str | None = None
    frame_id: tuple[str, int] | None = None
    captured_at: float | None = None
    extent_mm: tuple[float, float] | None = None
    oriented_extent_mm: dict[str, float] | None = None
    plane_height_mm: float | None = None
    plane_height_assumed: bool = False
    mask_topology: dict[str, object] | None = None
    calibration_status: str | None = None
    in_valid_region: bool | None = None
    warning: str | None = None

    def describe(self) -> dict[str, object]:
        payload: dict[str, object] = {
            "object_id": self.object_id,
            "label": self.label,
            "position_mm": [round(float(v), 2) for v in self.position_mm],
            "frame": self.frame,
            "height_source": self.height_source,
            "plane_height_mm": None if self.plane_height_mm is None else round(float(self.plane_height_mm), 2),
            "plane_height_assumed": bool(self.plane_height_assumed),
            "workspace_id": self.workspace_id,
            "camera": self.camera,
            "frame_id": None if self.frame_id is None else [self.frame_id[0], int(self.frame_id[1])],
            "captured_at": None if self.captured_at is None else round(float(self.captured_at), 6),
            "extent_mm": None if self.extent_mm is None else [round(float(v), 2) for v in self.extent_mm],
            "oriented_extent_mm": self.oriented_extent_mm,
            "mask_topology": self.mask_topology,
            "calibration_status": self.calibration_status,
            "in_valid_region": self.in_valid_region,
            "warning": self.warning,
        }
        return payload


def select_detection(detections: Sequence[Detection], policy: str = "score",
                     image_size: tuple[int, int] | None = None) -> Detection | None:
    """Pick one candidate deterministically."""
    if policy not in SELECTION_POLICIES:
        raise ValueError(f"selection policy must be one of {SELECTION_POLICIES}")
    candidates = [item for item in detections if item is not None]
    if not candidates:
        return None
    if policy == "score":
        return max(candidates, key=lambda item: (item.score, item.area_px))
    if policy == "area":
        return max(candidates, key=lambda item: (item.area_px, item.score))
    if image_size is None:
        raise ValueError("the central policy needs the image size")
    centre = np.array([image_size[0] / 2.0, image_size[1] / 2.0])
    return min(candidates,
               key=lambda item: float(np.linalg.norm(item.center_px - centre)))


@dataclass(frozen=True)
class DetectionBatch:
    """One detector answer, stamped so staleness is measurable, not guessed."""

    detections: tuple[Detection, ...]
    captured_at: float
    latency_s: float
    frame_id: int

    @property
    def age_s(self) -> float:
        import time
        return max(0.0, time.monotonic() - self.captured_at)

    def describe(self) -> dict[str, object]:
        return {
            "count": len(self.detections),
            "captured_at": round(float(self.captured_at), 6),
            "latency_s": round(float(self.latency_s), 4),
            "frame_id": int(self.frame_id),
        }


@runtime_checkable
class ObjectDetector(Protocol):
    """The surface a detector implements (local OpenCV or remote HTTP client)."""

    name: str
    latency_budget_s: float

    def detect(self, frame_rgb: np.ndarray) -> list[Detection]:
        """Return every candidate in the frame; [] is a valid answer."""
        ...

    def describe(self) -> dict[str, object]:
        """Identity for the record: name, weights/endpoint, device, input size."""
        ...

    def close(self) -> None:
        """Release resources. Must be safe to call twice."""
        ...


@runtime_checkable
class ObjectSegmenter(Protocol):
    """Promptable segmentation surface (local or remote HTTP microservice)."""

    name: str
    latency_budget_s: float

    def segment(
        self,
        frame_rgb: np.ndarray,
        *,
        text: str | None = None,
        point_px: tuple[float, float] | None = None,
        box_px: tuple[float, float, float, float] | None = None,
    ) -> list[Detection]:
        ...

    def describe(self) -> dict[str, object]:
        ...

    def close(self) -> None:
        ...
