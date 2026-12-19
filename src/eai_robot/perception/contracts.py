"""Unified perception contracts: detections, masks, spatial measurements, and protocols."""
from __future__ import annotations

from dataclasses import dataclass, replace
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
            "workspace_id": self.workspace_id,
            "camera": self.camera,
            "frame_id": None if self.frame_id is None else [self.frame_id[0], int(self.frame_id[1])],
            "captured_at": None if self.captured_at is None else round(float(self.captured_at), 6),
            "extent_mm": None if self.extent_mm is None else [round(float(v), 2) for v in self.extent_mm],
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
