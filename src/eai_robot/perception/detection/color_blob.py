"""OpenCV HSV color + contour baseline detector for tabletop objects (e.g. blue cube, white box)."""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from eai_robot.perception.contracts import Detection


@dataclass(frozen=True)
class ColorPreset:
    name: str
    # Each tuple is ((h_low, s_low, v_low), (h_high, s_high, v_high)) in OpenCV HSV (H: 0..179).
    hsv_ranges: tuple[tuple[tuple[int, int, int], tuple[int, int, int]], ...]
    aliases: tuple[str, ...]


COLOR_PRESETS: dict[str, ColorPreset] = {
    "blue": ColorPreset(
        "blue",
        (((98, 155, 115), (118, 255, 255)),),
        ("blue", "蓝", "蓝色"),
    ),
    "red": ColorPreset(
        "red",
        (((0, 80, 50), (10, 255, 255)), ((170, 80, 50), (179, 255, 255))),
        ("red", "红", "红色"),
    ),
    "green": ColorPreset(
        "green",
        (((35, 60, 50), (85, 255, 255)),),
        ("green", "绿", "绿色"),
    ),
    "yellow": ColorPreset(
        "yellow",
        (((18, 80, 80), (34, 255, 255)),),
        ("yellow", "黄", "黄色"),
    ),
    "white": ColorPreset(
        "white",
        (((0, 0, 195), (179, 55, 255)),),
        ("white", "白", "白色"),
    ),
    "black": ColorPreset(
        "black",
        (((0, 0, 0), (179, 255, 65)),),
        ("black", "dark", "黑", "黑色"),
    ),
}


def resolve_color_preset(query: str) -> ColorPreset | None:
    """Match a natural-language query (English or Chinese) to a built-in color preset."""
    normalized = " ".join(query.strip().casefold().split())
    if not normalized:
        return None
    for preset in COLOR_PRESETS.values():
        if normalized == preset.name:
            return preset
    for preset in COLOR_PRESETS.values():
        if any(alias in normalized for alias in preset.aliases):
            return preset
    return None


class ColorBlobDetector:
    """Detect colored regions in RGB frames using HSV thresholding and contour filtering."""

    name = "color-blob"
    latency_budget_s = 0.03

    def __init__(
        self,
        *,
        color: str = "blue",
        label: str | None = None,
        min_area_px: float = 120.0,
        max_area_ratio: float = 0.45,
        min_solidity: float = 0.55,
        morphology_kernel: int = 5,
        max_results: int = 5,
    ) -> None:
        preset = resolve_color_preset(color)
        if preset is None:
            raise ValueError(f"unsupported color preset {color!r}; known: {sorted(COLOR_PRESETS)}")
        if min_area_px <= 0:
            raise ValueError("min_area_px must be positive")
        if not 0 < max_area_ratio <= 1.0:
            raise ValueError("max_area_ratio must be in (0, 1]")
        self.preset = preset
        self.label = label or preset.name
        self.min_area_px = float(min_area_px)
        self.max_area_ratio = float(max_area_ratio)
        self.min_solidity = float(min_solidity)
        self.max_results = max(1, int(max_results))
        k = max(3, int(morphology_kernel) | 1)
        self._kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
        self._closed = False

    def detect(self, frame_rgb: np.ndarray, *, query: str | None = None) -> list[Detection]:
        if self._closed:
            raise RuntimeError("detector is closed")
        frame = np.asarray(frame_rgb)
        if frame.ndim != 3 or frame.shape[2] != 3 or frame.dtype != np.uint8:
            raise ValueError("frame must be uint8 with shape (height, width, 3) in RGB order")
        preset = self.preset
        label = self.label
        if query is not None:
            matched = resolve_color_preset(query)
            if matched is None:
                return []
            preset = matched
            label = query.strip() or matched.name

        hsv = cv2.cvtColor(frame, cv2.COLOR_RGB2HSV)
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for low, high in preset.hsv_ranges:
            part = cv2.inRange(hsv, np.asarray(low, dtype=np.uint8), np.asarray(high, dtype=np.uint8))
            mask = cv2.bitwise_or(mask, part)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._kernel, iterations=2)

        height, width = mask.shape
        frame_area = float(height * width)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        scored: list[tuple[float, Detection]] = []
        for contour in contours:
            area = float(cv2.contourArea(contour))
            if area < self.min_area_px or (area / frame_area) > self.max_area_ratio:
                continue
            hull = cv2.convexHull(contour)
            hull_area = float(cv2.contourArea(hull))
            solidity = area / hull_area if hull_area > 0 else 0.0
            if solidity < self.min_solidity:
                continue
            x, y, w, h = cv2.boundingRect(contour)
            if w <= 0 or h <= 0:
                continue
            fill_ratio = area / float(w * h)
            score = float(np.clip(0.6 * solidity + 0.4 * fill_ratio, 0.0, 1.0))
            instance_mask = np.zeros((height, width), dtype=np.uint8)
            cv2.drawContours(instance_mask, [contour], -1, 255, thickness=cv2.FILLED)
            det = Detection(
                box_px=(float(x), float(y), float(w), float(h)),
                score=score,
                label=label,
                mask=instance_mask > 0,
                backend="opencv:color_blob",
            )
            scored.append((area * score, det))

        scored.sort(key=lambda item: item[0], reverse=True)
        return [det for _, det in scored[: self.max_results]]

    def describe(self) -> dict[str, object]:
        return {
            "name": self.name,
            "deployment": "local",
            "device": "cpu",
            "weights": None,
            "color": self.preset.name,
            "label": self.label,
            "supported_colors": sorted(COLOR_PRESETS),
            "latency_budget_s": self.latency_budget_s,
        }

    def close(self) -> None:
        self._closed = True
