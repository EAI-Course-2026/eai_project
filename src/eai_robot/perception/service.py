"""High-level perception service: find, segment, measure, things registry, and overlays."""
from __future__ import annotations

import math
from dataclasses import dataclass
from threading import RLock
import time
from typing import Any

import cv2
import numpy as np

from eai_robot.perception.contracts import (
    Detection,
    Measurement,
    ObjectDetector,
    ObjectSegmenter,
    PerceptionError,
    PerceptionUnavailable,
    compute_mask_geometry,
)
from eai_robot.perception.detection.aruco import ArucoObjectDetector
from eai_robot.perception.detection.color_blob import ColorBlobDetector, resolve_color_preset
from eai_robot.perception.detection.dark_blob import DarkBlobDetector


def decode_observation_rgb(observation: Any) -> np.ndarray:
    """Decode a CameraObservation/Snapshot JPEG or validate an RGB ndarray."""
    if isinstance(observation, np.ndarray):
        frame = np.asarray(observation)
        if frame.ndim != 3 or frame.shape[2] != 3 or frame.dtype != np.uint8:
            raise ValueError("frame must be uint8 with shape (height, width, 3) in RGB order")
        return frame
    jpeg = getattr(observation, "jpeg", None)
    if not isinstance(jpeg, (bytes, bytearray)):
        raise ValueError("observation must be an RGB ndarray or provide JPEG bytes")
    buf = np.frombuffer(jpeg, dtype=np.uint8)
    bgr = cv2.imdecode(buf, cv2.IMREAD_COLOR)
    if bgr is None:
        raise PerceptionError("failed to decode observation JPEG", code="invalid_frame")
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def annotate_detections(frame_rgb: np.ndarray, detections: list[Detection]) -> bytes:
    """Render high-contrast mask contours, oriented boxes, and label pills for VLM inspection."""
    canvas = cv2.cvtColor(np.asarray(frame_rgb, dtype=np.uint8), cv2.COLOR_RGB2BGR)
    img_h, img_w = canvas.shape[:2]
    # High-contrast BGR palette chosen to stand out on both green mats and overexposed white objects.
    palette = (
        (255, 0, 255),    # magenta
        (0, 140, 255),    # vivid orange
        (255, 255, 0),    # cyan
        (0, 220, 255),    # amber-yellow
    )
    for idx, det in enumerate(detections):
        color = palette[idx % len(palette)]
        geom = compute_mask_geometry(det.mask) if det.mask is not None else None
        if det.mask is not None and det.mask.shape == (img_h, img_w):
            tint = np.zeros_like(canvas)
            tint[det.mask] = color
            canvas = cv2.addWeighted(canvas, 1.0, tint, 0.22, 0.0)
            # RETR_CCOMP outlines both outer boundaries and inner holes of hollow/open objects.
            contours, _ = cv2.findContours(
                det.mask.astype(np.uint8), cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE
            )
            cv2.drawContours(canvas, contours, -1, (0, 0, 0), 4, lineType=cv2.LINE_AA)
            cv2.drawContours(canvas, contours, -1, color, 2, lineType=cv2.LINE_AA)

        x, y, w, h = det.box_px
        p1 = (int(round(x)), int(round(y)))
        p2 = (int(round(x + w)), int(round(y + h)))
        cv2.rectangle(canvas, p1, p2, (0, 0, 0), 2)
        cv2.rectangle(canvas, p1, p2, color, 1)

        if geom is not None:
            obox = geom["oriented_box_px"]
            corners = np.asarray(obox["corners_px"], dtype=np.int32).reshape((-1, 1, 2))
            cv2.polylines(canvas, [corners], True, (0, 0, 0), 3, lineType=cv2.LINE_AA)
            cv2.polylines(canvas, [corners], True, (255, 255, 255), 1, lineType=cv2.LINE_AA)
            ocx, ocy = float(obox["cx"]), float(obox["cy"])
            half_len = 0.45 * float(obox["length_px"])
            rad = math.radians(float(obox["angle_deg"]))
            dx, dy = math.cos(rad) * half_len, math.sin(rad) * half_len
            a1 = (int(round(ocx - dx)), int(round(ocy - dy)))
            a2 = (int(round(ocx + dx)), int(round(ocy + dy)))
            cv2.line(canvas, a1, a2, (0, 0, 0), 3, lineType=cv2.LINE_AA)
            cv2.line(canvas, a1, a2, color, 1, lineType=cv2.LINE_AA)

        cx, cy = det.center_px
        c_pt = (int(round(cx)), int(round(cy)))
        center_in_mask = True if geom is None else bool(geom["center_in_mask"])
        if center_in_mask:
            cv2.drawMarker(canvas, c_pt, (0, 0, 0), cv2.MARKER_CROSS, 16, 4)
            cv2.drawMarker(canvas, c_pt, color, cv2.MARKER_CROSS, 14, 2)
        else:
            # Hollow red ring signals that the centroid falls outside the mask (e.g. hollow/C-shape).
            cv2.circle(canvas, c_pt, 8, (0, 0, 0), 4, lineType=cv2.LINE_AA)
            cv2.circle(canvas, c_pt, 8, (0, 0, 255), 2, lineType=cv2.LINE_AA)
            cv2.drawMarker(canvas, c_pt, (0, 0, 255), cv2.MARKER_CROSS, 10, 1)

        tag = f"{det.object_id or idx}:{det.label} {det.score:.2f}"
        if geom is not None and not center_in_mask:
            tag += " [C-OUT]"
        font = cv2.FONT_HERSHEY_SIMPLEX
        scale = 0.48
        (tw, th), baseline = cv2.getTextSize(tag, font, scale, 1)
        tx = int(np.clip(p1[0], 2, max(2, img_w - tw - 8)))
        top_y = p1[1] - th - baseline - 6
        if top_y < 2:
            top_y = min(max(2, p1[1] + 2), max(2, img_h - th - baseline - 6))
        cv2.rectangle(canvas, (tx, top_y), (tx + tw + 6, top_y + th + baseline + 4), (0, 0, 0), cv2.FILLED)
        cv2.putText(canvas, tag, (tx + 3, top_y + th + 1), font, scale, color, 1, lineType=cv2.LINE_AA)

    ok, encoded = cv2.imencode(".jpg", canvas, [cv2.IMWRITE_JPEG_QUALITY, 90])
    if not ok:
        raise RuntimeError("failed to encode overlay JPEG")
    return encoded.tobytes()


@dataclass
class _ThingEntry:
    detection: Detection
    observation: Any
    stored_at: float


def _iou(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> float:
    ax1, ay1, aw, ah = a
    bx1, by1, bw, bh = b
    ax2, ay2 = ax1 + aw, ay1 + ah
    bx2, by2 = bx1 + bw, by1 + bh
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    iw, ih = max(0.0, ix2 - ix1), max(0.0, iy2 - iy1)
    inter = iw * ih
    union = aw * ah + bw * bh - inter
    return inter / union if union > 0 else 0.0


def _point_in_detection(point_px: tuple[float, float], det: Detection) -> bool:
    u, v = float(point_px[0]), float(point_px[1])
    if det.mask is not None:
        h, w = det.mask.shape
        ix, iy = int(round(u)), int(round(v))
        if 0 <= iy < h and 0 <= ix < w and bool(det.mask[iy, ix]):
            return True
    x, y, bw, bh = det.box_px
    return x <= u <= x + bw and y <= v <= y + bh


class PerceptionService:
    """Unified perception facade for Robot SDK, Harness, CLI, and MCP.

    Local OpenCV detectors run in-process by default; heavy models (SAM 3,
    Grounding DINO, VLM) are registered as out-of-process HTTP clients.
    """

    def __init__(
        self,
        *,
        backends: dict[str, Any] | None = None,
        default_detector: str | None = None,
        default_segmenter: str | None = None,
        thing_ttl_s: float = 60.0,
        max_things: int = 128,
        clock=None,
    ) -> None:
        self._lock = RLock()
        self._clock = clock or time.monotonic
        self._thing_ttl_s = float(thing_ttl_s)
        self._max_things = max(1, int(max_things))
        self._next_id = 0
        self._entries: dict[str, _ThingEntry] = {}
        self._backends: dict[str, Any] = {
            "color-blob": ColorBlobDetector(),
            "dark-blob": DarkBlobDetector(),
            "aruco": ArucoObjectDetector(),
        }
        if backends:
            self._backends.update(backends)
        self._default_detector = default_detector
        self._default_segmenter = default_segmenter

    def register_backend(self, name: str, backend: Any) -> None:
        with self._lock:
            self._backends[name] = backend

    @property
    def things(self) -> dict[str, Detection]:
        """Unexpired detections indexed by ``object_id``."""
        now = self._clock()
        with self._lock:
            expired = [oid for oid, entry in self._entries.items()
                       if (now - entry.stored_at) > self._thing_ttl_s]
            for oid in expired:
                del self._entries[oid]
            return {oid: entry.detection for oid, entry in self._entries.items()}

    def get_thing(self, object_id: str) -> tuple[Detection, Any]:
        now = self._clock()
        with self._lock:
            entry = self._entries.get(object_id)
            if entry is None:
                raise PerceptionError(f"unknown object_id: {object_id!r}", code="unknown_object")
            if (now - entry.stored_at) > self._thing_ttl_s:
                del self._entries[object_id]
                raise PerceptionError(f"object_id expired: {object_id!r}", code="stale_object")
            return entry.detection, entry.observation

    def clear_things(self) -> None:
        with self._lock:
            self._entries.clear()

    def _store(self, det: Detection, observation: Any) -> Detection:
        now = self._clock()
        camera = getattr(observation, "role", None) or det.camera
        run = getattr(observation, "run", None)
        seq = getattr(observation, "sequence", None)
        frame_id = (run, int(seq)) if run is not None and seq is not None else det.frame_id
        rotation = getattr(observation, "rotation_deg", None)
        captured_at = getattr(observation, "captured_at", None)
        if captured_at is None:
            captured_at = now
        with self._lock:
            self._next_id += 1
            oid = f"obj_{self._next_id}"
            enriched = det.with_context(
                object_id=oid,
                camera=camera,
                frame_id=frame_id,
                rotation_deg=rotation if rotation is not None else det.rotation_deg,
                captured_at=float(captured_at),
            )
            self._entries[oid] = _ThingEntry(enriched, observation, now)
            while len(self._entries) > self._max_things:
                oldest = next(iter(self._entries))
                del self._entries[oldest]
            return enriched

    def _select_detector(self, query: str, backend: str | None) -> tuple[str, Any]:
        with self._lock:
            if backend is not None:
                if backend not in self._backends:
                    raise PerceptionUnavailable(
                        f"unknown perception backend {backend!r}; available: {sorted(self._backends)}",
                        code="capability_unavailable",
                    )
                return backend, self._backends[backend]
            if self._default_detector is not None and self._default_detector in self._backends:
                return self._default_detector, self._backends[self._default_detector]
            q = query.strip().casefold()
            if "aruco" in q:
                return "aruco", self._backends["aruco"]
            if resolve_color_preset(query) is not None:
                return "color-blob", self._backends["color-blob"]
            if any(tok in q for tok in ("dark", "black ball", "黑球")):
                return "dark-blob", self._backends["dark-blob"]
            # If an external HTTP detector is registered, prefer it for open-vocabulary queries.
            for name, candidate in self._backends.items():
                if name not in ("color-blob", "dark-blob", "aruco") and isinstance(candidate, ObjectDetector):
                    return name, candidate
            return "color-blob", self._backends["color-blob"]

    def find(
        self,
        query: str,
        *,
        observation: Any = None,
        robot: Any = None,
        camera: str = "top",
        backend: str | None = None,
        max_results: int = 5,
        threshold: float | None = None,
    ) -> list[Detection]:
        """Locate objects matching ``query`` in ``observation`` (or via ``robot.look(camera)``)."""
        if not isinstance(query, str) or not query.strip():
            raise ValueError("query must be a non-empty string")
        if observation is None:
            if robot is None:
                raise ValueError("provide either observation or robot")
            observation = robot.look(camera)
        frame_rgb = decode_observation_rgb(observation)
        name, det_backend = self._select_detector(query, backend)
        limit = max(1, int(max_results))

        if isinstance(det_backend, ColorBlobDetector):
            raw = det_backend.detect(frame_rgb, query=query)
        else:
            kwargs: dict[str, Any] = {"query": query, "max_results": limit}
            if threshold is not None:
                kwargs["threshold"] = float(threshold)
            try:
                raw = det_backend.detect(frame_rgb, **kwargs)
            except TypeError:
                try:
                    raw = det_backend.detect(frame_rgb, query=query)
                except TypeError:
                    raw = det_backend.detect(frame_rgb)

        stored: list[Detection] = []
        for item in raw[:limit]:
            if item.backend is None:
                item = item.with_context(backend=name)
            stored.append(self._store(item, observation))
        return stored

    def segment(
        self,
        prompt: str | None = None,
        *,
        observation: Any = None,
        robot: Any = None,
        camera: str = "top",
        point_px: tuple[float, float] | None = None,
        box_px: tuple[float, float, float, float] | None = None,
        backend: str | None = None,
    ) -> Detection | None:
        """Segment one object via text, point, or box prompt."""
        if prompt is None and point_px is None and box_px is None:
            raise ValueError("segment requires prompt, point_px, or box_px")
        if observation is None:
            if robot is None:
                raise ValueError("provide either observation or robot")
            observation = robot.look(camera)
        frame_rgb = decode_observation_rgb(observation)

        # 1. Explicit or default ObjectSegmenter (e.g., SAM 3 HTTP microservice).
        seg_name = backend or self._default_segmenter
        if seg_name is not None:
            with self._lock:
                candidate = self._backends.get(seg_name)
            if candidate is None:
                raise PerceptionUnavailable(
                    f"unknown perception backend {seg_name!r}; available: {sorted(self._backends)}",
                    code="capability_unavailable",
                )
            if isinstance(candidate, ObjectSegmenter):
                results = candidate.segment(frame_rgb, text=prompt, point_px=point_px, box_px=box_px)
                if not results:
                    return None
                best = max(results, key=lambda d: d.score)
                return self._store(best, observation)
            if backend is not None and prompt is None:
                raise PerceptionUnavailable(
                    f"backend {seg_name!r} does not support point/box segmentation without a text color query",
                    code="capability_unavailable",
                )

        # 2. Any registered ObjectSegmenter if prompt is not a local color preset.
        if prompt is None or resolve_color_preset(prompt) is None:
            with self._lock:
                for _, candidate in self._backends.items():
                    if isinstance(candidate, ObjectSegmenter):
                        results = candidate.segment(frame_rgb, text=prompt, point_px=point_px, box_px=box_px)
                        if not results:
                            return None
                        best = max(results, key=lambda d: d.score)
                        return self._store(best, observation)

        # 3. Local OpenCV mask-backed fallback when a color query is given.
        if prompt is not None and resolve_color_preset(prompt) is not None:
            candidates = self.find(prompt, observation=observation, backend="color-blob", max_results=10)
            if not candidates:
                return None
            if point_px is not None:
                hits = [c for c in candidates if _point_in_detection(point_px, c)]
                return hits[0] if hits else None
            if box_px is not None:
                best = max(candidates, key=lambda c: _iou(box_px, c.box_px))
                return best if _iou(box_px, best.box_px) > 0.0 else None
            return candidates[0]

        raise PerceptionUnavailable(
            "point/box/open-vocabulary segmentation requires a registered ObjectSegmenter "
            "(for example an HTTP SAM 3 service)",
            code="capability_unavailable",
        )

    def measure(
        self,
        target: Detection | str,
        *,
        robot: Any = None,
        workstation: Any = None,
        observation: Any = None,
        plane_height_mm: float | None = None,
        surface: str = "mat",
        frame: str = "base_B",
        allow_outside_valid_region: bool = True,
    ) -> Measurement:
        """Convert a detection or ``object_id`` into a calibrated 3D position on a known plane.

        Never fabricates depth: when ``plane_height_mm`` is omitted, projects onto
        ``surface`` at +0 mm and records ``height_source="plane:<surface>+0mm"``.
        """
        stored_obs = None
        if isinstance(target, str):
            detection, stored_obs = self.get_thing(target)
        elif isinstance(target, Detection):
            detection = target
            if detection.object_id is not None:
                try:
                    _, stored_obs = self.get_thing(detection.object_id)
                except PerceptionError:
                    stored_obs = None
        else:
            raise TypeError("target must be a Detection or object_id string")

        obs = observation if observation is not None else stored_obs
        center = tuple(float(v) for v in detection.center_px)
        camera_name = getattr(obs, "role", None) or detection.camera or "top"

        if robot is not None:
            point = robot.to_world(
                center,
                observation=obs if getattr(obs, "jpeg", None) is not None else None,
                camera=None if getattr(obs, "jpeg", None) is not None else camera_name,
                surface=surface,
                plane_height_mm=plane_height_mm,
                frame=frame,
                allow_outside_valid_region=allow_outside_valid_region,
            )
            station = getattr(robot, "workstation", None)
        elif workstation is not None:
            from eai_robot.robot.projection import unproject
            point = unproject(
                workstation,
                center,
                observation=obs if getattr(obs, "jpeg", None) is not None else None,
                camera=None if getattr(obs, "jpeg", None) is not None else camera_name,
                surface=surface,
                plane_height_mm=plane_height_mm,
                frame=frame,
                allow_outside_valid_region=allow_outside_valid_region,
            )
            station = workstation
        else:
            raise ValueError("measure requires robot or workstation")

        used_depth = "depth" in str(point.source)
        height = None if used_depth else (0.0 if plane_height_mm is None else float(plane_height_mm))
        height_assumed = plane_height_mm is None and not used_depth
        height_source = str(point.source) if used_depth else f"plane:{surface}+{height:g}mm"

        # Compute mask topology and project both axis-aligned and oriented extents onto the plane.
        geom = compute_mask_geometry(detection.mask) if detection.mask is not None else None
        mask_topology = None
        if geom is not None:
            mask_topology = {
                k: geom[k]
                for k in ("fill_ratio", "solidity", "num_components",
                          "largest_component_ratio", "touches_border", "center_in_mask")
            }

        extent_mm = self._estimate_planar_extent_mm(
            detection, obs, camera_name, surface, height, frame,
            robot=robot, workstation=station,
            allow_outside_valid_region=allow_outside_valid_region,
        )
        oriented_extent_mm = self._estimate_oriented_extent_mm(
            geom, obs, camera_name, surface, height, frame,
            robot=robot, workstation=station,
            allow_outside_valid_region=allow_outside_valid_region,
        ) if geom is not None else None

        # Read calibration metadata from Point or workstation camera spec.
        cal_status = getattr(point, "calibration_status", None)
        if cal_status is None and station is not None and hasattr(station, "camera"):
            try:
                cal_status = getattr(station.camera(camera_name), "status", None)
            except Exception:
                cal_status = None
        in_region = getattr(point, "in_valid_region", None)
        warnings: list[str] = []
        base_warning = getattr(point, "warning", None)
        if base_warning:
            warnings.append(str(base_warning))
        if station is not None and in_region is None and hasattr(station, "check_valid_region"):
            try:
                surface_frame = station.surface_frame(surface)
                local_m = np.asarray(point.xyz_mm, dtype=float) / 1000.0
                if frame != surface_frame:
                    tf = station.frame_transform(surface_frame, frame)
                    local_m = tf[:3, :3] @ local_m + tf[:3, 3]
                station.check_valid_region(frame, surface_frame, local_m)
                in_region = True
            except Exception as exc:
                in_region = False
                warnings.append(str(exc))

        if height_assumed:
            warnings.append(
                f"plane_height_mm omitted; projected onto {surface}+0mm (no depth camera; raised objects suffer parallax)"
            )
        if cal_status and str(cal_status) != "verified":
            warnings.append(f"camera {camera_name!r} calibration status is {cal_status!r} (not verified)")
        if mask_topology is not None:
            if not mask_topology["center_in_mask"]:
                warnings.append("mask centroid falls outside mask (hollow or concave shape)")
            if mask_topology["touches_border"]:
                warnings.append("mask touches image border (object may be truncated)")
            if mask_topology["num_components"] > 1 and mask_topology["largest_component_ratio"] < 0.98:
                warnings.append(f"mask has {mask_topology['num_components']} connected components")

        return Measurement(
            position_mm=point.xyz_mm,
            frame=point.frame,
            height_source=height_source,
            workspace_id=point.workspace_id,
            camera=point.camera,
            label=detection.label,
            object_id=detection.object_id,
            frame_id=point.frame_id or detection.frame_id,
            captured_at=detection.captured_at,
            extent_mm=extent_mm,
            oriented_extent_mm=oriented_extent_mm,
            plane_height_mm=height,
            plane_height_assumed=height_assumed,
            mask_topology=mask_topology,
            calibration_status=cal_status,
            in_valid_region=in_region,
            warning="; ".join(warnings) if warnings else None,
        )

    def _estimate_oriented_extent_mm(
        self,
        geom: dict[str, Any],
        obs: Any,
        camera_name: str,
        surface: str,
        height: float | None,
        frame: str,
        *,
        robot: Any,
        workstation: Any,
        allow_outside_valid_region: bool,
    ) -> dict[str, float] | None:
        corners = geom["oriented_box_px"]["corners_px"]
        use_obs = obs if getattr(obs, "jpeg", None) is not None else None
        cam = None if use_obs is not None else camera_name
        try:
            pts = []
            for px in corners:
                if robot is not None:
                    p = robot.to_world(
                        (float(px[0]), float(px[1])), observation=use_obs, camera=cam,
                        surface=surface, plane_height_mm=height, frame=frame,
                        allow_outside_valid_region=allow_outside_valid_region,
                    )
                else:
                    from eai_robot.robot.projection import unproject
                    p = unproject(
                        workstation, (float(px[0]), float(px[1])), observation=use_obs, camera=cam,
                        surface=surface, plane_height_mm=height, frame=frame,
                        allow_outside_valid_region=allow_outside_valid_region,
                    )
                pts.append(np.asarray(p.xyz_mm, dtype=float))
            v0 = pts[1] - pts[0]
            v1 = pts[2] - pts[1]
            l0 = float(np.linalg.norm(v0))
            l1 = float(np.linalg.norm(v1))
            if l0 >= l1:
                length_mm, width_mm, major = l0, l1, v0
            else:
                length_mm, width_mm, major = l1, l0, v1
            dx, dy = float(major[0]), float(major[1])
            if dx < 0.0 or (dx == 0.0 and dy < 0.0):
                dx, dy = -dx, -dy
            yaw_deg = math.degrees(math.atan2(dy, dx)) if length_mm > 0.0 else 0.0
            if yaw_deg >= 90.0:
                yaw_deg -= 180.0
            return {
                "length_mm": round(length_mm, 2),
                "width_mm": round(width_mm, 2),
                "yaw_deg": round(yaw_deg, 1),
            }
        except Exception:
            return None

    def _estimate_planar_extent_mm(
        self,
        detection: Detection,
        obs: Any,
        camera_name: str,
        surface: str,
        height: float,
        frame: str,
        *,
        robot: Any,
        workstation: Any,
        allow_outside_valid_region: bool,
    ) -> tuple[float, float] | None:
        x, y, w, h = detection.box_px
        cx, cy = x + w / 2.0, y + h / 2.0
        probes = ((x, cy), (x + w, cy), (cx, y), (cx, y + h))
        use_obs = obs if getattr(obs, "jpeg", None) is not None else None
        cam = None if use_obs is not None else camera_name
        try:
            pts = []
            for px in probes:
                if robot is not None:
                    p = robot.to_world(
                        px, observation=use_obs, camera=cam, surface=surface,
                        plane_height_mm=height, frame=frame,
                        allow_outside_valid_region=allow_outside_valid_region,
                    )
                else:
                    from eai_robot.robot.projection import unproject
                    p = unproject(
                        workstation, px, observation=use_obs, camera=cam, surface=surface,
                        plane_height_mm=height, frame=frame,
                        allow_outside_valid_region=allow_outside_valid_region,
                    )
                pts.append(np.asarray(p.xyz_mm, dtype=float))
            width_mm = float(np.linalg.norm(pts[1] - pts[0]))
            height_mm = float(np.linalg.norm(pts[3] - pts[2]))
            return (round(width_mm, 2), round(height_mm, 2))
        except Exception:
            return None

    def describe(self) -> dict[str, object]:
        with self._lock:
            backends = {}
            for name, backend in self._backends.items():
                backends[name] = backend.describe() if hasattr(backend, "describe") else {"name": name}
            return {
                "primitives": ["find", "segment", "measure"],
                "default_detector": self._default_detector or "auto(local-opencv)",
                "default_segmenter": self._default_segmenter,
                "backends": backends,
                "active_things": len(self._entries),
            }

    def close(self) -> None:
        with self._lock:
            for backend in self._backends.values():
                if hasattr(backend, "close"):
                    try:
                        backend.close()
                    except Exception:
                        pass
            self._entries.clear()
