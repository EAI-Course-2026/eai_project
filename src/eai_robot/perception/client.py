"""Thin HTTP client for the out-of-process SAM 3 perception microservice.

Heavy model dependencies stay in a separate environment (Mac MPS or AutoDL GPU);
the control environment only ships this stdlib-HTTP client. Local monotonic time
is always used for latency measurement; server timestamps are never trusted.
"""
from __future__ import annotations

import base64
import json
import os
import time
from typing import Any
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

import cv2
import numpy as np

from eai_robot.perception.contracts import (
    Detection,
    PerceptionUnavailable,
    decode_mask_rle,
)

ENV_ENDPOINT = "RUA_PERCEPTION_ENDPOINT"
ENV_TIMEOUT_S = "RUA_PERCEPTION_TIMEOUT_S"
DEFAULT_REMOTE_TIMEOUT_S = 15.0


def resolve_perception_endpoint(explicit: str | None = None) -> str | None:
    raw = explicit if explicit is not None else os.environ.get(ENV_ENDPOINT)
    url = str(raw).strip() if raw is not None else ""
    return url or None


def resolve_perception_timeout_s(explicit: float | None = None) -> float:
    if explicit is not None:
        return float(explicit)
    raw = os.environ.get(ENV_TIMEOUT_S)
    if raw is not None and raw.strip():
        return float(raw.strip())
    return DEFAULT_REMOTE_TIMEOUT_S


def _encode_rgb_jpeg(frame_rgb: np.ndarray, quality: int = 85) -> str:
    frame = np.asarray(frame_rgb)
    if frame.ndim != 3 or frame.shape[2] != 3 or frame.dtype != np.uint8:
        raise ValueError("frame must be uint8 with shape (height, width, 3) in RGB order")
    bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    ok, encoded = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    if not ok:
        raise RuntimeError("failed to encode frame as JPEG")
    return base64.b64encode(encoded.tobytes()).decode("ascii")


def _parse_detections(items: Any, *, backend: str) -> list[Detection]:
    if not isinstance(items, list):
        raise PerceptionUnavailable("malformed perception response: detections must be a list",
                                    code="perception_protocol_error")
    results: list[Detection] = []
    for item in items:
        if not isinstance(item, dict):
            raise PerceptionUnavailable("malformed detection entry",
                                        code="perception_protocol_error")
        box = item.get("box_px") or item.get("bbox_px")
        if not isinstance(box, (list, tuple)) or len(box) != 4:
            raise PerceptionUnavailable("detection missing 4-element box_px",
                                        code="perception_protocol_error")
        mask = decode_mask_rle(item["mask_rle"]) if item.get("mask_rle") is not None else None
        keypoints = item.get("keypoints_px")
        results.append(Detection(
            box_px=(float(box[0]), float(box[1]), float(box[2]), float(box[3])),
            score=float(item.get("score", 1.0)),
            label=str(item.get("label", "")),
            mask=mask,
            keypoints_px=np.asarray(keypoints, dtype=float) if keypoints is not None else None,
            backend=backend,
        ))
    return results


class HttpPerceptionClient:
    """HTTP client satisfying both :class:`ObjectDetector` and :class:`ObjectSegmenter`."""

    def __init__(
        self,
        endpoint: str,
        *,
        name: str = "http-perception",
        timeout_s: float = 5.0,
        latency_budget_s: float = 0.5,
        default_query: str | None = None,
        jpeg_quality: int = 85,
        headers: dict[str, str] | None = None,
        opener=None,
    ) -> None:
        if not endpoint or not str(endpoint).startswith(("http://", "https://")):
            raise ValueError("endpoint must start with http:// or https://")
        if timeout_s <= 0:
            raise ValueError("timeout_s must be positive")
        self.endpoint = endpoint.rstrip("/")
        self.name = name
        self.timeout_s = float(timeout_s)
        self.latency_budget_s = float(latency_budget_s)
        self.default_query = default_query
        self.jpeg_quality = int(jpeg_quality)
        self._headers = dict(headers or {})
        self._opener = opener or urlopen
        self._closed = False
        self.last_round_trip_s: float | None = None

    def _request_json(self, method: str, path: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
        if self._closed:
            raise RuntimeError("perception client is closed")
        url = self.endpoint + path
        body = None if payload is None else json.dumps(payload, allow_nan=False).encode("utf-8")
        headers = {"Accept": "application/json", **self._headers}
        if body is not None:
            headers["Content-Type"] = "application/json"
        req = Request(url, data=body, headers=headers, method=method)
        started = time.perf_counter()
        try:
            with self._opener(req, timeout=self.timeout_s) as response:
                raw = response.read()
        except TimeoutError as exc:
            raise PerceptionUnavailable(
                f"perception service {self.name!r} timed out at {url}",
                code="perception_timeout",
            ) from exc
        except HTTPError as exc:
            raise PerceptionUnavailable(
                f"perception service {self.name!r} returned HTTP {exc.code}",
                code="perception_unavailable",
            ) from exc
        except (URLError, OSError) as exc:
            reason = getattr(exc, "reason", exc)
            code = "perception_timeout" if isinstance(reason, TimeoutError) else "perception_unavailable"
            raise PerceptionUnavailable(
                f"perception service {self.name!r} unreachable at {url}: {reason}",
                code=code,
            ) from exc
        finally:
            self.last_round_trip_s = time.perf_counter() - started
        try:
            data = json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise PerceptionUnavailable(
                f"perception service {self.name!r} returned invalid JSON",
                code="perception_protocol_error",
            ) from exc
        if not isinstance(data, dict):
            raise PerceptionUnavailable(
                f"perception service {self.name!r} returned non-object JSON",
                code="perception_protocol_error",
            )
        return data

    def health(self) -> dict[str, Any]:
        return self._request_json("GET", "/health")

    def detect(
        self,
        frame_rgb: np.ndarray,
        *,
        query: str | None = None,
        threshold: float | None = None,
        max_results: int | None = None,
    ) -> list[Detection]:
        payload: dict[str, Any] = {
            "image_jpeg_b64": _encode_rgb_jpeg(frame_rgb, quality=self.jpeg_quality),
        }
        effective_query = query if query is not None else self.default_query
        if effective_query is not None:
            payload["query"] = effective_query
        if threshold is not None:
            payload["threshold"] = float(threshold)
        if max_results is not None:
            payload["max_results"] = int(max_results)
        data = self._request_json("POST", "/v1/detect", payload)
        return _parse_detections(data.get("detections", []), backend=f"http:{self.name}")

    def segment(
        self,
        frame_rgb: np.ndarray,
        *,
        text: str | None = None,
        point_px: tuple[float, float] | None = None,
        box_px: tuple[float, float, float, float] | None = None,
    ) -> list[Detection]:
        if text is None and point_px is None and box_px is None:
            raise ValueError("segment requires text, point_px, or box_px")
        payload: dict[str, Any] = {
            "image_jpeg_b64": _encode_rgb_jpeg(frame_rgb, quality=self.jpeg_quality),
        }
        if text is not None:
            payload["text"] = text
        if point_px is not None:
            payload["point_px"] = [float(point_px[0]), float(point_px[1])]
        if box_px is not None:
            payload["box_px"] = [float(v) for v in box_px]
        data = self._request_json("POST", "/v1/segment", payload)
        return _parse_detections(data.get("detections", []), backend=f"http:{self.name}")

    def describe(self) -> dict[str, object]:
        return {
            "name": self.name,
            "deployment": "http",
            "endpoint": self.endpoint,
            "timeout_s": self.timeout_s,
            "latency_budget_s": self.latency_budget_s,
        }

    def close(self) -> None:
        self._closed = True
