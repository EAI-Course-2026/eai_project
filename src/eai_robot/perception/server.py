"""Thin stdlib HTTP perception microservice (Mac MPS or AutoDL RTX 4090).

Exposes:
- ``GET /health``        -> backend identity, device, capabilities, memory usage
- ``POST /v1/detect``    -> ``{"image_jpeg_b64", "query", ...}`` -> ``{"detections", "inference_s"}``
- ``POST /v1/segment``   -> ``{"image_jpeg_b64", "text"|"point_px"|"box_px"}`` -> ``{"detections", "inference_s"}``

Uses only Python's standard ``http.server`` so the root control environment stays
free of heavy web or model dependencies. Launch ``--backend sam3`` from an
isolated environment with either ``transformers>=5`` (``Sam3Model`` / local HF
snapshot) or ``facebookresearch/sam3`` installed.
"""
from __future__ import annotations

import argparse
import base64
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import resource
import sys
from threading import Lock
import time
from typing import Any
from urllib.parse import urlsplit

import cv2
import numpy as np

from eai_robot.perception.contracts import Detection, ObjectSegmenter, encode_mask_rle
from eai_robot.perception.detection.color_blob import ColorBlobDetector

MAX_REQUEST_BYTES = 8 * 1024 * 1024


def _process_memory_mb() -> dict[str, float | None]:
    """Best-effort current RSS and peak RSS in MiB without extra dependencies."""
    rss_mb: float | None = None
    try:
        import psutil
        rss_mb = round(psutil.Process(os.getpid()).memory_info().rss / (1024 * 1024), 1)
    except Exception:
        pass
    ru_maxrss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    # macOS reports ru_maxrss in bytes; Linux reports KiB.
    divisor = (1024 * 1024) if sys.platform == "darwin" else 1024
    peak_rss_mb = round(float(ru_maxrss) / divisor, 1)
    return {"rss_mb": rss_mb, "peak_rss_mb": peak_rss_mb}


def _torch_memory_mb(torch_mod: Any, device: str) -> dict[str, float | None]:
    info: dict[str, float | None] = {"allocated_mb": None, "reserved_mb": None}
    try:
        if device == "cuda" and torch_mod.cuda.is_available():
            info["allocated_mb"] = round(torch_mod.cuda.memory_allocated() / (1024 * 1024), 1)
            info["reserved_mb"] = round(torch_mod.cuda.memory_reserved() / (1024 * 1024), 1)
        elif device == "mps" and getattr(torch_mod, "mps", None) is not None:
            if hasattr(torch_mod.mps, "current_allocated_memory"):
                info["allocated_mb"] = round(torch_mod.mps.current_allocated_memory() / (1024 * 1024), 1)
            if hasattr(torch_mod.mps, "driver_allocated_memory"):
                info["reserved_mb"] = round(torch_mod.mps.driver_allocated_memory() / (1024 * 1024), 1)
    except Exception:
        pass
    return info


def _box_xywh_to_norm_cxcywh(
    box_px: tuple[float, float, float, float],
    width: int,
    height: int,
) -> list[float]:
    """Convert pixel ``(x, y, w, h)`` to SAM 3 normalized ``[cx, cy, w, h]`` in ``[0, 1]``."""
    w_img = max(1.0, float(width))
    h_img = max(1.0, float(height))
    x, y, bw, bh = [float(v) for v in box_px]
    cx = (x + bw * 0.5) / w_img
    cy = (y + bh * 0.5) / h_img
    nw = max(1e-4, bw / w_img)
    nh = max(1e-4, bh / h_img)
    return [
        float(min(max(cx, 0.0), 1.0)),
        float(min(max(cy, 0.0), 1.0)),
        float(min(nw, 1.0)),
        float(min(nh, 1.0)),
    ]


def _point_to_norm_cxcywh(
    point_px: tuple[float, float],
    width: int,
    height: int,
    half_box_px: float = 4.0,
) -> list[float]:
    u, v = float(point_px[0]), float(point_px[1])
    x0 = max(0.0, u - half_box_px)
    y0 = max(0.0, v - half_box_px)
    x1 = min(float(width), u + half_box_px)
    y1 = min(float(height), v + half_box_px)
    return _box_xywh_to_norm_cxcywh((x0, y0, max(1.0, x1 - x0), max(1.0, y1 - y0)), width, height)


def _decode_jpeg_b64(data_b64: str) -> np.ndarray:
    raw = base64.b64decode(data_b64.encode("ascii"))
    buf = np.frombuffer(raw, dtype=np.uint8)
    bgr = cv2.imdecode(buf, cv2.IMREAD_COLOR)
    if bgr is None:
        raise ValueError("invalid JPEG image payload")
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def _serialize_detection(det: Detection) -> dict[str, Any]:
    payload: dict[str, Any] = {
        "label": det.label,
        "score": round(float(det.score), 4),
        "box_px": [round(float(v), 2) for v in det.box_px],
    }
    if det.mask is not None:
        payload["mask_rle"] = encode_mask_rle(det.mask)
    if det.keypoints_px is not None:
        payload["keypoints_px"] = det.keypoints_px.tolist()
    return payload


def _call_detect(backend: Any, frame_rgb: np.ndarray, *, query: str | None, threshold: float | None) -> list[Detection]:
    kwargs: dict[str, Any] = {}
    if query is not None:
        kwargs["query"] = query
    if threshold is not None:
        kwargs["threshold"] = float(threshold)
    try:
        return backend.detect(frame_rgb, **kwargs)
    except TypeError:
        if "threshold" in kwargs:
            kwargs.pop("threshold")
            try:
                return backend.detect(frame_rgb, **kwargs)
            except TypeError:
                pass
        return backend.detect(frame_rgb)


def _call_segment(
    backend: Any,
    frame_rgb: np.ndarray,
    *,
    text: str | None,
    point_px: tuple[float, float] | None,
    box_px: tuple[float, float, float, float] | None,
    threshold: float | None,
) -> list[Detection]:
    kwargs: dict[str, Any] = {"text": text, "point_px": point_px, "box_px": box_px}
    if threshold is not None:
        kwargs["threshold"] = float(threshold)
    try:
        return backend.segment(frame_rgb, **kwargs)
    except TypeError:
        kwargs.pop("threshold", None)
        return backend.segment(frame_rgb, **kwargs)


def handle_perception_request(
    backend: Any,
    method: str,
    path: str,
    body: dict[str, Any] | None = None,
    *,
    lock: Lock | None = None,
) -> tuple[int, dict[str, Any]]:
    """Pure protocol handler (testable without opening a socket)."""
    route = urlsplit(path).path
    if method == "GET" and route == "/health":
        info = backend.describe() if hasattr(backend, "describe") else {"name": str(backend)}
        memory = dict(_process_memory_mb())
        if hasattr(backend, "memory_stats"):
            memory.update(backend.memory_stats())
        return 200, {
            "status": "ok",
            "pid": os.getpid(),
            "backend": info,
            "supports_segment": isinstance(backend, ObjectSegmenter),
            "memory": memory,
        }

    if method == "POST" and route in ("/v1/detect", "/v1/segment"):
        if not isinstance(body, dict) or not isinstance(body.get("image_jpeg_b64"), str):
            return 400, {"error": "image_jpeg_b64 is required"}
        try:
            frame_rgb = _decode_jpeg_b64(body["image_jpeg_b64"])
        except Exception as exc:
            return 400, {"error": f"invalid image: {exc}"}

        raw_threshold = body.get("threshold")
        threshold = float(raw_threshold) if raw_threshold is not None else None
        started = time.perf_counter()
        try:
            if lock is not None:
                lock.acquire()
            try:
                if route == "/v1/detect":
                    query = body.get("query")
                    dets = _call_detect(backend, frame_rgb, query=query, threshold=threshold)
                    max_results = body.get("max_results")
                    if max_results is not None:
                        dets = dets[: max(1, int(max_results))]
                else:
                    if isinstance(backend, ObjectSegmenter):
                        point_px = tuple(body["point_px"]) if body.get("point_px") is not None else None
                        box_px = tuple(body["box_px"]) if body.get("box_px") is not None else None
                        dets = _call_segment(
                            backend,
                            frame_rgb,
                            text=body.get("text"),
                            point_px=point_px,
                            box_px=box_px,
                            threshold=threshold,
                        )
                    elif isinstance(backend, ColorBlobDetector) and body.get("text"):
                        dets = backend.detect(frame_rgb, query=str(body["text"]))
                    else:
                        return 400, {"error": "configured backend does not support /v1/segment"}
            finally:
                if lock is not None:
                    lock.release()
        except Exception as exc:
            return 500, {"error": f"{type(exc).__name__}: {exc}"}

        elapsed = round(time.perf_counter() - started, 4)
        return 200, {
            "detections": [_serialize_detection(d) for d in dets],
            "inference_s": elapsed,
        }

    return 404, {"error": f"unknown endpoint {method} {route}"}


def make_perception_server(backend: Any, host: str = "127.0.0.1", port: int = 8100) -> ThreadingHTTPServer:
    inference_lock = Lock()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, code: int, payload: dict[str, Any]) -> None:
            raw = json.dumps(payload, ensure_ascii=False, allow_nan=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self):
            code, payload = handle_perception_request(backend, "GET", self.path, lock=inference_lock)
            self._send(code, payload)

        def do_POST(self):
            length = int(self.headers.get("Content-Length", "0"))
            if length <= 0 or length > MAX_REQUEST_BYTES:
                self._send(413, {"error": "invalid content length"})
                return
            try:
                body = json.loads(self.rfile.read(length).decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._send(400, {"error": "invalid JSON"})
                return
            code, payload = handle_perception_request(backend, "POST", self.path, body, lock=inference_lock)
            self._send(code, payload)

    server = ThreadingHTTPServer((host, int(port)), Handler)
    server.daemon_threads = True
    return server


def _extract_detections(
    masks_np: Any,
    boxes_np: Any,
    scores_np: Any,
    *,
    label: str,
    threshold: float,
    backend_tag: str = "http:sam3",
) -> list[Detection]:
    if masks_np is None or scores_np is None:
        return []
    scores_arr = np.asarray(scores_np, dtype=float).reshape(-1)
    if scores_arr.size == 0:
        return []
    masks_arr = np.asarray(masks_np)
    boxes_arr = np.asarray(boxes_np, dtype=float) if boxes_np is not None else None
    results: list[Detection] = []
    for idx in np.argsort(-scores_arr):
        score = float(scores_arr[idx])
        if score < threshold:
            continue
        mask = np.asarray(masks_arr[idx]).squeeze() > 0.5
        if mask.ndim != 2 or not np.any(mask):
            continue
        if boxes_arr is not None and len(boxes_arr) > idx:
            x0, y0, x1, y1 = [float(v) for v in boxes_arr[idx]]
            box_px = (x0, y0, max(1.0, x1 - x0), max(1.0, y1 - y0))
        else:
            ys, xs = np.nonzero(mask)
            x0, y0 = float(xs.min()), float(ys.min())
            box_px = (x0, y0, max(1.0, float(xs.max() - x0 + 1)), max(1.0, float(ys.max() - y0 + 1)))
        results.append(Detection(
            box_px=box_px,
            score=score,
            label=label,
            mask=mask,
            backend=backend_tag,
        ))
    return results


def _resolve_torch_dtype(torch_mod: Any, dtype_pref: str, device: str):
    if dtype_pref == "auto":
        if device == "cuda":
            return torch_mod.bfloat16
        if device == "mps":
            return torch_mod.float16
        return torch_mod.float32
    mapping = {
        "float32": torch_mod.float32,
        "float16": torch_mod.float16,
        "bfloat16": torch_mod.bfloat16,
    }
    if dtype_pref not in mapping:
        raise ValueError(f"unsupported dtype {dtype_pref!r}; expected auto|float32|float16|bfloat16")
    return mapping[dtype_pref]


class Sam3HfBackend:
    """SAM 3 backend using Hugging Face ``transformers`` with vision-embed caching.

    When loading a full ``Sam3VideoModel`` snapshot (which includes the 19.5M-param
    tracker neck/prompt-encoder/mask-decoder alongside the 840.4M detector),
    ``point_px`` prompts run through the interactive SAM point decoder on the
    **cached** vision features instead of converting the point into an 8x8 px box.
    """

    name = "sam3"
    latency_budget_s = 0.35

    def __init__(
        self,
        *,
        device: str = "auto",
        checkpoint: str | None = None,
        confidence_threshold: float = 0.35,
        dtype: str = "auto",
        local_files_only: bool = True,
        empty_cache: bool | None = None,
        enable_tracker_points: bool = True,
    ) -> None:
        from PIL import Image
        import torch
        from transformers import Sam3Model, Sam3Processor

        from eai_robot.perception.spec import resolve_device

        self._pil_image = Image
        self._torch = torch
        self.device = resolve_device(device)
        self._dtype = _resolve_torch_dtype(torch, dtype, self.device)
        self.dtype_name = str(self._dtype).replace("torch.", "")
        self.checkpoint = checkpoint or "facebook/sam3"
        self.confidence_threshold = float(confidence_threshold)
        self.local_files_only = bool(local_files_only)
        # Reclaim MPS driver cache by default so repeated calls do not balloon past 8 GB.
        self.empty_cache = (self.device == "mps") if empty_cache is None else bool(empty_cache)
        self._vision_cache: dict[str, Any] | None = None
        self.vision_cache_hits = 0
        self.vision_cache_misses = 0
        self.tracker_ready = False
        self._tracker_model = None
        self._tracker_neck = None
        self._video_model = None

        started = time.perf_counter()
        self._processor = Sam3Processor.from_pretrained(
            self.checkpoint, local_files_only=self.local_files_only
        )
        loaded_video = False
        if enable_tracker_points and hasattr(__import__("transformers"), "Sam3VideoModel"):
            try:
                from transformers import Sam3VideoModel
                cfg_path = Path(self.checkpoint) / "config.json"
                is_video_cfg = False
                if cfg_path.is_file():
                    cfg = json.loads(cfg_path.read_text(encoding="utf-8"))
                    is_video_cfg = "Sam3VideoModel" in (cfg.get("architectures") or []) or "tracker_config" in cfg
                if is_video_cfg:
                    vmodel = Sam3VideoModel.from_pretrained(
                        self.checkpoint,
                        dtype=self._dtype,
                        local_files_only=self.local_files_only,
                    ).to(self.device)
                    vmodel.eval()
                    self._video_model = vmodel
                    self._model = vmodel.detector_model
                    self._tracker_model = vmodel.tracker_model
                    self._tracker_neck = vmodel.tracker_neck
                    self.tracker_ready = True
                    loaded_video = True
            except Exception:
                loaded_video = False
        if not loaded_video:
            self._model = Sam3Model.from_pretrained(
                self.checkpoint,
                dtype=self._dtype,
                local_files_only=self.local_files_only,
            ).to(self.device)
            self._model.eval()
        self._maybe_empty_cache()
        self.load_s = round(time.perf_counter() - started, 3)

    def _maybe_empty_cache(self) -> None:
        if not self.empty_cache:
            return
        if self.device == "mps" and getattr(self._torch, "mps", None) is not None:
            if hasattr(self._torch.mps, "empty_cache"):
                self._torch.mps.empty_cache()
        elif self.device == "cuda" and self._torch.cuda.is_available():
            self._torch.cuda.empty_cache()

    def _frame_digest(self, arr: np.ndarray) -> str:
        hasher = hashlib.blake2b(digest_size=16)
        hasher.update(str(arr.shape).encode("ascii"))
        hasher.update(np.ascontiguousarray(arr).tobytes())
        return hasher.hexdigest()

    def _get_or_encode_vision(self, arr: np.ndarray, image: Any) -> dict[str, Any]:
        digest = self._frame_digest(arr)
        if self._vision_cache is not None and self._vision_cache["digest"] == digest:
            self.vision_cache_hits += 1
            return self._vision_cache
        self.vision_cache_misses += 1
        img_inputs = self._to_device(self._processor(images=image, return_tensors="pt"))
        with self._torch.inference_mode():
            vision_embeds = self._model.get_vision_features(pixel_values=img_inputs["pixel_values"])
        height, width = arr.shape[:2]
        orig_sizes = img_inputs.get("original_sizes")
        target_sizes = orig_sizes.detach().cpu().tolist() if orig_sizes is not None else [(height, width)]
        self._vision_cache = {
            "digest": digest,
            "vision_embeds": vision_embeds,
            "target_sizes": target_sizes,
            "original_sizes": orig_sizes,
            "height": height,
            "width": width,
            "tracker_feats": None,
        }
        return self._vision_cache

    def _to_device(self, inputs: dict[str, Any]) -> dict[str, Any]:
        moved: dict[str, Any] = {}
        for key, value in inputs.items():
            if self._torch.is_tensor(value):
                if value.is_floating_point():
                    moved[key] = value.to(self.device, dtype=self._dtype)
                else:
                    moved[key] = value.to(self.device)
            else:
                moved[key] = value
        return moved

    def _segment_point_with_tracker(
        self,
        cache: dict[str, Any],
        point_px: tuple[float, float],
        *,
        threshold: float,
    ) -> list[Detection]:
        torch = self._torch
        f_mod = torch.nn.functional
        height, width = cache["height"], cache["width"]
        tracker = self._tracker_model
        if cache["tracker_feats"] is None:
            with torch.inference_mode():
                hidden_states = cache["vision_embeds"].last_hidden_state
                batch_size = hidden_states.shape[0]
                emb_h, emb_w = tracker.prompt_encoder.image_embedding_size
                spatial = hidden_states.view(batch_size, emb_h, emb_w, -1).permute(0, 3, 1, 2)
                fpn_hidden, _ = self._tracker_neck(spatial)
                feat_maps = list(fpn_hidden[:-1])
                feat_maps[0] = tracker.mask_decoder.conv_s0(feat_maps[0])
                feat_maps[1] = tracker.mask_decoder.conv_s1(feat_maps[1])
                pos_wide = tracker.get_image_wide_positional_embeddings().to(
                    device=self.device, dtype=self._dtype
                )
                # Mask decoder expects NCHW tensors and tracker's image-wide positional encoding.
                cache["tracker_feats"] = (feat_maps, pos_wide)
        feat_maps, pos_emb = cache["tracker_feats"]

        # Map image pixel (u, v) into tracker prompt_encoder input_image_size coordinates.
        raw_in = tracker.prompt_encoder.input_image_size
        in_h, in_w = (int(raw_in), int(raw_in)) if isinstance(raw_in, (int, float)) else (int(raw_in[0]), int(raw_in[1]))
        u, v = float(point_px[0]), float(point_px[1])
        scaled_u = u * (float(in_w) / max(1.0, float(width)))
        scaled_v = v * (float(in_h) / max(1.0, float(height)))
        pts = torch.tensor([[[[scaled_u, scaled_v]]]], device=self.device, dtype=self._dtype)
        labels = torch.tensor([[[1]]], device=self.device, dtype=torch.int64)

        with torch.inference_mode():
            sparse_emb, dense_emb = tracker.prompt_encoder(
                input_points=pts,
                input_labels=labels,
                input_boxes=None,
                input_masks=None,
            )
            low_res_masks, iou_scores, _, _ = tracker.mask_decoder(
                image_embeddings=feat_maps[-1],
                image_positional_embeddings=pos_emb,
                sparse_prompt_embeddings=sparse_emb,
                dense_prompt_embeddings=dense_emb,
                multimask_output=True,
                high_resolution_features=feat_maps[:-1],
            )
            scores_np = iou_scores.detach().float().cpu().numpy().reshape(-1)
            masks_t = low_res_masks.reshape(-1, low_res_masks.shape[-2], low_res_masks.shape[-1])
            best_idx = int(np.argmax(scores_np))
            best_score = float(scores_np[best_idx])
            if best_score < threshold:
                return []
            best_mask = masks_t[best_idx:best_idx + 1].unsqueeze(0).float()
            up_mask = f_mod.interpolate(
                best_mask, size=(height, width), mode="bilinear", align_corners=False
            )[0, 0]
            mask_np = (up_mask.detach().cpu().numpy() > 0.0)
        if not np.any(mask_np):
            return []
        return _extract_detections(
            mask_np[None, ...], None, np.asarray([best_score], dtype=float),
            label="point_prompt", threshold=threshold, backend_tag="http:sam3",
        )

    def detect(
        self,
        frame_rgb: np.ndarray,
        *,
        query: str | None = None,
        threshold: float | None = None,
    ) -> list[Detection]:
        prompt = (query or "").strip()
        if not prompt:
            return []
        return self.segment(frame_rgb, text=prompt, threshold=threshold)

    def segment(
        self,
        frame_rgb: np.ndarray,
        *,
        text: str | None = None,
        point_px: tuple[float, float] | None = None,
        box_px: tuple[float, float, float, float] | None = None,
        threshold: float | None = None,
    ) -> list[Detection]:
        arr = np.asarray(frame_rgb, dtype=np.uint8)
        height, width = arr.shape[:2]
        image = self._pil_image.fromarray(arr)
        effective_threshold = self.confidence_threshold if threshold is None else float(threshold)
        try:
            cache = self._get_or_encode_vision(arr, image)
            if point_px is not None and text is None and box_px is None and self.tracker_ready:
                return self._segment_point_with_tracker(cache, point_px, threshold=effective_threshold)

            prompt_kwargs: dict[str, Any] = {"return_tensors": "pt"}
            if text is not None and text.strip():
                prompt_kwargs["text"] = text.strip()
                label = text.strip()
            elif box_px is not None:
                x, y, w, h = [float(v) for v in box_px]
                prompt_kwargs["original_sizes"] = [[height, width]]
                prompt_kwargs["input_boxes"] = [[[x, y, x + w, y + h]]]
                prompt_kwargs["input_boxes_labels"] = [[1]]
                label = "box_prompt"
            elif point_px is not None:
                u, v = float(point_px[0]), float(point_px[1])
                x0, y0 = max(0.0, u - 4.0), max(0.0, v - 4.0)
                x1, y1 = min(float(width), u + 4.0), min(float(height), v + 4.0)
                prompt_kwargs["original_sizes"] = [[height, width]]
                prompt_kwargs["input_boxes"] = [[[x0, y0, x1, y1]]]
                prompt_kwargs["input_boxes_labels"] = [[1]]
                label = "point_prompt"
            else:
                raise ValueError("SAM 3 requires text, box_px, or point_px")

            prompt_inputs = self._to_device(self._processor(**prompt_kwargs))
            # Drop original_sizes before model.forward (only used by processor/post-process).
            prompt_inputs.pop("original_sizes", None)
            with self._torch.inference_mode():
                outputs = self._model(vision_embeds=cache["vision_embeds"], **prompt_inputs)
            post = self._processor.post_process_instance_segmentation(
                outputs,
                threshold=effective_threshold,
                mask_threshold=0.5,
                target_sizes=cache["target_sizes"],
            )[0]
            masks = post["masks"].detach().cpu().numpy()
            boxes = post["boxes"].detach().float().cpu().numpy()
            scores = post["scores"].detach().float().cpu().numpy()
            return _extract_detections(
                masks, boxes, scores, label=label, threshold=effective_threshold, backend_tag="http:sam3"
            )
        finally:
            self._maybe_empty_cache()

    def memory_stats(self) -> dict[str, float | None]:
        return _torch_memory_mb(self._torch, self.device)

    def describe(self) -> dict[str, object]:
        return {
            "name": self.name,
            "impl": "transformers",
            "deployment": "http",
            "device": self.device,
            "dtype": self.dtype_name,
            "checkpoint": self.checkpoint,
            "confidence_threshold": self.confidence_threshold,
            "load_s": self.load_s,
            "latency_budget_s": self.latency_budget_s,
            "empty_cache": self.empty_cache,
            "tracker_ready": self.tracker_ready,
            "vision_cache_hits": self.vision_cache_hits,
            "vision_cache_misses": self.vision_cache_misses,
        }

    def close(self) -> None:
        self._vision_cache = None


class Sam3Backend:
    """Lazy-loaded ``facebookresearch/sam3`` backend satisfying ObjectDetector and ObjectSegmenter."""

    name = "sam3"
    latency_budget_s = 0.35

    def __init__(self, *, device: str = "auto", checkpoint: str | None = None,
                 confidence_threshold: float = 0.35) -> None:
        from PIL import Image
        import torch
        from sam3.model_builder import build_sam3_image_model
        from sam3.model.sam3_image_processor import Sam3Processor

        from eai_robot.perception.spec import resolve_device

        self._pil_image = Image
        self._torch = torch
        self.device = resolve_device(device)
        self.checkpoint = checkpoint
        self.confidence_threshold = float(confidence_threshold)
        started = time.perf_counter()
        kwargs: dict[str, Any] = {"device": self.device}
        if checkpoint:
            kwargs["checkpoint_path"] = checkpoint
        self._model = build_sam3_image_model(**kwargs)
        self._processor = Sam3Processor(
            self._model,
            device=self.device,
            confidence_threshold=self.confidence_threshold,
        )
        self.load_s = round(time.perf_counter() - started, 3)

    def _extract(self, state: dict[str, Any], label: str, *, threshold: float) -> list[Detection]:
        masks = state.get("masks")
        boxes = state.get("boxes")
        scores = state.get("scores")
        if masks is None or scores is None or len(scores) == 0:
            return []
        masks_np = masks.detach().cpu().numpy() if hasattr(masks, "detach") else np.asarray(masks)
        boxes_np = (
            (boxes.detach().float().cpu().numpy() if hasattr(boxes, "detach") else np.asarray(boxes))
            if boxes is not None
            else None
        )
        scores_np = scores.detach().float().cpu().numpy() if hasattr(scores, "detach") else np.asarray(scores)
        return _extract_detections(
            masks_np, boxes_np, scores_np, label=label, threshold=threshold, backend_tag="http:sam3"
        )

    def detect(
        self,
        frame_rgb: np.ndarray,
        *,
        query: str | None = None,
        threshold: float | None = None,
    ) -> list[Detection]:
        prompt = (query or "").strip()
        if not prompt:
            return []
        return self.segment(frame_rgb, text=prompt, threshold=threshold)

    def segment(
        self,
        frame_rgb: np.ndarray,
        *,
        text: str | None = None,
        point_px: tuple[float, float] | None = None,
        box_px: tuple[float, float, float, float] | None = None,
        threshold: float | None = None,
    ) -> list[Detection]:
        arr = np.asarray(frame_rgb, dtype=np.uint8)
        height, width = arr.shape[:2]
        image = self._pil_image.fromarray(arr)
        effective_threshold = self.confidence_threshold if threshold is None else float(threshold)
        with self._torch.inference_mode():
            state = self._processor.set_image(image)
            if text is not None and text.strip():
                state = self._processor.set_text_prompt(state=state, prompt=text.strip())
                label = text.strip()
            elif box_px is not None:
                norm_box = _box_xywh_to_norm_cxcywh(box_px, width, height)
                state = self._processor.add_geometric_prompt(
                    box=norm_box, label=True, state=state
                )
                label = "box_prompt"
            elif point_px is not None:
                norm_box = _point_to_norm_cxcywh(point_px, width, height)
                state = self._processor.add_geometric_prompt(
                    box=norm_box, label=True, state=state
                )
                label = "point_prompt"
            else:
                raise ValueError("SAM 3 requires text, box_px, or point_px")
        return self._extract(state, label, threshold=effective_threshold)

    def memory_stats(self) -> dict[str, float | None]:
        return _torch_memory_mb(self._torch, self.device)

    def describe(self) -> dict[str, object]:
        return {
            "name": self.name,
            "impl": "sam3-native",
            "deployment": "http",
            "device": self.device,
            "checkpoint": self.checkpoint,
            "confidence_threshold": self.confidence_threshold,
            "load_s": self.load_s,
            "latency_budget_s": self.latency_budget_s,
        }

    def close(self) -> None:
        pass


def _build_sam3_backend(
    backend_name: str,
    *,
    device: str,
    checkpoint: str | None,
    threshold: float,
    dtype: str,
    allow_download: bool,
    empty_cache: bool | None = None,
    enable_tracker_points: bool = True,
):
    if backend_name == "sam3-hf":
        return Sam3HfBackend(
            device=device,
            checkpoint=checkpoint,
            confidence_threshold=threshold,
            dtype=dtype,
            local_files_only=not allow_download,
            empty_cache=empty_cache,
            enable_tracker_points=enable_tracker_points,
        )
    if backend_name == "sam3-native":
        return Sam3Backend(device=device, checkpoint=checkpoint, confidence_threshold=threshold)
    # Auto-select based on checkpoint type and installed packages.
    is_hf_dir = checkpoint is not None and Path(checkpoint).is_dir() and (Path(checkpoint) / "config.json").is_file()
    if is_hf_dir:
        return Sam3HfBackend(
            device=device,
            checkpoint=checkpoint,
            confidence_threshold=threshold,
            dtype=dtype,
            local_files_only=not allow_download,
            empty_cache=empty_cache,
            enable_tracker_points=enable_tracker_points,
        )
    try:
        import sam3  # noqa: F401
        return Sam3Backend(device=device, checkpoint=checkpoint, confidence_threshold=threshold)
    except ImportError:
        return Sam3HfBackend(
            device=device,
            checkpoint=checkpoint,
            confidence_threshold=threshold,
            dtype=dtype,
            local_files_only=not allow_download,
            empty_cache=empty_cache,
            enable_tracker_points=enable_tracker_points,
        )


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8100)
    parser.add_argument(
        "--backend",
        default="color-blob",
        help="Backend: 'sam3' (auto hf/native), 'sam3-hf', 'sam3-native', or registered local detector",
    )
    parser.add_argument("--device", default="auto", choices=("auto", "cpu", "mps", "cuda"))
    parser.add_argument("--dtype", default="auto", choices=("auto", "float32", "float16", "bfloat16"),
                        help="Model dtype for sam3-hf (default: auto = bf16/cuda, fp16/mps, fp32/cpu)")
    parser.add_argument("--checkpoint", default=None, help="Local SAM 3 HF snapshot dir or .pt checkpoint path")
    parser.add_argument("--allow-download", action="store_true",
                        help="Allow downloading weights from Hugging Face if not cached locally")
    parser.add_argument("--threshold", type=float, default=0.35, help="SAM 3 confidence threshold")
    parser.add_argument("--empty-cache", action=argparse.BooleanOptionalAction, default=None,
                        help="Release MPS/CUDA allocator cache after each request (default: true on MPS)")
    parser.add_argument("--tracker-points", action=argparse.BooleanOptionalAction, default=True,
                        help="Load SAM 3 tracker neck/decoder for true interactive point_px segmentation")
    args = parser.parse_args(argv)

    if args.backend in ("sam3", "sam3-hf", "sam3-native"):
        backend: Any = _build_sam3_backend(
            args.backend,
            device=args.device,
            checkpoint=args.checkpoint,
            threshold=args.threshold,
            dtype=args.dtype,
            allow_download=args.allow_download,
            empty_cache=args.empty_cache,
            enable_tracker_points=args.tracker_points,
        )
    else:
        from eai_robot.perception.registry import create
        from eai_robot.perception.spec import ModelSpec
        backend = create(ModelSpec(args.backend))
    server = make_perception_server(backend, host=args.host, port=args.port)
    info = backend.describe() if hasattr(backend, "describe") else {}
    print(f"Perception HTTP server listening on http://{args.host}:{server.server_port} "
          f"(backend={args.backend}, impl={info.get('impl', 'local')}, device={info.get('device', 'cpu')}, "
          f"dtype={info.get('dtype', '-')}, pid={os.getpid()})", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        if hasattr(backend, "close"):
            backend.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
