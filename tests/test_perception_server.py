"""Offline tests for perception HTTP server, Sam3Backend/Sam3HfBackend contracts, and env helpers."""
from __future__ import annotations

import base64
import os
import sys
import threading
import types
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from eai_robot.perception.client import (
    HttpPerceptionClient,
    resolve_perception_endpoint,
    resolve_perception_timeout_s,
)
from eai_robot.perception.contracts import Detection
from eai_robot.perception.detection.color_blob import ColorBlobDetector
from eai_robot.perception.server import (
    Sam3Backend,
    Sam3HfBackend,
    _box_xywh_to_norm_cxcywh,
    _point_to_norm_cxcywh,
    handle_perception_request,
    make_perception_server,
)
from eai_robot.perception.service import PerceptionService


def _tabletop_rgb() -> np.ndarray:
    img = np.full((240, 320, 3), (120, 120, 120), dtype=np.uint8)
    # Blue cube centered at (160, 120), 40x40
    img[100:140, 140:180] = (30, 80, 230)
    return img


def _jpeg_b64(rgb: np.ndarray) -> str:
    ok, buf = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    assert ok
    return base64.b64encode(buf.tobytes()).decode("ascii")


class FakeSegmenter:
    name = "fake-seg"
    latency_budget_s = 0.1

    def __init__(self):
        self.calls = []

    def detect(self, frame_rgb, *, query=None, threshold=None):
        self.calls.append(("detect", query, threshold))
        h, w = frame_rgb.shape[:2]
        mask = np.zeros((h, w), dtype=bool)
        mask[20:60, 40:80] = True
        dets = [
            Detection((40, 20, 40, 40), 0.9, label=query or "obj", mask=mask),
            Detection((100, 100, 30, 30), 0.4, label=query or "obj", mask=mask),
        ]
        if threshold is not None:
            dets = [d for d in dets if d.score >= threshold]
        return dets

    def segment(self, frame_rgb, *, text=None, point_px=None, box_px=None, threshold=None):
        self.calls.append(("segment", text, point_px, box_px, threshold))
        h, w = frame_rgb.shape[:2]
        mask = np.zeros((h, w), dtype=bool)
        mask[10:30, 10:30] = True
        return [Detection((10, 10, 20, 20), 0.88, label=text or "prompt", mask=mask)]

    def describe(self):
        return {"name": self.name, "device": "cpu"}

    def memory_stats(self):
        return {"allocated_mb": 12.5, "reserved_mb": 20.0}

    def close(self):
        pass


class GeometryHelperTests(unittest.TestCase):
    def test_box_xywh_to_norm_cxcywh(self):
        norm = _box_xywh_to_norm_cxcywh((100.0, 50.0, 200.0, 100.0), width=400, height=200)
        self.assertEqual(norm, [0.5, 0.5, 0.5, 0.5])

    def test_point_to_norm_cxcywh_clamped(self):
        norm = _point_to_norm_cxcywh((0.0, 100.0), width=200, height=100, half_box_px=5.0)
        cx, cy, nw, nh = norm
        self.assertTrue(0.0 <= cx <= 1.0 and 0.0 <= cy <= 1.0)
        self.assertTrue(0.0 < nw <= 1.0 and 0.0 < nh <= 1.0)


class EnvHelperTests(unittest.TestCase):
    def test_resolve_endpoint_and_timeout(self):
        with patch.dict(os.environ, {"RUA_PERCEPTION_ENDPOINT": " http://127.0.0.1:8100 ",
                                     "RUA_PERCEPTION_TIMEOUT_S": "22.5"}, clear=False):
            self.assertEqual(resolve_perception_endpoint(), "http://127.0.0.1:8100")
            self.assertEqual(resolve_perception_endpoint("http://other:9000"), "http://other:9000")
            self.assertEqual(resolve_perception_timeout_s(), 22.5)
            self.assertEqual(resolve_perception_timeout_s(3.0), 3.0)


class ProtocolHandlerTests(unittest.TestCase):
    def test_health_accepts_query_string_and_reports_memory(self):
        code, payload = handle_perception_request(FakeSegmenter(), "GET", "/health?verbose=1")
        self.assertEqual(code, 200)
        self.assertEqual(payload["status"], "ok")
        self.assertTrue(payload["supports_segment"])
        self.assertIn("rss_mb", payload["memory"])
        self.assertIn("peak_rss_mb", payload["memory"])
        self.assertEqual(payload["memory"]["allocated_mb"], 12.5)

    def test_detect_forwards_threshold_and_max_results(self):
        seg = FakeSegmenter()
        b64 = _jpeg_b64(_tabletop_rgb())
        code, payload = handle_perception_request(
            seg, "POST", "/v1/detect",
            {"image_jpeg_b64": b64, "query": "blue cube", "threshold": 0.5, "max_results": 1},
        )
        self.assertEqual(code, 200)
        self.assertEqual(len(payload["detections"]), 1)
        self.assertEqual(payload["detections"][0]["score"], 0.9)
        self.assertEqual(seg.calls[-1], ("detect", "blue cube", 0.5))

    def test_segment_and_error_paths(self):
        seg = FakeSegmenter()
        b64 = _jpeg_b64(_tabletop_rgb())
        code, payload = handle_perception_request(
            seg, "POST", "/v1/segment",
            {"image_jpeg_b64": b64, "box_px": [10, 20, 30, 40], "threshold": 0.3},
        )
        self.assertEqual(code, 200)
        self.assertEqual(seg.calls[-1], ("segment", None, None, (10, 20, 30, 40), 0.3))
        self.assertEqual(handle_perception_request(seg, "GET", "/nope")[0], 404)
        self.assertEqual(handle_perception_request(seg, "POST", "/v1/detect", {})[0], 400)


class LoopbackIntegrationTests(unittest.TestCase):
    def test_color_blob_handler_and_http_client_roundtrip(self):
        import io
        import json
        from urllib.parse import urlsplit

        backend = ColorBlobDetector()
        lock = threading.Lock()

        class _Resp(io.BytesIO):
            def __enter__(self):
                return self

            def __exit__(self, *exc):
                return False

        def inproc_opener(req, timeout):
            parsed = urlsplit(req.full_url)
            body = json.loads(req.data.decode("utf-8")) if req.data else None
            code, payload = handle_perception_request(backend, req.get_method(), parsed.path, body, lock=lock)
            self.assertEqual(code, 200)
            return _Resp(json.dumps(payload, ensure_ascii=False).encode("utf-8"))

        client = HttpPerceptionClient("http://127.0.0.1:8100", name="sam3", timeout_s=5.0, opener=inproc_opener)
        health = client.health()
        self.assertEqual(health["status"], "ok")
        self.assertIn("memory", health)

        service = PerceptionService(
            backends={"sam3": client},
            default_detector="sam3",
            default_segmenter="sam3",
        )
        found = service.find("blue cube", observation=_tabletop_rgb(), max_results=1)
        self.assertEqual(len(found), 1)
        self.assertEqual(found[0].backend, "http:sam3")
        self.assertIsNotNone(found[0].mask)
        self.assertAlmostEqual(found[0].center_px[0], 160.0, delta=3.0)
        self.assertAlmostEqual(found[0].center_px[1], 120.0, delta=3.0)

    def test_make_perception_server_constructs_and_closes(self):
        server = make_perception_server(ColorBlobDetector(), host="127.0.0.1", port=0)
        try:
            self.assertGreater(server.server_port, 0)
        finally:
            server.server_close()


class Sam3BackendMockTests(unittest.TestCase):
    def test_native_backend_passes_device_and_normalized_cxcywh(self):
        captured = {}

        class FakeTensor:
            def __init__(self, arr):
                self._arr = np.asarray(arr)

            def __len__(self):
                return len(self._arr)

            def detach(self):
                return self

            def float(self):
                return self

            def cpu(self):
                return self

            def numpy(self):
                return self._arr

        class FakeProcessor:
            def __init__(self, model, *, device=None, confidence_threshold=None):
                captured["init_device"] = device
                captured["init_threshold"] = confidence_threshold

            def set_image(self, image):
                captured["image_size"] = image.size
                return {"w": image.size[0], "h": image.size[1]}

            def set_text_prompt(self, *, state, prompt):
                captured["text_prompt"] = prompt
                return self._out(state)

            def add_geometric_prompt(self, *, box, label, state):
                captured["geo_box"] = box
                captured["geo_label"] = label
                return self._out(state)

            def _out(self, state):
                mask = np.zeros((1, state["h"], state["w"]), dtype=np.float32)
                mask[0, 10:30, 20:40] = 1.0
                return {
                    "masks": FakeTensor(mask[None, ...]),
                    "boxes": FakeTensor([[20.0, 10.0, 40.0, 30.0]]),
                    "scores": FakeTensor([0.92]),
                }

        fake_sam3 = types.ModuleType("sam3")
        fake_mb = types.ModuleType("sam3.model_builder")
        fake_mb.build_sam3_image_model = lambda **kw: captured.setdefault("build_kw", kw) or object()
        fake_model_pkg = types.ModuleType("sam3.model")
        fake_proc_mod = types.ModuleType("sam3.model.sam3_image_processor")
        fake_proc_mod.Sam3Processor = FakeProcessor

        fake_torch = types.ModuleType("torch")
        fake_torch.cuda = types.SimpleNamespace(is_available=lambda: False)
        fake_torch.inference_mode = lambda: _NoopCtx()

        modules = {
            "sam3": fake_sam3,
            "sam3.model_builder": fake_mb,
            "sam3.model": fake_model_pkg,
            "sam3.model.sam3_image_processor": fake_proc_mod,
            "torch": fake_torch,
        }
        with patch.dict(sys.modules, modules):
            backend = Sam3Backend(device="cpu", checkpoint="/tmp/fake.pt", confidence_threshold=0.4)
            self.assertEqual(captured["init_device"], "cpu")
            self.assertEqual(captured["build_kw"]["checkpoint_path"], "/tmp/fake.pt")

            frame = _tabletop_rgb()  # h=240, w=320
            dets = backend.segment(frame, box_px=(80.0, 60.0, 160.0, 120.0))
            self.assertEqual(len(dets), 1)
            self.assertEqual(captured["geo_label"], True)
            self.assertEqual(captured["geo_box"], [0.5, 0.5, 0.5, 0.5])

            backend.segment(frame, point_px=(160.0, 120.0))
            cx, cy, nw, nh = captured["geo_box"]
            self.assertAlmostEqual(cx, 0.5, places=4)
            self.assertAlmostEqual(cy, 0.5, places=4)
            self.assertTrue(0.0 < nw < 0.1 and 0.0 < nh < 0.1)

    def test_hf_backend_passes_local_files_only_and_pixel_xyxy_box(self):
        captured = {}

        class FakeTensor:
            def __init__(self, arr):
                self._arr = np.asarray(arr)

            def is_floating_point(self):
                return self._arr.dtype.kind == "f"

            def to(self, *args, **kwargs):
                return self

            def detach(self):
                return self

            def float(self):
                return self

            def cpu(self):
                return self

            def numpy(self):
                return self._arr

            def tolist(self):
                return self._arr.tolist()

        class FakeHfProcessor:
            @classmethod
            def from_pretrained(cls, path, **kw):
                captured["proc_path"] = path
                captured["proc_kw"] = kw
                return cls()

            def __call__(self, **kw):
                captured["call_kw"] = kw
                if "images" in kw:
                    return {"pixel_values": FakeTensor([[[0.0]]]), "original_sizes": FakeTensor([[240, 320]])}
                return {"input_ids": FakeTensor([[1, 2]])}

            def post_process_instance_segmentation(self, outputs, *, threshold, mask_threshold, target_sizes):
                captured["post_threshold"] = threshold
                mask = np.zeros((1, 240, 320), dtype=bool)
                mask[0, 50:90, 60:100] = True
                return [{
                    "masks": FakeTensor(mask),
                    "boxes": FakeTensor([[60.0, 50.0, 100.0, 90.0]]),
                    "scores": FakeTensor([0.85]),
                }]

        class FakeHfModel:
            @classmethod
            def from_pretrained(cls, path, **kw):
                captured["model_path"] = path
                captured["model_kw"] = kw
                return cls()

            def to(self, device):
                captured["device"] = device
                return self

            def eval(self):
                return self

            def get_vision_features(self, *, pixel_values=None):
                captured["vision_calls"] = captured.get("vision_calls", 0) + 1
                return {"feat": pixel_values}

            def __call__(self, **kw):
                captured["forward_kw"] = kw
                return {}

        fake_tf = types.ModuleType("transformers")
        fake_tf.Sam3Model = FakeHfModel
        fake_tf.Sam3Processor = FakeHfProcessor

        fake_torch = types.ModuleType("torch")
        fake_torch.float32 = "float32"
        fake_torch.float16 = "float16"
        fake_torch.bfloat16 = "bfloat16"
        fake_torch.cuda = types.SimpleNamespace(is_available=lambda: False)
        fake_torch.inference_mode = lambda: _NoopCtx()
        fake_torch.is_tensor = lambda v: isinstance(v, FakeTensor)

        with patch.dict(sys.modules, {"transformers": fake_tf, "torch": fake_torch}):
            backend = Sam3HfBackend(
                device="cpu", checkpoint="/tmp/sam3-hf", confidence_threshold=0.35, enable_tracker_points=False
            )
            self.assertTrue(captured["proc_kw"]["local_files_only"])
            self.assertTrue(captured["model_kw"]["local_files_only"])
            self.assertEqual(captured["device"], "cpu")

            frame = _tabletop_rgb()
            dets = backend.segment(frame, box_px=(60.0, 50.0, 40.0, 40.0), threshold=0.5)
            self.assertEqual(len(dets), 1)
            self.assertEqual(captured["call_kw"]["input_boxes"], [[[60.0, 50.0, 100.0, 90.0]]])
            self.assertEqual(captured["call_kw"]["input_boxes_labels"], [[1]])
            self.assertEqual(captured["post_threshold"], 0.5)
            self.assertEqual(captured["vision_calls"], 1)
            self.assertIn("vision_embeds", captured["forward_kw"])

            # Second prompt on the exact same frame must reuse cached vision_embeds.
            backend.detect(frame, query="blue cube")
            self.assertEqual(captured["vision_calls"], 1)
            self.assertEqual(backend.vision_cache_hits, 1)
            self.assertEqual(backend.vision_cache_misses, 1)

            # Different frame invalidates cache slot.
            other = frame.copy()
            other[0, 0] = (0, 0, 0)
            backend.detect(other, query="blue cube")
            self.assertEqual(captured["vision_calls"], 2)
            self.assertEqual(backend.vision_cache_misses, 2)


class _NoopCtx:
    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False


if __name__ == "__main__":
    unittest.main()
