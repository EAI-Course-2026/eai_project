"""Offline tests for PerceptionService, ColorBlobDetector, RLE masks, and HttpPerceptionClient."""
from __future__ import annotations

import io
import json
import time
import unittest
from urllib.error import URLError

import cv2
import numpy as np

from eai_robot.calibration.workstation import load_workstation
from eai_robot.perception.client import HttpPerceptionClient
from eai_robot.perception.contracts import (
    Detection,
    PerceptionError,
    PerceptionUnavailable,
    decode_mask_rle,
    encode_mask_rle,
)
from eai_robot.perception.detection.aruco import ArucoObjectDetector
from eai_robot.perception.detection.color_blob import ColorBlobDetector
from eai_robot.perception.service import PerceptionService, annotate_detections
from eai_robot.robot import CameraObservation, Robot


def _jpeg_from_rgb(rgb: np.ndarray) -> bytes:
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    ok, data = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])
    assert ok
    return data.tobytes()


def _synthetic_tabletop() -> np.ndarray:
    """640x480 RGB scene with a blue cube near center and a white box to the right."""
    img = np.full((480, 640, 3), (120, 120, 120), dtype=np.uint8)
    # Blue cube (RGB: 30, 80, 230) centered at (320, 240), 40x40 px
    img[220:260, 300:340] = (30, 80, 230)
    # White box (RGB: 245, 245, 245) centered at (480, 240), 80x80 px
    img[200:280, 440:520] = (245, 245, 245)
    return img


class FakeReader:
    def __init__(self, frame_rgb: np.ndarray, *, rotation_deg: int = 0):
        self._jpeg = _jpeg_from_rgb(frame_rgb)
        self._h, self._w = frame_rgb.shape[:2]
        self._rotation_deg = rotation_deg
        self._seq = 0

    def state(self):
        raise NotImplementedError

    def look(self, role: str, *, max_age_ms: int = 200, timeout: float = 1.0):
        self._seq += 1
        return CameraObservation(
            jpeg=self._jpeg,
            captured_at=time.monotonic(),
            width=self._w,
            height=self._h,
            rotation_deg=self._rotation_deg,
            role=role,
            run="test-run",
            sequence=self._seq,
        )


class MaskRleTests(unittest.TestCase):
    def test_roundtrip_arbitrary_mask(self):
        mask = np.zeros((24, 32), dtype=bool)
        mask[5:15, 8:20] = True
        mask[0, 0] = True
        rle = encode_mask_rle(mask)
        decoded = decode_mask_rle(rle)
        self.assertTrue(np.array_equal(mask, decoded))


class ColorAndArucoDetectorTests(unittest.TestCase):
    def test_color_blob_finds_blue_cube_and_white_box(self):
        scene = _synthetic_tabletop()
        detector = ColorBlobDetector()
        blues = detector.detect(scene, query="蓝色方块")
        self.assertEqual(len(blues), 1)
        self.assertAlmostEqual(blues[0].center_px[0], 320.0, delta=2.0)
        self.assertAlmostEqual(blues[0].center_px[1], 240.0, delta=2.0)
        self.assertIsNotNone(blues[0].mask)

        whites = detector.detect(scene, query="white box")
        self.assertEqual(len(whites), 1)
        self.assertAlmostEqual(whites[0].center_px[0], 480.0, delta=2.0)

    def test_aruco_object_detector_emits_unified_detection(self):
        img = np.full((240, 320, 3), 255, dtype=np.uint8)
        marker = cv2.aruco.generateImageMarker(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 0, 80)
        img[80:160, 120:200] = marker[:, :, None]
        found = ArucoObjectDetector(marker_id=0).detect(img)
        self.assertEqual(len(found), 1)
        self.assertEqual(found[0].label, "aruco:0")
        self.assertEqual(found[0].keypoints_px.shape, (4, 2))


class HttpPerceptionClientTests(unittest.TestCase):
    def test_detect_and_segment_over_mock_http(self):
        mask = np.zeros((40, 60), dtype=bool)
        mask[10:25, 15:35] = True
        rle = encode_mask_rle(mask)
        seen_urls = []

        class _Resp(io.BytesIO):
            def __enter__(self):
                return self

            def __exit__(self, *exc):
                return False

        def opener(req, timeout):
            seen_urls.append((req.get_method(), req.full_url))
            if req.full_url.endswith("/health"):
                payload = {"status": "ok", "model": "sam3"}
            else:
                payload = {
                    "detections": [
                        {"label": "blue cube", "score": 0.94, "box_px": [15, 10, 20, 15], "mask_rle": rle}
                    ],
                    "inference_s": 0.12,
                }
            return _Resp(json.dumps(payload).encode("utf-8"))

        client = HttpPerceptionClient("http://127.0.0.1:9999", name="sam3-http", opener=opener)
        self.assertEqual(client.health()["model"], "sam3")
        frame = np.zeros((40, 60, 3), dtype=np.uint8)
        dets = client.detect(frame, query="blue cube")
        self.assertEqual(len(dets), 1)
        self.assertEqual(dets[0].backend, "http:sam3-http")
        self.assertTrue(np.array_equal(dets[0].mask, mask))

        segs = client.segment(frame, point_px=(20.0, 15.0))
        self.assertEqual(len(segs), 1)
        self.assertEqual(seen_urls, [
            ("GET", "http://127.0.0.1:9999/health"),
            ("POST", "http://127.0.0.1:9999/v1/detect"),
            ("POST", "http://127.0.0.1:9999/v1/segment"),
        ])

    def test_unreachable_service_raises_structured_error(self):
        def failing_opener(req, timeout):
            raise URLError("connection refused")

        client = HttpPerceptionClient("http://127.0.0.1:9999", opener=failing_opener)
        with self.assertRaises(PerceptionUnavailable) as caught:
            client.detect(np.zeros((20, 20, 3), dtype=np.uint8))
        self.assertEqual(caught.exception.code, "perception_unavailable")


class PerceptionServiceTests(unittest.TestCase):
    def test_find_registers_things_and_measure_projects_without_fake_depth(self):
        scene = _synthetic_tabletop()
        station = load_workstation()
        robot = Robot.connect("so101", reader=FakeReader(scene), workstation=station)
        service = PerceptionService()

        found = service.find("blue cube", robot=robot, camera="top")
        self.assertEqual(len(found), 1)
        cube = found[0]
        self.assertIsNotNone(cube.object_id)
        self.assertIn(cube.object_id, service.things)
        self.assertEqual(cube.camera, "top")
        self.assertEqual(cube.frame_id, ("test-run", 1))

        # Measure with explicit 20 mm block top height
        m20 = service.measure(cube.object_id, robot=robot, plane_height_mm=20.0, frame="mat")
        self.assertEqual(m20.frame, "mat")
        self.assertEqual(m20.height_source, "plane:mat+20mm")
        self.assertAlmostEqual(m20.position_mm[2], 20.0, delta=0.5)
        self.assertIsNotNone(m20.extent_mm)

        # Measure without plane_height_mm explicitly marks surface+0mm and warns
        m0 = service.measure(cube.object_id, robot=robot, frame="mat")
        self.assertEqual(m0.height_source, "plane:mat+0mm")
        self.assertIn("no depth camera", m0.warning or "")

        # Overlay JPEG renders cleanly
        overlay = annotate_detections(scene, found)
        self.assertTrue(overlay.startswith(b"\xff\xd8"))

    def test_segment_point_without_remote_segmenter_reports_unavailable(self):
        service = PerceptionService()
        scene = _synthetic_tabletop()
        with self.assertRaises(PerceptionUnavailable) as caught:
            service.segment(observation=scene, point_px=(320.0, 240.0))
        self.assertEqual(caught.exception.code, "capability_unavailable")

    def test_segment_color_with_point_prompt_uses_local_mask_fallback(self):
        service = PerceptionService()
        scene = _synthetic_tabletop()
        hit = service.segment("blue cube", observation=scene, point_px=(320.0, 240.0))
        self.assertIsNotNone(hit)
        self.assertIsNotNone(hit.mask)
        miss = service.segment("blue cube", observation=scene, point_px=(10.0, 10.0))
        self.assertIsNone(miss)

    def test_expired_thing_raises_stale_object(self):
        now = [100.0]
        service = PerceptionService(thing_ttl_s=5.0, clock=lambda: now[0])
        found = service.find("blue cube", observation=_synthetic_tabletop())
        oid = found[0].object_id
        now[0] = 110.0
        with self.assertRaises(PerceptionError) as caught:
            service.get_thing(oid)
        self.assertEqual(caught.exception.code, "stale_object")

    def test_mask_geometry_rotated_rect_and_hollow_ring(self):
        # 1. Rotated solid rectangle (~45 deg)
        rect_mask = np.zeros((200, 200), dtype=np.uint8)
        rect = ((100.0, 100.0), (80.0, 24.0), 40.0)
        pts = cv2.boxPoints(rect).astype(np.int32)
        cv2.fillConvexPoly(rect_mask, pts, 1)
        det_rot = Detection((40, 40, 120, 120), 0.95, label="box", mask=rect_mask > 0)
        desc_rot = det_rot.describe()
        self.assertIn("oriented_box_px", desc_rot)
        obox = desc_rot["oriented_box_px"]
        self.assertAlmostEqual(obox["length_px"], 80.0, delta=3.0)
        self.assertAlmostEqual(obox["width_px"], 24.0, delta=3.0)
        self.assertAlmostEqual(abs(obox["angle_deg"]), 40.0, delta=3.0)
        self.assertGreater(desc_rot["fill_ratio"], 0.85)
        self.assertGreater(desc_rot["solidity"], 0.95)
        self.assertEqual(desc_rot["num_components"], 1)
        self.assertFalse(desc_rot["touches_border"])
        self.assertTrue(desc_rot["center_in_mask"])

        # 2. Hollow ring touching border with stray speck -> center_in_mask False, multi-component
        ring = np.zeros((160, 160), dtype=bool)
        ring[20:140, 20:140] = True
        ring[45:115, 45:115] = False
        ring[0:10, 0:10] = True  # stray border-touching component
        det_ring = Detection((0, 0, 140, 140), 0.9, label="open box", mask=ring)
        desc_ring = det_ring.describe()
        self.assertFalse(desc_ring["center_in_mask"])
        self.assertTrue(desc_ring["touches_border"])
        self.assertEqual(desc_ring["num_components"], 2)
        self.assertLess(desc_ring["fill_ratio"], 0.7)
        self.assertLess(desc_ring["solidity"], 0.7)

        # Overlay renders cleanly even for off-mask centroid
        scene = np.full((160, 160, 3), 255, dtype=np.uint8)
        overlay = annotate_detections(scene, [det_ring])
        self.assertTrue(overlay.startswith(b"\xff\xd8"))

        # measure() surfaces plane assumption, calibration status, oriented extent, and warnings
        station = load_workstation()
        service = PerceptionService()
        m = service.measure(det_ring, workstation=station, frame="mat")
        md = m.describe()
        self.assertEqual(md["plane_height_mm"], 0.0)
        self.assertTrue(md["plane_height_assumed"])
        self.assertIsNotNone(md["oriented_extent_mm"])
        self.assertIsNotNone(md["mask_topology"])
        self.assertIsNotNone(md["calibration_status"])
        self.assertIn("outside mask", md["warning"] or "")
        self.assertIn("touches image border", md["warning"] or "")


if __name__ == "__main__":
    unittest.main()
