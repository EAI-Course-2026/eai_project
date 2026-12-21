"""Offline unit tests for extended ./robot perception CLI and RobotTools MCP server."""
from __future__ import annotations

import json
import time
import unittest

import cv2
import numpy as np

from eai_robot.calibration.workstation import load_workstation
from eai_robot.interfaces.cli import robot as robot_cli
from eai_robot.interfaces.cli.robot_tools import RobotTools


def _tabletop_jpeg() -> bytes:
    img = np.full((480, 640, 3), (120, 120, 120), dtype=np.uint8)
    # Blue cube (RGB: 30, 80, 230) centered at (320, 240)
    img[220:260, 300:340] = (30, 80, 230)
    bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    ok, data = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])
    assert ok
    return data.tobytes()


class FakeObserver:
    def __init__(self, jpeg: bytes, *, rotation: int = 0):
        self._jpeg = jpeg
        self._seq = 0
        self._rotation = rotation
        self.directory = None

    def read(self, role: str):
        self._seq += 1
        return self._jpeg, {
            "run": "mcp-run",
            "role": role,
            "seq": self._seq,
            "rotation": self._rotation,
            "width": 640,
            "height": 480,
            "captured_at": "2026-12-20T00:00:00Z",
            "monotonic": time.monotonic(),
        }


class CliPerceptionTests(unittest.TestCase):
    def test_capabilities_find_measure_and_projection_dispatch(self):
        station = load_workstation()
        obs = FakeObserver(_tabletop_jpeg())

        caps = robot_cli.dispatch("capabilities", {}, workstation=station)
        self.assertTrue(caps["ok"])
        self.assertIn("top", caps["cameras"])
        self.assertIn("color-blob", caps["perception"]["backends"])

        found = robot_cli.dispatch(
            "find",
            {"query": "blue cube", "camera": "top", "backend": None, "max_results": 5, "save_overlay": False},
            camera_observer=obs,
        )
        self.assertTrue(found["ok"])
        self.assertEqual(len(found["detections"]), 1)
        self.assertAlmostEqual(found["detections"][0]["center_px"][0], 320.0, delta=2.0)

        measured = robot_cli.dispatch(
            "measure",
            {"query": "blue cube", "camera": "top", "plane_height_mm": 20.0,
             "surface": "mat", "frame": "mat", "backend": None},
            camera_observer=obs,
            workstation=station,
        )
        self.assertTrue(measured["ok"])
        self.assertEqual(measured["measurement"]["height_source"], "plane:mat+20mm")
        self.assertAlmostEqual(measured["measurement"]["position_mm"][2], 20.0, delta=0.5)

        world = robot_cli.dispatch(
            "to-world",
            {"uv": [320.0, 240.0], "camera": "top", "plane_height_mm": 0.0,
             "surface": "mat", "frame": "mat"},
            workstation=station,
        )
        self.assertTrue(world["ok"])
        pixel = robot_cli.dispatch(
            "to-pixel",
            {"xyz": world["xyz_mm"], "camera": "top", "frame": "mat"},
            workstation=station,
        )
        self.assertTrue(pixel["ok"])
        self.assertAlmostEqual(pixel["pixel"][0], 320.0, delta=1.0)
        self.assertAlmostEqual(pixel["pixel"][1], 240.0, delta=1.0)

    def test_segment_things_cache_goto_dry_run_and_perception_endpoint(self):
        import os
        from pathlib import Path
        import tempfile
        from unittest.mock import patch

        station = load_workstation()
        obs = FakeObserver(_tabletop_jpeg())

        with tempfile.TemporaryDirectory() as tmp:
            things_file = Path(tmp) / "things.json"

            # 1. segment caches object_id (mask_rle stays inside cache file, never stdout JSON)
            seg = robot_cli.dispatch(
                "segment",
                {"prompt": "blue cube", "point": [320.0, 240.0], "box": None,
                 "camera": "top", "backend": None, "endpoint": None, "save_overlay": False},
                camera_observer=obs,
                things_path=things_file,
            )
            self.assertTrue(seg["ok"])
            self.assertNotIn("mask_rle", seg["detection"])
            self.assertIn("oriented_box_px", seg["detection"])
            oid = seg["detection"]["object_id"]
            self.assertEqual(obs._seq, 1)

            # 2. things lists cached object_id
            listed = robot_cli.dispatch("things", {}, things_path=things_file)
            self.assertTrue(listed["ok"])
            self.assertIn(oid, listed["things"])

            # 3. measure by cached object_id does NOT re-capture and keeps full mask topology
            measured = robot_cli.dispatch(
                "measure",
                {"query": oid, "camera": "top", "plane_height_mm": 20.0,
                 "surface": "mat", "frame": "mat", "backend": None, "endpoint": None},
                camera_observer=obs,
                workstation=station,
                things_path=things_file,
            )
            self.assertTrue(measured["ok"])
            self.assertTrue(measured["cached"])
            self.assertEqual(obs._seq, 1)
            self.assertAlmostEqual(measured["measurement"]["position_mm"][2], 20.0, delta=0.5)
            self.assertIsNotNone(measured["measurement"]["oriented_extent_mm"])
            self.assertIsNotNone(measured["measurement"]["mask_topology"])
            self.assertFalse(measured["measurement"]["plane_height_assumed"])
            self.assertEqual(measured["measurement"]["plane_height_mm"], 20.0)

            # 4. goto --dry-run routes to Broker 5-axis goto_preview with pitch/path/tcp preserved
            calls = []
            def fake_broker(action, args, lease=None):
                calls.append((action, args))
                return {"ok": True, "state": {"cartesian": {"preview": {"reachable": True}}}}

            dry = robot_cli.dispatch(
                "goto",
                {"xyz": [200.0, 0.0, 100.0], "speed": 10.0, "pitch": 90.0, "path": "line", "dry_run": True},
                broker_request=fake_broker,
            )
            self.assertTrue(dry["ok"])
            self.assertTrue(dry["dry_run"])
            self.assertEqual(
                calls,
                [("goto_preview", {"xyz": [200.0, 0.0, 100.0], "speed": 10.0, "pitch": 90.0, "path": "line"})],
            )

            # 5. RUA_PERCEPTION_ENDPOINT wires SAM 3 HTTP client into capabilities
            with patch.dict(os.environ, {"RUA_PERCEPTION_ENDPOINT": "http://127.0.0.1:8100"}):
                caps = robot_cli.dispatch("capabilities", {}, workstation=station)
            self.assertTrue(caps["ok"])
            self.assertIn("sam3", caps["perception"]["backends"])
            self.assertEqual(caps["perception"]["default_detector"], "sam3")

    def test_to_world_to_pixel_match_measure_under_180_rotation_and_overlay_uses_stored_id(self):
        from pathlib import Path
        import tempfile
        from unittest.mock import patch

        station = load_workstation()
        # Put blue cube off-center at (200, 160) so 180-deg flip makes a large unmistakable difference
        img = np.full((480, 640, 3), (120, 120, 120), dtype=np.uint8)
        img[140:180, 180:220] = (30, 80, 230)
        ok, data = cv2.imencode(".jpg", cv2.cvtColor(img, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 95])
        self.assertTrue(ok)
        obs = FakeObserver(data.tobytes(), rotation=180)
        cam_status = lambda: {"cameras": {"top": {"rotation": 180}}}

        with tempfile.TemporaryDirectory() as tmp:
            things_file = Path(tmp) / "things.json"
            # First find populates obj_1
            first = robot_cli.dispatch(
                "find",
                {"query": "blue cube", "camera": "top", "backend": None, "max_results": 5, "save_overlay": False},
                camera_observer=obs,
                things_path=things_file,
            )
            self.assertEqual(first["detections"][0]["object_id"], "obj_1")

            # Second find gets obj_2; overlay must receive object_id='obj_2', not 'obj_1'
            captured_ids = []
            def spy_annotate(rgb, detections):
                captured_ids.extend(d.object_id for d in detections)
                return b"fake-jpg"

            with patch("eai_robot.perception.service.annotate_detections", side_effect=spy_annotate), \
                 patch("eai_robot.runtime.camera_broker.DIRECTORY", Path(tmp)):
                second = robot_cli.dispatch(
                    "find",
                    {"query": "blue cube", "camera": "top", "backend": None, "max_results": 5, "save_overlay": True},
                    camera_observer=obs,
                    things_path=things_file,
                )
            self.assertTrue(second["ok"])
            self.assertEqual(second["detections"][0]["object_id"], "obj_2")
            self.assertEqual(captured_ids, ["obj_2"])

            measured = robot_cli.dispatch(
                "measure",
                {"query": "obj_2", "camera": "top", "plane_height_mm": 20.0,
                 "surface": "mat", "frame": "base_B", "backend": None},
                camera_observer=obs,
                workstation=station,
                things_path=things_file,
            )
            self.assertTrue(measured["ok"])
            uv = second["detections"][0]["center_px"]

            world = robot_cli.dispatch(
                "to-world",
                {"uv": uv, "camera": "top", "plane_height_mm": 20.0,
                 "surface": "mat", "frame": "base_B"},
                camera_status=cam_status,
                workstation=station,
            )
            self.assertTrue(world["ok"])
            self.assertEqual(world["rotation_deg"], 180)
            np.testing.assert_allclose(world["xyz_mm"], measured["measurement"]["position_mm"], atol=0.5)

            pixel = robot_cli.dispatch(
                "to-pixel",
                {"xyz": world["xyz_mm"], "camera": "top", "frame": "base_B"},
                camera_status=cam_status,
                workstation=station,
            )
            self.assertTrue(pixel["ok"])
            self.assertEqual(pixel["rotation_deg"], 180)
            np.testing.assert_allclose(pixel["pixel"], uv, atol=0.5)

            # MCP pixel_to_world matches measure_object under rotation=180
            server = RobotTools(
                ["top"],
                observer=FakeObserver(data.tobytes(), rotation=180),
                workstation=station,
            )
            server.handle({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {}})
            server.handle({"jsonrpc": "2.0", "method": "notifications/initialized"})
            find_res = server.handle({
                "jsonrpc": "2.0", "id": 2, "method": "tools/call",
                "params": {"name": "find_objects", "arguments": {"query": "blue cube", "camera": "top"}},
            })["result"]
            det = json.loads(find_res["content"][0]["text"])["detections"][0]
            meas_res = server.handle({
                "jsonrpc": "2.0", "id": 3, "method": "tools/call",
                "params": {"name": "measure_object", "arguments": {
                    "object_id": det["object_id"], "plane_height_mm": 20.0, "frame": "base_B",
                }},
            })["result"]
            mcp_meas = json.loads(meas_res["content"][0]["text"])["measurement"]["position_mm"]
            p2w_res = server.handle({
                "jsonrpc": "2.0", "id": 4, "method": "tools/call",
                "params": {"name": "pixel_to_world", "arguments": {
                    "u": det["center_px"][0], "v": det["center_px"][1],
                    "camera": "top", "plane_height_mm": 20.0, "frame": "base_B",
                }},
            })["result"]
            mcp_p2w = json.loads(p2w_res["content"][0]["text"])
            self.assertEqual(mcp_p2w["rotation_deg"], 180)
            np.testing.assert_allclose(mcp_p2w["xyz_mm"], mcp_meas, atol=0.5)


class McpRobotToolsTests(unittest.TestCase):
    def _ready_server(self, *, enable_motion=False, broker_request=None):
        server = RobotTools(
            ["top"],
            observer=FakeObserver(_tabletop_jpeg()),
            workstation=load_workstation(),
            broker_request=broker_request,
            enable_motion=enable_motion,
            lease={"run": "r", "holder": "mcp", "lease_id": 1, "secret": "s"} if enable_motion else None,
        )
        server.handle({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {}})
        server.handle({"jsonrpc": "2.0", "method": "notifications/initialized"})
        return server

    def test_readonly_mcp_find_returns_json_and_overlay_then_measures(self):
        server = self._ready_server(enable_motion=False)
        listed = server.handle({"jsonrpc": "2.0", "id": 2, "method": "tools/list"})["result"]["tools"]
        names = {t["name"] for t in listed}
        self.assertTrue({"camera_status", "get_observation", "robot_capabilities",
                         "robot_state", "find_objects", "segment_object", "list_things",
                         "measure_object", "pixel_to_world"} <= names)
        self.assertNotIn("robot_goto", names)

        find_res = server.handle({
            "jsonrpc": "2.0", "id": 3, "method": "tools/call",
            "params": {"name": "find_objects", "arguments": {"query": "蓝色方块", "camera": "top"}},
        })["result"]
        self.assertFalse(find_res.get("isError", False))
        self.assertEqual(len(find_res["content"]), 2)
        self.assertEqual(find_res["content"][1]["type"], "image")
        payload = json.loads(find_res["content"][0]["text"])
        oid = payload["detections"][0]["object_id"]

        things_res = server.handle({
            "jsonrpc": "2.0", "id": 5, "method": "tools/call",
            "params": {"name": "list_things", "arguments": {}},
        })["result"]
        self.assertIn(oid, json.loads(things_res["content"][0]["text"])["things"])

        seg_res = server.handle({
            "jsonrpc": "2.0", "id": 6, "method": "tools/call",
            "params": {"name": "segment_object", "arguments": {"prompt": "blue cube", "camera": "top"}},
        })["result"]
        self.assertFalse(seg_res.get("isError", False))
        self.assertEqual(seg_res["content"][1]["type"], "image")

        meas_res = server.handle({
            "jsonrpc": "2.0", "id": 4, "method": "tools/call",
            "params": {"name": "measure_object", "arguments": {
                "object_id": oid, "plane_height_mm": 20.0, "frame": "mat",
            }},
        })["result"]
        meas = json.loads(meas_res["content"][0]["text"])["measurement"]
        self.assertEqual(meas["height_source"], "plane:mat+20mm")
        self.assertAlmostEqual(meas["position_mm"][2], 20.0, delta=0.5)

    def test_motion_enabled_mcp_dispatches_via_broker(self):
        calls = []

        def fake_broker(action, args, lease=None):
            calls.append((action, args, lease))
            return {"ok": True, "arm": "arm_02", "state": {"motion": "reached"}}

        server = self._ready_server(enable_motion=True, broker_request=fake_broker)
        listed = server.handle({"jsonrpc": "2.0", "id": 2, "method": "tools/list"})["result"]["tools"]
        self.assertIn("robot_goto", {t["name"] for t in listed})

        res = server.handle({
            "jsonrpc": "2.0", "id": 3, "method": "tools/call",
            "params": {"name": "robot_goto", "arguments": {"x": 200.0, "y": 0.0, "z": 100.0}},
        })["result"]
        self.assertFalse(res.get("isError", False))
        self.assertEqual(calls[0][0], "goto")
        self.assertEqual(calls[0][1]["xyz"], [200.0, 0.0, 100.0])


if __name__ == "__main__":
    unittest.main()
