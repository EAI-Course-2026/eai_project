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
    def __init__(self, jpeg: bytes):
        self._jpeg = jpeg
        self._seq = 0
        self.directory = None

    def read(self, role: str):
        self._seq += 1
        return self._jpeg, {
            "run": "mcp-run",
            "role": role,
            "seq": self._seq,
            "rotation": 0,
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
                         "robot_state", "find_objects", "measure_object", "pixel_to_world"} <= names)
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
