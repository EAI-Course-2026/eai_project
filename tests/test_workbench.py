"""Offline tests for the single-screen workbench GUI server (no hardware or sockets required)."""
from __future__ import annotations

from email.parser import BytesParser
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from eai_robot.interfaces.workbench.server import (
    CameraFeedTap,
    Workbench,
    make_handler,
    review_episode_video,
)


FAKE_JPEG = b"\xff\xd8\xff\xe0\x00\x10JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00\xff\xd9"


def _make_fake_arm_state(tcp=(200.0, -10.0, 80.0), motion="reached", torque=True, holder="gui-eval"):
    return {
        "connected": True,
        "busy": False,
        "torque": torque,
        "enabled": torque,
        "motion": motion,
        "error": None,
        "tcp": {"xyz_mm": list(tcp)},
        "joints": [
            {
                "id": i,
                "name": name,
                "raw": 500 + i * 10,
                "ratio": 0.5,
                "load": 40 * i,
                "voltage": 4.8,
                "status": 0,
                "torque": 1 if torque else 0,
            }
            for i, name in enumerate(
                ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"),
                start=1,
            )
        ],
        "ownership": {
            "holder": holder,
            "lease_id": 1,
            "ttl_s": 300,
            "remaining_s": 280.0,
            "blocked": False,
            "faulted": False,
        },
    }


class FakeBroker:
    def __init__(self):
        self.calls: list[tuple[str, dict, dict | None]] = []
        self.tcp = [200.0, -10.0, 80.0]
        self.holder = None

    def __call__(self, cmd, args, *, lease=None, things_path=None):
        self.calls.append((cmd, dict(args), lease))
        if cmd == "acquire":
            self.holder = args["holder"]
            return {"ok": True, "lease": {"holder": self.holder, "lease_id": 1}}
        if cmd == "heartbeat":
            return {"ok": True}
        if cmd == "release":
            self.holder = None
            return {"ok": True}
        if cmd == "state":
            return {"ok": True, "arm": "arm_02", "state": _make_fake_arm_state(self.tcp, holder=self.holder)}
        if cmd == "step":
            idx = "xyz".index(args["axis"])
            self.tcp[idx] += float(args["mm"])
            return {"ok": True, "state": _make_fake_arm_state(self.tcp, motion="settled", holder=self.holder)}
        if cmd == "goto":
            if args.get("dry_run"):
                return {
                    "ok": True,
                    "dry_run": True,
                    "state": dict(
                        _make_fake_arm_state(self.tcp, motion="reached", holder=self.holder),
                        preview={"reachable": True, "distance_mm": 42.0, "message": "整条直线路径可解"},
                    ),
                }
            self.tcp = [float(v) for v in args["xyz"]]
            return {"ok": True, "state": _make_fake_arm_state(self.tcp, motion="reached", holder=self.holder)}
        if cmd in ("gripper", "home", "pause", "enable", "stop"):
            torque = cmd != "stop"
            return {
                "ok": True,
                "state": _make_fake_arm_state(
                    self.tcp,
                    motion="paused" if cmd == "pause" else "reached",
                    torque=torque,
                    holder=self.holder,
                ),
            }
        if cmd == "to-world":
            return {"ok": True, "xyz_mm": [227.5, -178.0, float(args.get("plane_height_mm", 0))], "rotation_deg": 180}
        if cmd == "to-pixel":
            return {"ok": True, "pixel": [344.0, 260.0], "rotation_deg": 180}
        if cmd == "find":
            return {
                "ok": True,
                "camera": "top",
                "detections": [
                    {
                        "object_id": "obj_1",
                        "label": args["query"],
                        "score": 0.92,
                        "box_px": [335.0, 249.0, 18.0, 22.0],
                        "center_px": [344.0, 260.0],
                    }
                ],
            }
        if cmd == "measure":
            return {
                "ok": True,
                "measurement": {
                    "object_id": args["query"],
                    "position_mm": [227.6, -178.1, float(args.get("plane_height_mm", 20))],
                },
            }
        return {"ok": False, "code": "unknown", "error": f"unexpected {cmd}"}


class _LimitedWriter(io.BytesIO):
    """Simulates a client disconnecting after N bytes (for MJPEG streaming tests)."""

    def __init__(self, limit: int | None = None):
        super().__init__()
        self._limit = limit

    def write(self, b):
        res = super().write(b)
        if self._limit is not None and self.tell() >= self._limit:
            raise BrokenPipeError("client closed stream")
        return res


class _FakeSocket:
    def __init__(self, raw_request: bytes, *, write_limit: int | None = None):
        self._rfile = io.BytesIO(raw_request)
        self._wfile = _LimitedWriter(write_limit)

    def makefile(self, mode, *_args, **_kwargs):
        return self._rfile if "r" in mode else self._wfile

    def sendall(self, data):
        self._wfile.write(data)


def _dispatch_http(handler_cls, method: str, path: str, body=None, headers=None, *, port: int = 8765, write_limit: int | None = None):
    hdrs = {"Host": f"127.0.0.1:{port}"}
    raw_body = b""
    if body is not None:
        raw_body = json.dumps(body).encode("utf-8")
        hdrs["Content-Type"] = "application/json"
        hdrs["Content-Length"] = str(len(raw_body))
        hdrs["X-Workbench"] = "1"
    if headers:
        hdrs.update(headers)
    head = f"{method} {path} HTTP/1.1\r\n" + "".join(f"{k}: {v}\r\n" for k, v in hdrs.items()) + "\r\n"
    sock = _FakeSocket(head.encode("utf-8") + raw_body, write_limit=write_limit)
    server = SimpleNamespace(server_port=port)
    handler_cls(sock, ("127.0.0.1", 50000), server)
    raw_resp = sock._wfile.getvalue()
    header_bytes, _, payload = raw_resp.partition(b"\r\n\r\n")
    status_line, _, header_block = header_bytes.partition(b"\r\n")
    code = int(status_line.split(b" ", 2)[1])
    parsed = BytesParser().parsebytes(header_block)
    return code, payload, dict(parsed.items())


class WorkbenchServerTests(unittest.TestCase):
    def _make(self, *, profile="tools", eval_mode=False):
        tmpdir = Path(tempfile.mkdtemp(prefix="workbench-test-"))
        broker = FakeBroker()
        seq = {"top": 0, "wrist": 0}

        def fake_frame(role):
            seq[role] += 1
            return FAKE_JPEG, {"role": role, "seq": seq[role], "rotation": 180, "age_ms": 12.5}

        feed = CameraFeedTap(reader=fake_frame)
        wb = Workbench(
            profile=profile,
            eval_mode=eval_mode,
            log_dir=tmpdir,
            auto_lease=True,
            invoke=broker,
            camera_feed=feed,
            camera_status=lambda: {
                "running": True,
                "cameras": {"top": {"rotation": 180}, "wrist": {"rotation": 180}},
                "stats": {"top": {"fps": 15.0}, "wrist": {"fps": 15.0}},
            },
        )
        wb.start()
        self.addCleanup(wb.close)
        handler_cls = make_handler(wb, host_label="127.0.0.1")
        return handler_cls, wb, broker, tmpdir

    def test_assets_config_state_and_dual_cameras(self):
        handler_cls, _, _, _ = self._make(profile="tools", eval_mode=False)
        for path, mime in (("/", "text/html"), ("/app.css", "text/css"), ("/app.js", "text/javascript")):
            code, data, hdrs = _dispatch_http(handler_cls, "GET", path)
            self.assertEqual(code, 200)
            self.assertIn(mime, hdrs.get("Content-Type", ""))
            self.assertGreater(len(data), 100)

        code, raw, _ = _dispatch_http(handler_cls, "GET", "/api/config")
        self.assertEqual(code, 200)
        cfg = json.loads(raw)
        self.assertEqual(cfg["profile"], "tools")
        self.assertTrue(cfg["capabilities"]["tools"])
        self.assertTrue(cfg["capabilities"]["geometry"])
        self.assertTrue(cfg["capabilities"]["allow_stop"])

        code, raw, _ = _dispatch_http(handler_cls, "GET", "/api/state")
        self.assertEqual(code, 200)
        st = json.loads(raw)
        self.assertTrue(st["arm_online"])
        self.assertEqual(st["state"]["tcp"]["xyz_mm"], [200.0, -10.0, 80.0])

        for role in ("top", "wrist"):
            code, data, hdrs = _dispatch_http(handler_cls, "GET", f"/api/camera/{role}/frame.jpg")
            self.assertEqual(code, 200)
            self.assertEqual(data, FAKE_JPEG)
            self.assertEqual(hdrs.get("X-Frame-Rotation"), "180")

        # Verify MJPEG stream yields a valid multipart frame
        code, data, hdrs = _dispatch_http(
            handler_cls, "GET", "/api/camera/top/stream.mjpg", write_limit=len(FAKE_JPEG) + 200
        )
        self.assertEqual(code, 200)
        self.assertIn("multipart/x-mixed-replace", hdrs.get("Content-Type", ""))
        self.assertIn(b"--frame", data)
        self.assertIn(FAKE_JPEG, data)

    def test_profile_gating_basic_vs_geometry_vs_tools(self):
        # Basic blocks both geometry and tools
        handler_cls, _, _, _ = self._make(profile="basic")
        code, _, _ = _dispatch_http(
            handler_cls, "POST", "/api/action", {"action": "to_world", "payload": {"uv": [300, 200]}}
        )
        self.assertEqual(code, 403)
        code, _, _ = _dispatch_http(
            handler_cls, "POST", "/api/action", {"action": "find", "payload": {"query": "blue block"}}
        )
        self.assertEqual(code, 403)

        # Geometry allows to_world, blocks find/measure
        handler_cls, _, _, _ = self._make(profile="geometry")
        code, raw, _ = _dispatch_http(
            handler_cls,
            "POST",
            "/api/action",
            {"action": "to_world", "payload": {"uv": [344, 260], "plane_height_mm": 20}},
        )
        self.assertEqual(code, 200)
        self.assertEqual(json.loads(raw)["reply"]["xyz_mm"], [227.5, -178.0, 20.0])
        code, _, _ = _dispatch_http(
            handler_cls, "POST", "/api/action", {"action": "find", "payload": {"query": "blue block"}}
        )
        self.assertEqual(code, 403)

        # Tools allows find + measure
        handler_cls, _, _, _ = self._make(profile="tools")
        code, raw, _ = _dispatch_http(
            handler_cls, "POST", "/api/action", {"action": "find", "payload": {"query": "blue block"}}
        )
        self.assertEqual(code, 200)
        self.assertEqual(json.loads(raw)["reply"]["detections"][0]["object_id"], "obj_1")
        code, raw, _ = _dispatch_http(
            handler_cls,
            "POST",
            "/api/action",
            {"action": "measure", "payload": {"query": "obj_1", "plane_height_mm": 20}},
        )
        self.assertEqual(code, 200)
        self.assertEqual(json.loads(raw)["reply"]["measurement"]["position_mm"], [227.6, -178.1, 20.0])

    def test_eval_mode_blocks_stop_and_lease_release(self):
        handler_cls, _, _, tmpdir = self._make(profile="tools", eval_mode=True)
        code, raw, _ = _dispatch_http(
            handler_cls, "POST", "/api/action", {"action": "stop", "payload": {"confirm": True}}
        )
        self.assertEqual(code, 403)
        self.assertFalse(json.loads(raw)["ok"])

        code, _, _ = _dispatch_http(
            handler_cls, "POST", "/api/action", {"action": "lease", "payload": {"op": "release"}}
        )
        self.assertEqual(code, 403)

        events = [json.loads(line) for line in (tmpdir / "events.jsonl").read_text().splitlines()]
        self.assertTrue(any(e.get("kind") == "blocked_action" and e.get("ui_action") == "stop" for e in events))

    def test_step_20mm_goto_dry_run_and_telemetry_logging(self):
        handler_cls, _, broker, tmpdir = self._make(profile="tools", eval_mode=False)

        # Host & CSRF checks
        code, _, _ = _dispatch_http(handler_cls, "GET", "/api/state", headers={"Host": "evil.example:8765"})
        self.assertEqual(code, 403)
        code, _, _ = _dispatch_http(handler_cls, "POST", "/api/action", {"action": "pause"}, headers={"X-Workbench": ""})
        self.assertEqual(code, 403)

        # Operator stop requires confirm=True
        code, _, _ = _dispatch_http(handler_cls, "POST", "/api/action", {"action": "stop", "payload": {}})
        self.assertEqual(code, 400)

        # Step 10mm uses direct step command
        code, _, _ = _dispatch_http(
            handler_cls, "POST", "/api/action", {"action": "step", "payload": {"axis": "x", "mm": 10}}
        )
        self.assertEqual(code, 200)
        self.assertEqual(broker.calls[-1][0], "step")
        self.assertEqual(broker.calls[-1][1], {"axis": "x", "mm": 10})

        # Step 20mm maps to relative goto from current TCP (210, -10, 80) -> (210, -10, 100)
        code, _, _ = _dispatch_http(
            handler_cls,
            "POST",
            "/api/action",
            {"action": "step", "payload": {"axis": "z", "mm": 20, "pitch": 90, "speed": 15}},
        )
        self.assertEqual(code, 200)
        self.assertEqual(broker.calls[-1][0], "goto")
        self.assertEqual(broker.calls[-1][1]["xyz"], [210.0, -10.0, 100.0])
        self.assertEqual(broker.calls[-1][1]["pitch"], 90.0)

        # Goto dry-run preserves pitch and does not mutate TCP
        code, raw, _ = _dispatch_http(
            handler_cls,
            "POST",
            "/api/action",
            {"action": "goto", "payload": {"xyz": [227.7, -178.0, 80.0], "pitch": 90, "speed": 15, "dry_run": True}},
        )
        self.assertEqual(code, 200)
        self.assertTrue(broker.calls[-1][1]["dry_run"])
        self.assertEqual(broker.calls[-1][1]["pitch"], 90.0)
        self.assertTrue(json.loads(raw)["feedback"]["preview"]["reachable"])

        # Client metadata & telemetry logged in events.jsonl
        code, _, _ = _dispatch_http(
            handler_cls,
            "POST",
            "/api/action",
            {"action": "client_meta", "payload": {"viewport": [1440, 900], "dpr": 2}},
        )
        self.assertEqual(code, 200)
        events = [json.loads(line) for line in (tmpdir / "events.jsonl").read_text().splitlines()]
        self.assertTrue(any(e.get("kind") == "client_meta" and e["meta"]["viewport"] == [1440, 900] for e in events))
        motion_events = [e for e in events if e.get("kind") == "ui_action" and e.get("command") == "step"]
        self.assertEqual(len(motion_events), 1)
        self.assertEqual(motion_events[0]["telemetry"]["min_voltage"], 4.8)
        self.assertEqual(motion_events[0]["telemetry"]["max_abs_load"], 240)

    def test_html_defaults_and_episode_recording_helpers(self):
        handler_cls, wb, _, tmpdir = self._make(profile="tools", eval_mode=True)
        code, html_bytes, _ = _dispatch_http(handler_cls, "GET", "/")
        self.assertEqual(code, 200)
        html = html_bytes.decode("utf-8")
        self.assertIn('id="input-pitch" type="number" step="5" placeholder="自动"', html)
        self.assertIn('id="input-grip-mm" type="number" min="10" max="45" step="1" value="36"', html)
        self.assertNotIn("btn-dry-run", html)

        # Episode mirroring into per-episode events.jsonl
        ep_dir = tmpdir / "01-test-ep"
        wb.begin_episode(ep_dir)
        code, _, _ = _dispatch_http(
            handler_cls, "POST", "/api/action", {"action": "step", "payload": {"axis": "x", "mm": 5}}
        )
        self.assertEqual(code, 200)
        stats = wb.end_episode()
        self.assertEqual(stats["commands"], 1)
        ep_events = [json.loads(line) for line in (ep_dir / "events.jsonl").read_text().splitlines()]
        self.assertTrue(any(e["kind"] == "episode_start" for e in ep_events))
        self.assertTrue(any(e["kind"] == "ui_action" and e["command"] == "step" for e in ep_events))
        self.assertTrue(any(e["kind"] == "episode_end" and e["commands"] == 1 for e in ep_events))

        # review_episode_video: keep vs delete
        top_mp4 = ep_dir / "top.mp4"
        wrist_mp4 = ep_dir / "wrist.mp4"
        screen_mov = ep_dir / "screen.mov"
        for f in (top_mp4, wrist_mp4, screen_mov):
            f.write_bytes(b"video")
        info = {
            "videos": {"top": {"file": "top.mp4"}, "wrist": {"file": "wrist.mp4"}},
            "screen_video": {"file": "screen.mov"},
        }
        review_episode_video(ep_dir, info, input_fn=lambda _: "k")
        self.assertEqual(info["video_status"], "kept")
        self.assertTrue(top_mp4.exists() and wrist_mp4.exists() and screen_mov.exists())

        review_episode_video(ep_dir, info, input_fn=lambda _: "d")
        self.assertEqual(info["video_status"], "deleted")
        self.assertFalse(top_mp4.exists() or wrist_mp4.exists() or screen_mov.exists())


if __name__ == "__main__":
    unittest.main()
