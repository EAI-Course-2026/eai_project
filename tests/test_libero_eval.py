"""Offline M1 tests: LiberoRobotAdapter, paired AB/BA runner, and HTTP perception server."""
from __future__ import annotations

import io
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from eai_robot.harness.eval.libero_adapter import LiberoCameraCalibration, LiberoRobotAdapter
from eai_robot.harness.eval.libero_runner import run_paired_ablation
from eai_robot.harness.model_io.contracts import ChatReply, ToolCall
from eai_robot.harness.robot.demo import HarnessDemoProvider
from eai_robot.perception.client import HttpPerceptionClient
from eai_robot.perception.detection.color_blob import ColorBlobDetector
from eai_robot.perception.server import handle_perception_request


class FakeLiberoEnv:
    """Minimal duck-typed LIBERO env with depth map, EEF kinematics, and goal check."""

    flip_images = False

    def __init__(self, target_m=(0.25, 0.0, 0.05)):
        self.target_m = np.asarray(target_m, dtype=float)
        self.eef_m = np.array([0.20, 0.0, 0.15], dtype=float)
        self.gripper = -1.0
        self.steps = 0

    def _obs(self):
        img = np.full((240, 320, 3), (120, 120, 120), dtype=np.uint8)
        # Blue object near center (160, 120)
        img[100:140, 140:180] = (30, 80, 230)
        depth = np.full((240, 320), 0.50, dtype=float)
        return {
            "agentview_image": img,
            "agentview_depth": depth,
            "robot0_eye_in_hand_image": img,
            "robot0_eye_in_hand_depth": depth,
            "robot0_eef_pos": self.eef_m.copy(),
        }

    def reset(self):
        self.eef_m = np.array([0.20, 0.0, 0.15], dtype=float)
        self.gripper = -1.0
        self.steps = 0
        return self._obs()

    def set_init_state(self, state):
        if isinstance(state, (list, tuple)) and len(state) == 3:
            self.eef_m = np.asarray(state, dtype=float)
        return self._obs()

    def step(self, action):
        self.steps += 1
        self.eef_m = self.eef_m + np.asarray(action[:3], dtype=float) * 0.02
        self.gripper = float(action[6])
        done = self.check_success()
        return self._obs(), 1.0 if done else 0.0, done, {}

    def check_success(self):
        return float(np.linalg.norm(self.eef_m - self.target_m)) <= 0.015 and self.gripper > 0.5


def _top_down_cal() -> dict[str, LiberoCameraCalibration]:
    # Camera at (0.25, 0.0, 0.55) looking straight down (-Z_world = +Z_cam)
    k = np.array([[200.0, 0.0, 160.0], [0.0, 200.0, 120.0], [0.0, 0.0, 1.0]], dtype=float)
    w_t_c = np.eye(4, dtype=float)
    w_t_c[:3, :3] = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])
    w_t_c[:3, 3] = np.array([0.25, 0.0, 0.55])
    cal = LiberoCameraCalibration("agentview", 320, 240, k, w_t_c)
    return {"agentview": cal, "robot0_eye_in_hand": cal}


class LiberoAdapterTests(unittest.TestCase):
    def test_look_depth_projection_goto_gripper_and_success(self):
        env = FakeLiberoEnv(target_m=(0.25, 0.0, 0.05))
        adapter = LiberoRobotAdapter(env, task_name="pick_blue", step_budget=100, calibrations=_top_down_cal())
        adapter.reset()

        obs = adapter.look("top")
        self.assertEqual((obs.width, obs.height), (320, 240))

        # Center pixel (160, 120) at depth 0.50 m -> (250, 0, 50) mm
        pt = adapter.to_world((160.0, 120.0), observation=obs)
        self.assertEqual(pt.source, "sim_depth")
        self.assertAlmostEqual(pt.xyz_mm[0], 250.0, delta=0.5)
        self.assertAlmostEqual(pt.xyz_mm[1], 0.0, delta=0.5)
        self.assertAlmostEqual(pt.xyz_mm[2], 50.0, delta=0.5)

        uv = adapter.to_pixel(pt, observation=obs)
        self.assertAlmostEqual(uv[0], 160.0, delta=0.5)
        self.assertAlmostEqual(uv[1], 120.0, delta=0.5)

        state = adapter.goto(250.0, 0.0, 50.0)
        self.assertEqual(state["motion"], "reached")
        adapter.gripper("close")
        self.assertTrue(adapter.check_success())
        self.assertGreater(adapter.env_steps, 0)


class PairedLiberoRunnerTests(unittest.TestCase):
    def test_paired_ab_ba_ablation_runner_produces_summary(self):
        class _Provider(HarnessDemoProvider):
            def __init__(self):
                super().__init__()
                self._turn = 0

            def complete(self, request, *, cancel):
                self._turn += 1
                is_rua = "robo.goto(" in request.messages[0]["content"]
                if self._turn == 1:
                    if is_rua:
                        code = (
                            'robo.look("top"); objs = robo.find("blue cube"); '
                            'm = robo.measure(objs[0].object_id); '
                            'robo.goto(*m.position_mm); robo.gripper("close")'
                        )
                    else:
                        code = 'robo.look("top"); robo.step("x", 5)'
                    call = ToolCall("c1", "python", {"code": code})
                else:
                    call = ToolCall("c2", "finish", {"status": "success", "summary": "done"})
                return ChatReply(request.request_id, request.session_id, request.generation,
                                 tool_calls=(call,), finish_reason="tool_calls")

        tasks = [
            {"task_id": "00_pick_blue", "init_state_id": 0, "language": "pick up the blue cube"},
            {"task_id": "00_pick_blue", "init_state_id": 1, "language": "pick up the blue cube"},
        ]
        with tempfile.TemporaryDirectory() as tmp:
            report = run_paired_ablation(
                tasks,
                env_factory=lambda item: LiberoRobotAdapter(
                    FakeLiberoEnv(target_m=(0.25, 0.0, 0.05)),
                    task_name=item["task_id"],
                    calibrations=_top_down_cal(),
                ),
                provider_factory=_Provider,
                output_dir=tmp,
                profiles=("minimal", "rua"),
            )
            self.assertEqual(report["paired_episodes"], 2)
            self.assertEqual(report["counts"]["only_treatment"], 2)
            self.assertEqual(report["delta_percentage_points"], 100.0)
            self.assertTrue((Path(tmp) / "ablation_summary.json").is_file())


class PerceptionHttpServerTests(unittest.TestCase):
    def test_client_and_server_handler_roundtrip(self):
        backend = ColorBlobDetector()

        class _Resp(io.BytesIO):
            def __enter__(self):
                return self

            def __exit__(self, *exc):
                return False

        def opener(req, timeout):
            path = req.selector
            body = json.loads(req.data.decode("utf-8")) if req.data else None
            code, payload = handle_perception_request(backend, req.get_method(), path, body)
            self.assertEqual(code, 200)
            return _Resp(json.dumps(payload).encode("utf-8"))

        client = HttpPerceptionClient("http://127.0.0.1:8100", name="color-blob", opener=opener)
        health = client.health()
        self.assertEqual(health["status"], "ok")

        img = np.full((240, 320, 3), (120, 120, 120), dtype=np.uint8)
        img[100:140, 140:180] = (30, 80, 230)
        dets = client.detect(img, query="blue cube")
        self.assertEqual(len(dets), 1)
        self.assertIsNotNone(dets[0].mask)
        self.assertAlmostEqual(dets[0].center_px[0], 160.0, delta=2.0)

        segs = client.segment(img, text="blue cube")
        self.assertEqual(len(segs), 1)
        self.assertIsNotNone(segs[0].mask)


if __name__ == "__main__":
    unittest.main()
