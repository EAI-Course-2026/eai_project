"""Offline tests for the standard PolicyRunner / PolicyRegistry invocation API."""
from __future__ import annotations

import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import time
import unittest
from unittest.mock import patch

import numpy as np

from eai_robot.core.contracts import JOINTS, OFFICIAL_SHA
from eai_robot.core.observations import Observation
from eai_robot.policies import (
    PILOT_ACKNOWLEDGE,
    PolicyRegistry,
    PolicyRunner,
    PolicySpec,
)

CAL_SHA = "a" * 64


def _playback_clock():
    now = time.perf_counter()

    def sleep(seconds):
        nonlocal now
        now += seconds

    return SimpleNamespace(perf_counter=lambda: now, monotonic=time.monotonic, sleep=sleep)


def _write_test_manifest(directory: Path, *, policy_type: str = "act", max_chunk_steps: int = 6) -> Path:
    manifest_path = directory / "manifest.json"
    data = {
        "schema_version": 1,
        "policy_type": policy_type,
        "framework_sha": OFFICIAL_SHA,
        "model_id": "local",
        "revision": "b" * 64,
        "checkpoint": "model",
        "files": {
            "config.json": "c" * 64,
            "model.safetensors": "d" * 64,
            "policy_preprocessor.json": "e" * 64,
            "policy_postprocessor.json": "f" * 64,
        },
        "assets": {},
        "state_order": list(JOINTS),
        "action_order": list(JOINTS),
        "state_units": "scs215_calibrated_percent",
        "action_units": "scs215_calibrated_percent",
        "action_mode": "absolute",
        "action_hz": 50,
        "max_chunk_steps": max_chunk_steps,
        "cameras": {
            "observation.images.top": {"source": "top", "shape": [3, 16, 16]},
            "observation.images.wrist": {"source": "wrist", "shape": [3, 16, 16]},
        },
        "calibration_sha256": CAL_SHA,
        "motion_verified": False,
        "compatibility_evidence": "offline unit test fixture",
    }
    manifest_path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    return manifest_path


def _write_pilot_limits(directory: Path) -> Path:
    limits_path = directory / "pilot-limits.json"
    data = {
        "calibration_sha256": CAL_SHA,
        "action_hz": 50,
        "action_order": list(JOINTS),
        "max_step_per_joint": [5.0, 5.0, 5.0, 5.0, 5.0, 5.0],
        "training_frames": 100,
    }
    limits_path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    return limits_path


class _StubRuntime:
    def __init__(self, *, action_steps: int = 6) -> None:
        self.action_steps = action_steps
        self.calls: list[int | None] = []
        self.closed = False

    def predict(self, observation: Observation, *, action_steps: int | None = None) -> tuple[np.ndarray, float]:
        self.calls.append(action_steps)
        horizon = self.action_steps if action_steps is None else action_steps
        base = np.asarray(observation.state, dtype=np.float32)
        chunk = np.repeat(base[None, :], horizon, axis=0)
        return chunk, 0.005

    def close(self) -> None:
        self.closed = True


class _FakeHardwareOwner:
    def __init__(self) -> None:
        self.connected_motion: list[bool] = []
        self.motion_enabled = False
        self.closed = False
        self.sent_targets: list[np.ndarray] = []
        self._state = np.array([0.0, -10.0, 20.0, 15.0, -30.0, 10.0], dtype=np.float32)

    def connect(self, *, motion: bool = False) -> None:
        self.connected_motion.append(motion)

    def enable_motion(self) -> None:
        self.motion_enabled = True

    def observe(self, task: str) -> Observation:
        now = time.perf_counter()
        img = np.zeros((16, 16, 3), dtype=np.uint8)
        return Observation(
            self._state.copy(),
            {"top": img, "wrist": img.copy()},
            task,
            now,
            now,
            {"top": now, "wrist": now},
        )

    def feedback(self) -> np.ndarray:
        return self._state.copy()

    def send(self, action: np.ndarray, *, before_write=None) -> dict[str, float]:
        if before_write is not None:
            before_write()
        arr = np.asarray(action, dtype=np.float32)
        self.sent_targets.append(arr)
        self._state = arr.copy()
        return {f"{j}.pos": float(v) for j, v in zip(JOINTS, arr)}

    def close(self) -> None:
        self.closed = True


class PolicyServiceTests(unittest.TestCase):
    def test_describe_reads_contract_without_opening_hardware(self) -> None:
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            manifest_path = _write_test_manifest(root)
            spec = PolicySpec(name="act-b-10k", manifest_path=manifest_path, device="mps")
            runner = PolicyRunner(spec)
            status = runner.describe()
            self.assertEqual(status.name, "act-b-10k")
            self.assertEqual(status.policy_type, "act")
            self.assertEqual(status.calibration_sha256, CAL_SHA)
            self.assertEqual(status.cameras, ("top", "wrist"))
            self.assertEqual(status.execution_mode, "in_process")
            self.assertEqual(status.device, "mps")
            self.assertFalse(status.motion_verified)
            self.assertEqual(status.to_dict()["cameras"], ["top", "wrist"])

    def test_predict_delegates_to_runtime(self) -> None:
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            manifest_path = _write_test_manifest(root)
            runtime = _StubRuntime(action_steps=6)
            runner = PolicyRunner(PolicySpec(name="act-b-10k", manifest_path=manifest_path), runtime=runtime)
            owner = _FakeHardwareOwner()
            obs = owner.observe("Put the blue cube in the box.")
            actions, latency = runner.predict(obs, action_steps=4)
            self.assertEqual(actions.shape, (4, 6))
            self.assertAlmostEqual(latency, 0.005)
            self.assertEqual(runtime.calls, [4])

    def test_run_shadow_never_enables_motion_and_records_journal(self) -> None:
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            manifest_path = _write_test_manifest(root)
            runtime = _StubRuntime()
            owner = _FakeHardwareOwner()
            runner = PolicyRunner(PolicySpec(name="act-b-10k", manifest_path=manifest_path), runtime=runtime)
            out_dir = root / "shadow-out"
            result = runner.run_shadow(
                task="Put the blue cube in the box.",
                duration_s=0.05,
                output_dir=out_dir,
                owner=owner,
            )
            self.assertTrue(result.ok)
            self.assertEqual(result.status, "shadow_completed")
            self.assertEqual(result.steps_executed, 0)
            self.assertGreaterEqual(result.chunks_executed, 1)
            self.assertEqual(owner.connected_motion, [False])
            self.assertFalse(owner.motion_enabled)
            self.assertEqual(len(owner.sent_targets), 0)
            self.assertTrue(owner.closed)
            self.assertTrue((out_dir / "episode.json").is_file())
            self.assertTrue((out_dir / "frames.jsonl").is_file())

    def test_run_pilot_rejects_without_explicit_authorization(self) -> None:
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            manifest_path = _write_test_manifest(root)
            limits_path = _write_pilot_limits(root)
            owner = _FakeHardwareOwner()
            runner = PolicyRunner(
                PolicySpec(name="act-b-10k", manifest_path=manifest_path, pilot_limits_path=limits_path),
                runtime=_StubRuntime(),
            )
            res1 = runner.run_pilot(
                task="Put the blue cube in the box.",
                duration_s=0.1,
                output_dir=root / "pilot-1",
                enable_motion=False,
                acknowledge=PILOT_ACKNOWLEDGE,
                owner=owner,
            )
            self.assertFalse(res1.ok)
            self.assertEqual(res1.status, "rejected")
            self.assertEqual(res1.error_code, "motion_not_authorized")
            self.assertEqual(owner.connected_motion, [])

            res2 = runner.run_pilot(
                task="Put the blue cube in the box.",
                duration_s=0.1,
                output_dir=root / "pilot-2",
                enable_motion=True,
                acknowledge="WRONG",
                owner=owner,
            )
            self.assertFalse(res2.ok)
            self.assertEqual(res2.error_code, "motion_not_authorized")

    def test_run_pilot_executes_bounded_chunk_with_prefetch(self) -> None:
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            manifest_path = _write_test_manifest(root)
            limits_path = _write_pilot_limits(root)
            owner = _FakeHardwareOwner()
            runner = PolicyRunner(
                PolicySpec(
                    name="act-b-10k",
                    manifest_path=manifest_path,
                    pilot_limits_path=limits_path,
                    chunk_steps=2,
                    prefetch_steps=1,
                ),
                runtime=_StubRuntime(),
            )
            out_dir = root / "pilot-ok"
            with patch("eai_robot.policies.execution.runner.time", _playback_clock()):
                result = runner.run_pilot(
                    task="Put the blue cube in the box.",
                    duration_s=0.12,
                    output_dir=out_dir,
                    enable_motion=True,
                    acknowledge=PILOT_ACKNOWLEDGE,
                    owner=owner,
                )
            self.assertTrue(result.ok, result.message)
            self.assertEqual(result.status, "completed")
            self.assertTrue(owner.motion_enabled)
            self.assertTrue(owner.closed)
            self.assertGreaterEqual(result.steps_executed, 2)
            self.assertGreaterEqual(result.chunks_executed, 1)
            self.assertIsNotNone(result.inference_p50_ms)
            self.assertTrue(sum(result.plan_sources.values()) == result.chunks_executed)

    def test_registry_lists_describes_and_resolves_policies(self) -> None:
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            manifest_path = _write_test_manifest(root)
            reg = PolicyRegistry([PolicySpec(name="act-b-10k", manifest_path=manifest_path)])
            self.assertEqual(reg.list(), ("act-b-10k",))
            statuses = reg.describe_all()
            self.assertEqual(len(statuses), 1)
            self.assertEqual(statuses[0].name, "act-b-10k")
            runner = reg.get("act-b-10k")
            self.assertEqual(runner.describe().policy_type, "act")
            with self.assertRaises(KeyError):
                reg.get("missing-policy")

    def test_hardware_config_resolves_workstation_toml_and_device_names(self) -> None:
        from eai_robot.policies.execution.runner import load_hardware_config, resolve_camera_configs

        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            cal = root / "arm_02.json"
            cal.write_text("{}", encoding="utf-8")
            hw_toml = root / "hardware.local.toml"
            hw_toml.write_text(
                f"""
[arms.arm_02]
port = "/dev/cu.fake-b"
calibration = "{cal}"

[teleop]
leader = "arm_01"
follower = "arm_02"

[teleop.cameras.top]
device = "icspring camera"
width = 640
height = 480
fps = 60
rotation = 180

[teleop.cameras.wrist]
device = "GENERAL WEBCAM"
width = 640
height = 480
fps = 30
rotation = 180
""",
                encoding="utf-8",
            )
            ws_toml = root / "workstation.local.toml"
            ws_toml.write_text(
                f"""
hardware = "{hw_toml}"
[robot]
arm = "arm_02"
[cameras.top]
frame = "cam_top"
[cameras.wrist]
frame = "cam_wrist"
""",
                encoding="utf-8",
            )
            delegate_json = root / "b.hardware.local.json"
            delegate_json.write_text(json.dumps({"workstation": str(ws_toml)}), encoding="utf-8")

            loaded = load_hardware_config(delegate_json)
            self.assertEqual(loaded["arm"], "arm_02")
            self.assertEqual(loaded["port"], "/dev/cu.fake-b")
            self.assertEqual(loaded["cameras"]["top"]["device"], "icspring camera")
            self.assertEqual(loaded["cameras"]["top"]["rotation"], 180)
            self.assertEqual(loaded["cameras"]["wrist"]["device"], "GENERAL WEBCAM")

            fake_devices = [
                {"index": 1, "name": "GENERAL WEBCAM"},
                {"index": 0, "name": "icspring camera"},
                {"index": 2, "name": "MacBook Pro相机"},
            ]
            resolved = resolve_camera_configs(loaded["cameras"], device_lister=lambda: fake_devices)
            self.assertEqual(resolved["top"]["index_or_path"], 0)
            self.assertEqual(resolved["wrist"]["index_or_path"], 1)
            self.assertNotIn("device", resolved["top"])

            with self.assertRaisesRegex(RuntimeError, "unique external device"):
                resolve_camera_configs(
                    loaded["cameras"],
                    device_lister=lambda: [{"index": 0, "name": "icspring camera"}],
                )

    def test_observation_model_batch_rejects_aspect_ratio_distortion(self) -> None:
        from eai_robot.core.contracts import Manifest

        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            manifest = Manifest.load(_write_test_manifest(root))
            now = time.perf_counter()
            bad_top = np.zeros((16, 32, 3), dtype=np.uint8)
            good_wrist = np.zeros((16, 16, 3), dtype=np.uint8)
            obs = Observation(
                np.zeros(6, dtype=np.float32),
                {"top": bad_top, "wrist": good_wrist},
                "Put the blue cube in the box.",
                now,
                now,
                {"top": now, "wrist": now},
            )
            with self.assertRaisesRegex(ValueError, "aspect ratio mismatch"):
                obs.model_batch(manifest)

    @unittest.skipUnless(shutil.which("ffmpeg"), "ffmpeg required for video encoding")
    def test_dual_view_video_recorder_writes_playable_mp4(self) -> None:
        import threading
        from eai_robot.policies.execution.video import DualViewVideoRecorder

        class _FakeCam:
            def __init__(self, color):
                self.frame_lock = threading.Lock()
                self.latest_frame = np.full((480, 640, 3), color, dtype=np.uint8)

        with TemporaryDirectory() as tmp:
            out_mp4 = Path(tmp) / "demo.mp4"
            cams = {"top": _FakeCam((40, 120, 200)), "wrist": _FakeCam((60, 180, 90))}
            rec = DualViewVideoRecorder(cams, out_mp4, fps=30.0, task="Put the blue cube in the box.")
            rec.start()
            try:
                deadline = time.monotonic() + 5
                while rec.frames_written < 3 and rec.error is None and time.monotonic() < deadline:
                    time.sleep(0.02)
            finally:
                stats = rec.stop()
            self.assertIsNone(stats["error"])
            self.assertGreaterEqual(stats["frames_written"], 3)
            self.assertTrue(out_mp4.is_file())
            self.assertGreater(out_mp4.stat().st_size, 1000)

    def test_broker_policy_owner_and_cli_mcp_integration(self) -> None:
        import cv2
        from eai_robot.calibration.servo.results import JointCalibration
        from eai_robot.interfaces.cli.robot import dispatch as cli_dispatch
        from eai_robot.interfaces.cli.robot_tools import RobotTools
        from eai_robot.policies.execution.broker_owner import (
            calibrated_percent_to_raw,
            raw_to_calibrated_percent,
            run_broker_policy,
        )
        from eai_robot.runtime.arm_broker import translate

        cal = {
            "shoulder_pan": JointCalibration(1, 0, 0, 100, 900),
            "shoulder_lift": JointCalibration(2, 1, 0, 100, 900),
            "elbow_flex": JointCalibration(3, 0, 0, 100, 900),
            "wrist_flex": JointCalibration(4, 0, 0, 100, 900),
            "wrist_roll": JointCalibration(5, 0, 0, 100, 900),
            "gripper": JointCalibration(6, 0, 0, 300, 700),
        }
        q = np.array([0.0, -25.0, 50.0, 10.0, -40.0, 25.0], dtype=float)
        raw = calibrated_percent_to_raw(q, cal)
        q_back = raw_to_calibrated_percent(raw, cal)
        np.testing.assert_allclose(q_back, q, atol=0.5)

        cmd, payload = translate("run_policy", {"task": "Put the blue cube in the box.", "duration_s": 5})
        self.assertEqual(cmd, "robot_policy")
        self.assertEqual(payload["duration_s"], 5.0)
        with self.assertRaises(ValueError):
            translate("run_policy", {"task": "", "duration_s": 5})

        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            manifest_path = _write_test_manifest(root)
            limits_path = _write_pilot_limits(root)

            # Build fake ArmDeskService & CameraBroker Observer
            ok_enc, buf = cv2.imencode(".jpg", np.zeros((16, 16, 3), dtype=np.uint8))
            self.assertTrue(ok_enc)
            jpeg_bytes = buf.tobytes()

            class _FakeObserver:
                def read(self, role, max_age_ms=500, timeout=1.0):
                    return jpeg_bytes, {"monotonic": time.monotonic(), "width": 16, "height": 16, "rotation": 180}

            state_raw = dict(raw)
            guard_calls = []
            verified_goals = []

            class _FakeBackend:
                def sync_positions(self, goals):
                    state_raw.update(goals)

            class _FakeArm:
                def __init__(self):
                    self.backend = _FakeBackend()

                def positions(self):
                    return dict(state_raw)

                def _verify_goals(self, goals):
                    verified_goals.append(dict(goals))

            class _FakeService:
                def __init__(self):
                    self.calibration = cal
                    self.calibration_path = None
                    self.arm = _FakeArm()
                    self.state = {"connected": True, "control_enabled": True}
                    self.last_policy_result = None
                    self.targets = None
                    self.motion_state = None

                def _motion_guard(self):
                    guard_calls.append(True)

                def _set(self, **kwargs):
                    if "targets" in kwargs:
                        self.targets = kwargs["targets"]
                    if "motion_state" in kwargs:
                        self.motion_state = kwargs["motion_state"]

                def _refresh(self):
                    pass

            svc = _FakeService()
            out_dir = root / "broker-policy-out"
            clock = _playback_clock()
            with (patch("eai_robot.policies.execution.runner.time", clock),
                  patch("eai_robot.policies.execution.broker_owner.time", clock)):
                result = run_broker_policy(
                    svc,
                    {
                        "task": "Put the blue cube in the box.",
                        "duration_s": 0.12,
                        "manifest": str(manifest_path),
                        "limits": str(limits_path),
                        "chunk_steps": 2,
                        "prefetch_steps": 1,
                        "output": str(out_dir),
                    },
                    observer=_FakeObserver(),
                    runtime=_StubRuntime(),
                )
            self.assertTrue(result["ok"])
            self.assertEqual(result["status"], "completed")
            self.assertGreaterEqual(result["steps_executed"], 2)
            self.assertGreaterEqual(len(guard_calls), 2)
            self.assertGreaterEqual(len(verified_goals), 2)
            self.assertEqual(svc.motion_state, "reached")
            self.assertEqual(svc.last_policy_result, result)

            # Verify ./robot run-policy CLI dispatch & MCP RobotTools exposure
            seen_calls = []

            def _fake_broker(action, args, lease=None):
                seen_calls.append((action, args, lease))
                return {"ok": True, "policy": {"status": "completed"}}

            cli_res = cli_dispatch(
                "run-policy",
                {"task": "Put the blue cube in the box.", "duration_s": 10.0, "chunk_steps": 30},
                lease={"lease_id": 1},
                broker_request=_fake_broker,
            )
            self.assertTrue(cli_res["ok"])
            self.assertEqual(seen_calls[-1][0], "run_policy")

            mcp_readonly = RobotTools(["top", "wrist"], broker_request=_fake_broker, profile="rua", enable_motion=False)
            self.assertNotIn("run_policy", {t["name"] for t in mcp_readonly.tools()})

            mcp_motion = RobotTools(["top", "wrist"], broker_request=_fake_broker, profile="rua", enable_motion=True)
            self.assertIn("run_policy", {t["name"] for t in mcp_motion.tools()})
            mcp_reply = mcp_motion.call({"name": "run_policy", "arguments": {"task": "Put the blue cube in the box.", "duration_s": 12}})
            self.assertFalse(mcp_reply.get("isError", False))
            self.assertEqual(seen_calls[-1][0], "run_policy")


if __name__ == "__main__":
    unittest.main()
