"""Real framework integration and fail-closed policy regressions; no devices are opened."""
from dataclasses import replace
import json
from pathlib import Path
import tempfile
import time
import threading
import unittest
from unittest.mock import Mock, patch
from urllib.error import HTTPError

import numpy as np

from eai_robot.policies.inference.artifacts import freeze_checkpoint
from eai_robot.core.contracts import JOINTS, KEYS, Manifest, UNITS, sha256, vector
from eai_robot.data.datasets import export_dataset, training_recipe
from eai_robot.policies.execution.runner import HardwareOwner, PortLease, execute_chunk, execute_policy_pilot
from eai_robot.core.observations import fake_observation, Observation
from eai_robot.data.recording import Journal, validate_episode
from eai_robot.policies.inference.runtime import FakeRuntime, LeRobotRuntime
from eai_robot.policies.execution.safety import Budgets, Gate
from eai_robot.policies.inference.transport import (
    decode_observation,
    encode_observation,
    policy_server,
    RemoteRuntime,
)

ROOT = Path(__file__).resolve().parents[1]


def fixture():
    return Manifest.load(ROOT / "tests/fixtures/policy_fake_manifest.json")


class FakeClock:
    def __init__(self):
        self.now = 10.0

    def __call__(self):
        return self.now


class ContractTests(unittest.TestCase):
    def test_units_and_joint_order_are_not_inferred(self):
        original = fixture()
        for change in ({"state_order": list(reversed(JOINTS))}, {"action_order": list(reversed(JOINTS))}, {"action_units": "degrees"}, {"framework_sha": "other"}, {"action_hz": True}, {"max_chunk_steps": 0}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                Manifest(original.path, {**original.data, **change}).validate()

    def test_unknown_semantics_and_fake_cannot_enable_motion(self):
        manifest = fixture()
        path = ROOT / "calibration/scs215_so101.json"
        data = {**manifest.data, "calibration_sha256": sha256(path)}
        Manifest(manifest.path, data).require_robot_semantics(path)
        for change in ({"state_units": "unknown"}, {"action_units": "unknown"}, {"action_mode": "unknown"}, {"calibration_sha256": "bad"}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                Manifest(manifest.path, {**data, **change}).require_robot_semantics(path)
        with self.assertRaisesRegex(ValueError, "real, matched"):
            Manifest(manifest.path, {**data, "motion_verified": True}).require_robot_semantics(path, motion=True)

    def test_duplicate_camera_source_rejected(self):
        manifest = fixture()
        data = {**manifest.data, "cameras": {**manifest.data["cameras"], "observation.images.wrist": {"source": "front", "shape": [3, 32, 32]}}}
        with self.assertRaisesRegex(ValueError, "distinct"):
            Manifest(manifest.path, data).validate()

    def test_values_are_finite_in_range_not_boolean(self):
        for value in ([0] * 5, [False] * 6, [0, 0, 0, 0, 0, -1], [101, 0, 0, 0, 0, 50], [float("nan"), 0, 0, 0, 0, 50]):
            with self.subTest(value=value), self.assertRaises(ValueError):
                vector(value)

    def test_artifacts_cannot_escape_inventory(self):
        manifest = fixture()
        for name in ("../model.safetensors", "/model.safetensors"):
            with self.assertRaises(ValueError):
                manifest.artifact_path(name)

    def test_image_dtype_layout_timing_and_missing_view(self):
        manifest = fixture()
        for change in ({"images": {}}, {"images": {"front": np.zeros((3, 32, 32), dtype=np.uint8)}}, {"images": {"front": np.zeros((32, 32, 3), dtype=float)}}, {"camera_times": {"front": float("nan")}}, {"completed_at": -1.0}):
            obs = fake_observation(manifest)
            for key, value in change.items():
                setattr(obs, key, value)
            with self.subTest(change=list(change)), self.assertRaises(ValueError):
                obs.validate(manifest)

    def test_batch_rgb_values_and_explicit_order(self):
        manifest = fixture()
        obs = fake_observation(manifest)
        obs.images["front"][..., 0] = 255
        batch = obs.model_batch(manifest)
        self.assertEqual(tuple(batch["observation.images.front"].shape), (3, 32, 32))
        self.assertEqual(float(batch["observation.images.front"][0].mean()), 1)
        self.assertEqual(float(batch["observation.images.front"][2].mean()), 0)
        self.assertEqual(batch["observation.state"].tolist(), [0, 0, 0, 0, 0, 50])


def motion_budgets(**overrides):
    return Budgets(**({"max_observation_age_s": 0.25, "max_acquisition_skew_s": 0.1,
                       "response_timeout_s": 0.25, "action_ttl_s": 0.5,
                       "max_step": 1.0, "max_tracking_error": 3.0} | overrides))


class PilotPlaybackTests(unittest.TestCase):
    def test_prefetch_uses_aligned_actions_or_replans_after_a_miss(self):
        for ready in (True, False):
            for action_steps in (2, 3):
                with self.subTest(ready=ready, action_steps=action_steps):
                    self._check_prefetch(ready, action_steps)

    def _check_prefetch(self, ready, action_steps):
        manifest = replace(fixture(), data={**fixture().data, "policy_type": "act"})
        now = [0.0]
        owner = Mock()
        owner.observe.side_effect = lambda _: replace(fake_observation(fixture()), completed_at=now[0])
        owner.feedback.return_value = np.zeros(6)
        owner.send.side_effect = lambda action, *, before_write: before_write() or dict(zip(KEYS, action))
        runtime = Mock()
        runtime.policy.config.n_action_steps = action_steps
        runtime.predict.side_effect = lambda _obs, action_steps=action_steps: (np.tile(np.arange(action_steps)[:, None], (1, 6)), 0.01)
        worker = Mock()
        worker.submit.side_effect = lambda fn, obs, **kw: Mock(result=Mock(return_value=fn(obs, **kw)),
                                                               done=Mock(return_value=ready))
        journal = Mock()

        def sleep(seconds):
            now[0] += seconds

        with (patch("eai_robot.policies.execution.runner.ThreadPoolExecutor", return_value=worker),
              patch("eai_robot.policies.execution.runner.time.perf_counter", side_effect=lambda: now[0]),
              patch("eai_robot.policies.execution.runner.time.sleep", side_effect=sleep)):
            execute_policy_pilot(owner, runtime, manifest, "test", 5.5 / manifest.data["action_hz"],
                                 np.full(6, 20), journal, chunk_steps=3, prefetch_steps=1)

        rows = [call.kwargs for call in journal.append.call_args_list]
        expected = [1, 2, 3] if ready else [0, 1, 2]
        source = "prefetch" if ready else "prefetch_missed"
        self.assertEqual([row["requested"][0] for row in rows], [0, 1, 2] + expected)
        self.assertEqual([row["plan_source"] for row in rows], ["sync"] * 3 + [source] * 3)
        self.assertEqual([row["prediction_offset"] for row in rows], [0] * 3 + [int(ready)] * 3)
        self.assertEqual(worker.submit.call_args.kwargs["action_steps"], 4)
        self.assertEqual(runtime.predict.call_args_list[0].kwargs,
                         {"action_steps": 3} if action_steps < 3 else {})

    def test_consumes_chunk_in_order_before_replanning_and_stops_at_deadline(self):
        manifest = fixture()
        observation = fake_observation(manifest)
        period = 1 / manifest.data["action_hz"]
        now = [0.0]
        feedback = observation.state.copy()
        times = []

        def send(target, *, before_write):
            before_write()
            np.copyto(feedback, target)
            times.append(now[0])
            return dict(zip(KEYS, target))

        owner = Mock()
        owner.observe.return_value = observation
        owner.feedback.side_effect = lambda: feedback.copy()
        owner.send.side_effect = send
        batch = np.tile(observation.state, (3, 1))
        batch[:, 0] = [2, 4, 6]
        runtime = Mock()
        runtime.predict.return_value = (batch, 0.0)
        journal = Mock()

        def sleep(seconds):
            now[0] += seconds

        with (patch("eai_robot.policies.execution.runner.time.perf_counter", side_effect=lambda: now[0]),
              patch("eai_robot.policies.execution.runner.time.sleep", side_effect=sleep)):
            execute_policy_pilot(owner, runtime, manifest, "test", 3.5 * period,
                                 np.ones(6), journal, chunk_steps=3)

        self.assertEqual(runtime.predict.call_count, 2)
        self.assertEqual(owner.observe.call_count, 2)
        owner.enable_motion.assert_called_once()
        np.testing.assert_allclose(times, np.arange(4) * period)
        rows = [call.kwargs for call in journal.append.call_args_list]
        self.assertEqual([(row["chunk_index"], row["chunk_step"]) for row in rows],
                         [(0, 0), (0, 1), (0, 2), (1, 0)])
        self.assertEqual([row["sent"][KEYS[0]] for row in rows], [1.0, 2.0, 3.0, 2.0])


class GateTests(unittest.TestCase):
    def setUp(self):
        self.manifest = fixture()
        self.clock = FakeClock()
        self.gate = Gate(self.manifest, motion_budgets(), clock=self.clock)
        self.obs = fake_observation(self.manifest)
        self.obs.captured_at = self.obs.completed_at = self.clock.now
        self.obs.camera_times = {"front": self.clock.now}
        self.gate.arm(self.obs.state)
        self.actions = np.repeat(self.obs.state[None], 3, axis=0)

    def test_missing_limits_stop_before_creating_ticket(self):
        gate = Gate(self.manifest, Budgets(), clock=self.clock)
        gate.arm(self.obs.state)
        with self.assertRaisesRegex(RuntimeError, "Motion requires explicit limits"):
            gate.request(self.obs)
        self.assertFalse(gate.active)
        self.assertIsNone(gate.pending)

    def test_valid_chunk_is_scheduled_without_bursting(self):
        ticket = self.gate.request(self.obs)
        self.gate.accept(ticket, self.actions)
        action = self.gate.next_action(self.obs.state, torque_ok=True)
        np.testing.assert_array_equal(action, self.obs.state)
        self.assertIsNone(self.gate.next_action(self.obs.state, torque_ok=True))
        self.clock.now += 1 / 30
        self.assertIsNotNone(self.gate.next_action(self.obs.state, torque_ok=True))

    def test_missing_schedule_stops(self):
        ticket = self.gate.request(self.obs)
        self.gate.accept(ticket, self.actions)
        self.clock.now += 0.1
        with self.assertRaisesRegex(RuntimeError, "schedule"):
            self.gate.next_action(self.obs.state, torque_ok=True)
        self.assertFalse(self.gate.active)

    def test_old_reply_cannot_restore_stopped_or_new_session(self):
        ticket = self.gate.request(self.obs)
        self.gate.stop()
        self.gate.arm(self.obs.state)
        self.assertNotEqual(ticket.session, self.gate.session)
        with self.assertRaises(RuntimeError):
            self.gate.accept(ticket, self.actions)
        self.assertEqual(self.gate.queue, [])

    def test_late_duplicate_wrong_identity_fail_closed(self):
        for mode in ("late", "sequence", "session", "manifest", "duplicate"):
            self.setUp()
            ticket = self.gate.request(self.obs)
            if mode == "late":
                self.clock.now += 0.25
            elif mode in {"sequence", "session", "manifest"}:
                ticket = replace(ticket, **{mode: 2 if mode == "sequence" else "other"})
            elif mode == "duplicate":
                self.gate.accept(ticket, self.actions)
            with self.subTest(mode=mode), self.assertRaises(RuntimeError):
                self.gate.accept(ticket, self.actions)
            self.assertFalse(self.gate.active)

    def test_stale_camera_old_state_and_skew_rejected(self):
        for mode in ("camera", "state", "skew", "future"):
            self.setUp()
            if mode == "camera":
                self.obs.camera_times["front"] -= 1
            elif mode == "state":
                self.obs.captured_at -= 1
            elif mode == "skew":
                self.obs.captured_at -= 0.15
            else:
                self.obs.completed_at += 1
            with self.subTest(mode=mode), self.assertRaises(RuntimeError):
                self.gate.request(self.obs)
            self.assertFalse(self.gate.active)

    def test_nan_out_of_range_bad_shape_oversized_and_first_jump(self):
        for mode in ("nan", "range", "shape", "oversized", "jump", "later_jump"):
            self.setUp()
            ticket = self.gate.request(self.obs)
            actions = self.actions.copy()
            if mode == "nan":
                actions[0, 0] = np.nan
            elif mode == "range":
                actions[0, 5] = -1
            elif mode == "shape":
                actions = actions[:, :5]
            elif mode == "oversized":
                actions = np.repeat(actions, 2, axis=0)
            elif mode == "jump":
                actions[0, 0] = 2
            else:
                actions[1, 0] = 2
            with self.subTest(mode=mode), self.assertRaises(RuntimeError):
                self.gate.accept(ticket, actions)
            self.assertFalse(self.gate.active)

    def test_oversized_time_horizon_rejected(self):
        self.gate = Gate(self.manifest, motion_budgets(action_ttl_s=0.05), clock=self.clock)
        self.gate.arm(self.obs.state)
        ticket = self.gate.request(self.obs)
        with self.assertRaisesRegex(RuntimeError, "deadline"):
            self.gate.accept(ticket, self.actions)

    def test_torque_alarm_tracking_step_and_expired_lease(self):
        for mode in ("torque", "alarm", "tracking", "feedback_step", "expired"):
            self.setUp()
            ticket = self.gate.request(self.obs)
            self.gate.accept(ticket, self.actions)
            feedback = self.obs.state.copy()
            if mode == "tracking":
                feedback[0] = 5
            elif mode == "feedback_step":
                feedback[0] = 2
            elif mode == "expired":
                self.clock.now += 0.6
            with self.subTest(mode=mode), self.assertRaises(RuntimeError):
                self.gate.next_action(feedback, torque_ok=mode != "torque", alarm=mode == "alarm")

    def test_disconnect_invalidates_and_records_rejection(self):
        class Disconnected:
            def predict(self, observation):
                raise ConnectionError("disconnected")
        with self.assertRaises(ConnectionError):
            execute_chunk(None, self.gate, self.obs, Disconnected())
        self.assertFalse(self.gate.active)
        self.assertIsNone(self.gate.pending)

    def test_budget_validation(self):
        for value in (0, -1, float("nan"), True):
            with self.subTest(value=value), self.assertRaises(ValueError):
                Budgets(max_step=value)


class TransportTests(unittest.TestCase):
    def test_roundtrip_preserves_rgb_without_pickle(self):
        manifest = fixture()
        obs = fake_observation(manifest)
        obs.images["front"][0, 0] = [1, 2, 3]
        decoded = decode_observation(encode_observation(obs), manifest)
        np.testing.assert_array_equal(obs.images["front"], decoded.images["front"])
        payload = encode_observation(obs)
        payload["images"]["front"]["shape"] = [4097, 32, 3]
        with self.assertRaises(ValueError):
            decode_observation(payload, manifest)

    def test_remote_endpoint_restrictions(self):
        for url in ("http://example.com", "https://127.0.0.1", "http://secret@127.0.0.1", "http://127.0.0.1/?token=secret"):
            with self.subTest(url=url), self.assertRaises(ValueError):
                RemoteRuntime(fixture(), url, token="x" * 32)

    def test_authenticated_real_http_and_manifest_mismatch(self):
        manifest = fixture()
        server = policy_server(FakeRuntime(manifest), 0, token="x" * 32)
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        try:
            url = f"http://127.0.0.1:{server.server_port}"
            runtime = RemoteRuntime(manifest, url, token="x" * 32)
            actions, elapsed = runtime.predict(fake_observation(manifest))
            self.assertEqual(actions.shape, (3, 6))
            with self.assertRaises(HTTPError) as wrong_token:
                RemoteRuntime(manifest, url, token="y" * 32).predict(fake_observation(manifest))
            self.assertEqual(wrong_token.exception.code, 401)
            altered = Manifest(manifest.path, {**manifest.data, "action_hz": 20})
            with self.assertRaises(HTTPError) as mismatch:
                RemoteRuntime(altered, url, token="x" * 32).predict(fake_observation(altered))
            self.assertEqual(mismatch.exception.code, 400)
        finally:
            server.shutdown()
            worker.join()
            server.server_close()


class RecordingTests(unittest.TestCase):
    def test_outcome_evaluation_counts_failures_and_requires_all_labels(self):
        from eai_robot.data.evaluation import evaluate_episodes, label_episode
        manifest = fixture()
        with tempfile.TemporaryDirectory() as directory:
            paths = []
            for i in range(2):
                path = Path(directory) / f"run-{i}"
                journal = Journal(path, manifest, mode="rollout")
                obs = fake_observation(manifest)
                journal.append(obs, requested=obs.state, sent=dict(zip(KEYS, obs.state)), feedback=obs.state, feedback_at=obs.completed_at + .001)
                journal.close(complete=True)
                paths.append(path)
            label_episode(paths[0], "success", "Operator observed fixed task criterion met")
            pending = evaluate_episodes(paths, manifest)
            self.assertIsNone(pending["success_rate"])
            self.assertEqual(pending["success_rate_pending_labels"], 1)
            label_episode(paths[1], "failure", "Operator observed object missed")
            report = evaluate_episodes(paths, manifest)
            self.assertEqual(report["trials"], 2)
            self.assertEqual(report["success_rate"], .5)
            self.assertEqual(report["target_feedback_error_normalized"]["max"], 0)
            self.assertTrue((paths[1] / "labels.jsonl").is_file())
            with self.assertRaises(ValueError):
                evaluate_episodes([paths[0], paths[0]], manifest)

    def test_native_dataset_export_uses_sent_labels_and_episode_split(self):
        manifest = fixture()
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            episodes = []
            for i in range(2):
                path = directory / f"episode-{i}"
                journal = Journal(path, manifest, mode="demonstration", scene_id=f"scene-{i}")
                obs = fake_observation(manifest)
                journal.append(obs, requested=[1, 0, 0, 0, 0, 50], sent=dict(zip(KEYS, obs.state)), feedback=obs.state, feedback_at=obs.completed_at + .001)
                journal.close(complete=True, outcome="success")
                episodes.append(path)
            split = directory / "split.json"
            split.write_text(json.dumps({"train": [0], "evaluation": [1]}))
            destination = directory / "dataset"
            result = export_dataset(episodes, manifest, root=destination, repo_id="local/policy_test", split_file=split)
            self.assertFalse(result["uploaded"])
            from lerobot.datasets.lerobot_dataset import LeRobotDataset
            dataset = LeRobotDataset("local/policy_test", root=destination)
            self.assertEqual(float(dataset[0]["action"][0]), 0)
            recipe = training_recipe("act", destination, "local/policy_test", output_dir="outputs/train/test")
            self.assertIn("--dataset.episodes=[0]", recipe["argv"])
            self.assertEqual(recipe["evaluation_episodes"], [1])
            # environments/training runs official LeRobot 0.7.0: Trackio flags, selectable device.
            self.assertIn("--trackio.enable=false", recipe["argv"])
            self.assertIn("--policy.device=cuda", recipe["argv"])
            self.assertNotIn("--wandb.enable=false", recipe["argv"])
            self.assertFalse(any(a.startswith("--wandb.") for a in recipe["argv"]))
            cpu = training_recipe("act", destination, "local/policy_test", output_dir="outputs/train/test", device="cpu")
            self.assertIn("--policy.device=cpu", cpu["argv"])
            with self.assertRaisesRegex(ValueError, "device"):
                training_recipe("act", destination, "local/policy_test", output_dir="outputs/train/test", device="xpu")
            split.write_text(json.dumps({"train": [0], "evaluation": [0]}))
            with self.assertRaisesRegex(ValueError, "disjoint"):
                export_dataset(episodes, manifest, root=directory / "bad", repo_id="local/policy_test", split_file=split)

    def test_operator_collection_records_actual_send_and_stop(self):
        from eai_robot.data.collection.demonstration import record_demonstration
        manifest = fixture()
        clock = FakeClock()

        class Operator:
            stop_event = threading.Event()

            def action(self, previous):
                target = previous.copy()
                target[0] += 0.25
                return target

        class Owner:
            state = np.array([0, 0, 0, 0, 0, 50.])

            def feedback(self):
                return self.state.copy()

            def health(self):
                return {"torque_ok": True, "alarm": False}

            def observe(self, task):
                return Observation(self.state.copy(), {"front": np.zeros((32, 32, 3), dtype=np.uint8)}, task, clock.now, clock.now, {"front": clock.now})

            def send(self, action, *, before_write):
                before_write()
                self.state = action.copy()
                return dict(zip(KEYS, action))

        def sleep(delay):
            clock.now += delay

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "operator"
            journal = Journal(path, manifest, mode="demonstration")
            frames = record_demonstration(Owner(), manifest, Operator(), journal, motion_budgets(), "simulated operator", .08, clock=clock, sleep=sleep)
            journal.close(complete=True, outcome="success")
            report = validate_episode(path, manifest, demonstrations=True)
            self.assertEqual(frames, report["frames"])
            self.assertEqual(report["rows"][0]["sent"][0], .25)

    def test_shadow_cannot_be_exported_as_demonstrations(self):
        manifest = fixture()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "episode"
            journal = Journal(path, manifest, mode="shadow")
            journal.append(fake_observation(manifest), requested=[0, 0, 0, 0, 0, 50])
            journal.close(complete=True)
            self.assertEqual(validate_episode(path, manifest)["frames"], 1)
            with self.assertRaisesRegex(ValueError, "successful demonstrations"):
                validate_episode(path, manifest, demonstrations=True)

    def test_sent_and_requested_differ_and_feedback_required(self):
        manifest = fixture()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "episode"
            obs = fake_observation(manifest)
            journal = Journal(path, manifest, mode="demonstration")
            journal.append(obs, requested=[1, 0, 0, 0, 0, 50], sent=dict(zip(KEYS, [0, 0, 0, 0, 0, 50])), feedback=obs.state, feedback_at=obs.completed_at + .001)
            journal.close(complete=True, outcome="success")
            report = validate_episode(path, manifest, demonstrations=True)
            self.assertEqual(report["rows"][0]["requested"][0], 1)
            self.assertEqual(report["rows"][0]["sent"][0], 0)
            row = report["rows"][0]
            row["feedback"] = None
            (path / "frames.jsonl").write_text(json.dumps(row) + "\n")
            with self.assertRaisesRegex(ValueError, "subsequent feedback"):
                validate_episode(path, manifest, demonstrations=True)

    def test_port_lease_exclusion_and_release(self):
        first = PortLease("policy-test-nonexistent-device")
        second = PortLease("policy-test-nonexistent-device")
        first.acquire()
        try:
            with self.assertRaises(RuntimeError):
                second.acquire()
        finally:
            first.release()
        second.acquire()
        second.release()


class ObserveCameraTests(unittest.TestCase):
    """observe() must take the newest captured frame, never wait for the next one.

    The upstream async_read() blocks on new_frame_event. With the camera running at the control rate that
    wait is sometimes a whole frame period, and record_demonstration then misses its per-tick cadence.
    """

    class Camera:
        """Stands in for the upstream OpenCV camera: async_read() blocks until a new frame, read_latest() does
        not. `now` supplies the clock, so a test can make the newest frame as old as it likes."""

        def __init__(self, now):
            self.thread, self.frame_lock = Mock(is_alive=lambda: True), threading.Lock()
            self.new_frame_event = threading.Event()
            self.latest_frame, self.latest_timestamp = None, None
            self.now, self.waits = now, []

        def capture(self, at):
            with self.frame_lock:
                self.latest_frame = np.zeros((32, 32, 3), dtype=np.uint8)
                self.latest_timestamp = at
            self.new_frame_event.set()

        def async_read(self, timeout_ms=200):
            # Records that the control loop asked to wait, then blocks exactly as long as the real camera would.
            self.waits.append(timeout_ms)
            self.new_frame_event.clear()
            self.new_frame_event.wait(timeout_ms / 1000)
            with self.frame_lock:
                return self.latest_frame

        def read_latest(self, max_age_ms=500):
            if self.thread is None or not self.thread.is_alive():
                raise RuntimeError("read thread is not running")
            with self.frame_lock:
                frame, timestamp = self.latest_frame, self.latest_timestamp
            if frame is None or timestamp is None:
                raise RuntimeError("has not captured any frames yet")
            if (self.now() - timestamp) * 1e3 > max_age_ms:
                raise TimeoutError("latest frame is too old")
            return frame

    def owner(self, camera):
        owner = HardwareOwner.__new__(HardwareOwner)
        owner.manifest, owner.thread_id = fixture(), threading.get_ident()
        owner.robot = Mock(cameras={"front": camera})
        owner.robot.bus.read.return_value = 0
        return owner

    def test_observe_does_not_wait_for_the_next_frame(self):
        now = [100.0]
        camera = self.Camera(lambda: now[0])
        camera.capture(99.9)
        observation = self.owner(camera).observe("task")
        self.assertEqual(camera.waits, [], "observe waited for a new camera frame")
        self.assertEqual(observation.camera_times, {"front": 99.9})
        self.assertEqual(observation.images["front"].shape, (32, 32, 3))

    def test_observe_returns_promptly_when_no_new_frame_arrives(self):
        now = [100.0]
        camera = self.Camera(lambda: now[0])
        camera.capture(99.9)
        with patch("eai_robot.policies.execution.runner.time.perf_counter", side_effect=lambda: now[0]):
            self.owner(camera).observe("task")
        # async_read() would have cleared the event and sat for its full 200 ms timeout: no new frame ever comes.
        self.assertEqual(camera.waits, [])

    def test_stale_frame_is_still_rejected(self):
        # Not waiting must not mean accepting anything: a frame older than the camera's limit is refused.
        now = [100.0]
        camera = self.Camera(lambda: now[0])
        camera.capture(99.0)
        with self.assertRaises(TimeoutError):
            self.owner(camera).observe("task")

    def test_dead_capture_thread_is_rejected(self):
        now = [100.0]
        camera = self.Camera(lambda: now[0])
        camera.capture(99.9)
        camera.thread.is_alive = lambda: False
        with self.assertRaises(RuntimeError):
            self.owner(camera).observe("task")


class RealACTTests(unittest.TestCase):
    def test_pi05_load_errors_cannot_return_random_model(self):
        from eai_robot.policies.inference.runtime import load_pi05_strict
        policy_class = Mock()
        config = Mock(device="cpu")
        with patch("safetensors.torch.load_file", side_effect=ValueError("corrupt weight file")):
            with self.assertRaisesRegex(ValueError, "corrupt weight"):
                load_pi05_strict(policy_class, config, Path("unused"))
        policy_class.assert_not_called()
        policy = policy_class.return_value
        policy._fix_pytorch_state_dict_keys.return_value = {"a": 1}
        policy._prepare_pretrained_state_dict.return_value = {"model.a": 1}
        policy.load_state_dict.side_effect = RuntimeError("missing keys")
        with patch("safetensors.torch.load_file", return_value={"a": 1}):
            with self.assertRaisesRegex(RuntimeError, "missing keys"):
                load_pi05_strict(policy_class, config, Path("unused"))
        policy.load_state_dict.assert_called_once_with({"model.a": 1}, strict=True)
        policy.eval.assert_not_called()

    def test_saved_checkpoint_offline_chunk_and_checksum_tamper(self):
        import torch
        from lerobot.configs import FeatureType, PolicyFeature, NormalizationMode
        from lerobot.policies.act.configuration_act import ACTConfig
        from lerobot.policies.act.modeling_act import ACTPolicy
        from lerobot.policies.factory import make_pre_post_processors
        from safetensors.torch import save_model
        config = ACTConfig(device="cpu", input_features={"observation.state": PolicyFeature(FeatureType.STATE, (6,)), "observation.images.front": PolicyFeature(FeatureType.VISUAL, (3, 32, 32))}, output_features={"action": PolicyFeature(FeatureType.ACTION, (6,))}, chunk_size=3, n_action_steps=3, dim_model=32, n_heads=4, dim_feedforward=64, n_encoder_layers=1, n_decoder_layers=1, n_vae_encoder_layers=1, pretrained_backbone_weights=None, normalization_mapping={"VISUAL": NormalizationMode.IDENTITY, "STATE": NormalizationMode.MEAN_STD, "ACTION": NormalizationMode.MEAN_STD})
        stats = {"observation.state": {"mean": torch.ones(6) * 10, "std": torch.ones(6) * 2}, "action": {"mean": torch.ones(6) * 5, "std": torch.ones(6) * 3}}
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "checkpoint"
            root.mkdir()
            config.save_pretrained(root)
            model = ACTPolicy(config)
            save_model(model, root / "model.safetensors")
            pre, post = make_pre_post_processors(config, dataset_stats=stats)
            pre.save_pretrained(root)
            post.save_pretrained(root)
            manifest = freeze_checkpoint(root, Path(directory) / "manifest.json", revision="a" * 40, action_hz=30)
            runtime = LeRobotRuntime(manifest)
            obs = fake_observation(manifest)
            batch = runtime.pre(obs.model_batch(manifest))
            np.testing.assert_allclose(batch["observation.state"].numpy()[0], [-5, -5, -5, -5, -5, 20], atol=1e-5)
            actions, elapsed = runtime.predict(obs)
            self.assertEqual(actions.shape, (3, 6))
            self.assertTrue(np.isfinite(actions).all())
            # Verify official unnormalization exactly once, using the same model output.
            with torch.inference_mode():
                raw = runtime.policy.predict_action_chunk(runtime.pre(obs.model_batch(manifest)))
            np.testing.assert_allclose(actions, raw.numpy()[0] * 3 + 5, atol=1e-5)
            config_path = root / "config.json"
            config_path.write_text(config_path.read_text() + " ")
            with self.assertRaisesRegex(ValueError, "checksum"):
                manifest.verify_files()


if __name__ == "__main__":
    unittest.main()
