"""Offline tests of B input, bounded A motion and the terminal recording lifecycle."""

from contextlib import redirect_stderr, redirect_stdout
import io
import json
import os
from pathlib import Path
import pty
import tempfile
import termios
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from eai_robot.applications.tools import demos
from eai_robot.calibration.servo.results import DEFAULT_FEEDBACK_SLACK
from eai_robot.policy.contracts import JOINTS, KEYS, Manifest
from eai_robot.policy.data.recording import Journal, validate_episode
from eai_robot.policy.execution.leader_follower import GripperFollow, follow, leader_state, passive_state
from eai_robot.policy.execution.runner import HardwareOwner
from eai_robot.policy.execution.safety import Budgets
from eai_robot.policy.observations import Observation


class Clock:
    now = 10.0

    def __call__(self):
        return self.now


class Follower:
    def __init__(self, clock):
        self.clock = clock
        self.state = np.array([25., 0, 0, 0, 0, 40.])
        self.actions = []
        self.robot = SimpleNamespace(
            calibration={name: SimpleNamespace(range_min=0, range_max=800) for name in JOINTS}
        )

    def feedback(self):
        return self.state.copy()

    def observe(self, task):
        return Observation(self.feedback(), {"front": np.full((32, 32, 3), 87, dtype=np.uint8)},
                           task, self.clock.now, self.clock.now, {"front": self.clock.now})

    def gripper_diagnostics(self):
        return {"load_raw": 0, "voltage_v": 7.4}

    def send(self, target, *, before_write):
        before_write()
        self.actions.append(target.copy())
        self.state += (target - self.state) / 2
        return dict(zip(KEYS, target))


class ABTeleoperationTests(unittest.TestCase):
    def setUp(self):
        self.base = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.session = self.base / "session"
        self.clock = Clock()
        self.follower = Follower(self.clock)
        self.leader = Mock()
        self.leader.robot.calibration = {
            name: SimpleNamespace(range_min=0, range_max=400) for name in JOINTS
        }
        fake = Path(__file__).resolve().parents[1] / "tests/fixtures/policy_fake_manifest.json"
        manifest = Manifest.load(fake)
        data = dict(manifest.data, action_hz=15)
        self.manifest = Manifest(manifest.path, data)

    def test_formal_dual_capture_requires_top_and_wrist(self):
        for settings in ({}, {"cameras": {"top": {}}}, {"cameras": {"wrist": {}}}):
            with self.subTest(settings=settings):
                with self.assertRaisesRegex(ValueError, "同时配置"):
                    demos.follower_cameras(settings, require_dual=True)
        cameras = demos.follower_cameras({"cameras": {
            "top": {"index_or_path": 2}, "wrist": {"index_or_path": 3, "fps": 30, "rotation": 180},
        }}, require_dual=True)
        self.assertEqual(tuple(cameras), ("top", "wrist"))
        self.assertEqual(cameras["wrist"]["rotation"], 180)

    def test_recording_rotation_preserves_sensor_mode_and_tracks_output_shape(self):
        from lerobot.cameras.opencv import OpenCVCamera, OpenCVCameraConfig

        calibration = self.base / "calibration.json"
        calibration.write_text("{}")
        arm = {"calibration": str(calibration)}
        settings = {"cameras": {"wrist": {
            "index_or_path": 0, "width": 640, "height": 480, "fps": 30,
        }}}
        manifest_path = self.session / "manifest.json"
        unrotated = demos.capture_manifest(manifest_path, arm, arm, demos.follower_cameras(settings), 15)
        demos.setup_manifest(self.session, unrotated)

        for angle, native in ((90, 90), (180, 180), (270, -90)):
            with self.subTest(angle=angle):
                settings["cameras"]["wrist"]["rotation"] = angle
                cameras = demos.follower_cameras(settings)
                camera = OpenCVCamera(OpenCVCameraConfig(**cameras["wrist"]))
                self.assertEqual(cameras["wrist"]["rotation"], native)
                self.assertEqual((camera.capture_width, camera.capture_height), (640, 480))
                manifest = demos.capture_manifest(manifest_path, arm, arm, cameras, 15)
                shape = [3, 480, 640] if angle == 180 else [3, 640, 480]
                self.assertEqual(manifest.data["cameras"]["observation.images.wrist"]["shape"], shape)
                self.assertEqual(manifest.data["capture_modes"]["wrist"], {
                    "width": 640, "height": 480, "fps": 30, "rotation": angle,
                })
                with self.assertRaisesRegex(ValueError, "另开一个录制目录"):
                    demos.setup_manifest(self.session, manifest)

    def test_b_input_controls_a_and_only_a_observation_is_exported(self):
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
        from eai_robot.policy.data.datasets import export_dataset

        paths = []
        for i in range(2):
            path = self.base / f"episode-{i}"
            journal = Journal(path, self.manifest, mode="demonstration", scene_id=f"scene-{i}")
            b0 = np.array([-50., 0, 0, 0, 0, 50.])
            b1 = b0 + np.array([4., 0, 0, 0, 0, 0])

            def read_key(timeout):
                self.clock.now += timeout
                return "s" if journal.index == 2 else None

            start_a = self.follower.state.copy()
            reference = demos.alignment(self.leader, self.follower, b0, start_a)
            self.leader.feedback.return_value = b1
            frames = follow(self.leader, self.follower, self.manifest, journal, "pick the cube",
                            reference=reference, read_key=read_key, clock=self.clock)
            journal.close(complete=True, outcome="success")
            self.assertEqual(frames, 2)
            rows = validate_episode(path, self.manifest, demonstrations=True)["rows"]
            self.assertEqual([r["control_slot"] for r in rows], [0, 1])
            self.assertEqual(rows[0]["leader_state"][0], -46)
            self.assertAlmostEqual(rows[0]["sent"][0], start_a[0] + 2)
            self.assertAlmostEqual(rows[0]["feedback"][0], start_a[0] + 1)
            self.assertEqual(rows[0]["gripper"], {"phase": "tracking", "load_raw": 0, "voltage_v": 7.4})
            self.leader.send.assert_not_called()
            paths.append(path)

        split = self.base / "split.json"
        split.write_text(json.dumps({"train": [0], "evaluation": [1]}))
        root = self.base / "dataset"
        export_dataset(paths, self.manifest, root=root, repo_id="local/ab_test", split_file=split)
        dataset = LeRobotDataset("local/ab_test", root=root)
        self.assertEqual(float(dataset[0]["observation.state"][0]), 25.)
        self.assertEqual(float(dataset[0]["action"][0]), 27.)
        self.assertAlmostEqual(float(dataset[0]["observation.images.front"][0, 0, 0]), 87 / 255)
        self.assertNotIn("leader_state", dataset[0])

    def test_disconnect_or_stop_before_write_blocks_a_target(self):
        zero = np.zeros(6)
        reference = demos.alignment(self.leader, self.follower, zero, self.follower.feedback())
        self.leader.feedback.side_effect = ConnectionError("B disconnected")
        with self.assertRaisesRegex(ConnectionError, "B disconnected"):
            follow(self.leader, self.follower, self.manifest, None, "test", reference=reference,
                   read_key=lambda _: None, clock=self.clock)
        self.assertEqual(self.follower.actions, [])

        self.leader.feedback.side_effect = None
        self.leader.feedback.return_value = zero
        inputs = iter((None, "s"))
        self.assertEqual(follow(self.leader, self.follower, self.manifest, None, "test",
                                reference=reference, read_key=lambda _: next(inputs), clock=self.clock), 0)
        self.assertEqual(self.follower.actions, [])

    def test_leader_never_reads_a_powered_joint_as_input(self):
        self.leader.robot.motion_enabled = False
        self.leader.robot.bus.read.return_value = 1
        with self.assertRaisesRegex(RuntimeError, "仍有扭矩"):
            leader_state(self.leader)
        self.leader.robot.bus.write.assert_not_called()
        self.leader.robot.enable_motion.assert_not_called()

    def test_passive_feedback_uses_existing_encoder_tolerance(self):
        robot = self.leader.robot
        robot.motion_enabled = False
        for motor_id, calibration in enumerate(robot.calibration.values(), start=1):
            calibration.id = motor_id
            calibration.range_min = 60
            calibration.range_max = 740

        position = 0

        def read(register, name, **kwargs):
            return position if register == "Present_Position" else 0

        robot.bus.read.side_effect = read
        robot.bus._normalize.return_value = dict.fromkeys(range(1, 7), 0.0)
        for position in (60 - DEFAULT_FEEDBACK_SLACK, 740 + DEFAULT_FEEDBACK_SLACK):
            with self.subTest(position=position):
                np.testing.assert_array_equal(passive_state(self.leader, "A"), np.zeros(6))
                robot.bus._normalize.assert_called_with(dict.fromkeys(range(1, 7), position))
        for position in (59 - DEFAULT_FEEDBACK_SLACK, 741 + DEFAULT_FEEDBACK_SLACK):
            with self.subTest(position=position):
                with self.assertRaisesRegex(RuntimeError, "超出标定"):
                    leader_state(self.leader)
        robot.bus.write.assert_not_called()

    def test_readonly_owner_connects_without_camera_config(self):
        owner = HardwareOwner(None, {"port": "/dev/ab-test", "calibration": "unused.json"})
        owner.lease = Mock()
        fake_robot = Mock()
        idle_port = SimpleNamespace(stdout="", returncode=1)
        with (
            patch("eai_robot.policy.execution.runner.subprocess.run", return_value=idle_port),
            patch("fcntl.ioctl"),
            patch("lerobot_robot_scs215.SCS215SO101Follower", return_value=fake_robot) as make_robot,
        ):
            owner.connect()
            self.assertEqual(make_robot.call_args.args[0].cameras, {})
            self.assertFalse(make_robot.call_args.args[0].enable_motion)
            fake_robot.connect.assert_called_once_with()
            fake_robot.enable_motion.assert_not_called()
            owner.close()
        fake_robot.disconnect.assert_called_once_with()
        owner.lease.release.assert_called_once_with()

    def test_preflight_is_read_only_and_closes_both_devices(self):
        a, b = {"port": "a"}, {"port": "b"}
        camera = {"top": {"width": 32, "height": 32, "fps": 60, "index_or_path": 0}}
        follower = Mock()
        leader = Mock()
        with (
            patch.object(demos, "configured_pair", return_value=(a, b)),
            patch.object(demos, "serial_present", return_value=True),
            patch.object(demos, "require_serial_pair"),
            patch.object(demos, "follower_cameras", return_value=camera),
            patch.object(demos, "capture_manifest", return_value=self.manifest),
            patch.object(demos, "HardwareOwner", side_effect=[leader, follower]) as owner,
            patch.object(demos, "leader_state"),
            patch.object(demos, "passive_state"),
            patch.object(demos, "check_read_timing", return_value=[.01] * 10),
            redirect_stdout(io.StringIO()),
        ):
            demos.preflight(SimpleNamespace(devices=False))
            owner.assert_not_called()
            demos.preflight(SimpleNamespace(devices=True))
        for device in (leader, follower):
            device.connect.assert_called_once_with()
            device.close.assert_called_once_with()
            device.send.assert_not_called()
            device.robot.enable_motion.assert_not_called()

    def test_six_axes_follow_directly_with_independent_range_clipping(self):
        b_start = np.array([0., 0., 0., 0., 0., 40.])
        a_start = np.array([25., 0., 0., -98., 0., 95.])
        self.follower.state = a_start.copy()
        reference = demos.alignment(self.leader, self.follower, b_start, a_start,
                                    invert_joints=("shoulder_pan",))
        rows = []
        self.leader.feedback.side_effect = [
            np.array([40., 44., -50., -12., -54., 65.]),
            np.array([-40., -44., 50., 12., 54., 35.]),
        ]

        def key(timeout=0):
            self.clock.now += timeout
            return "s" if len(rows) == 2 else None

        with patch.object(self.follower, "observe") as observe:
            count = follow(self.leader, self.follower, self.manifest, None, "test",
                           reference=reference, read_key=key, clock=self.clock, on_sample=rows.append)
        self.assertEqual(count, 2)
        observe.assert_not_called()
        np.testing.assert_array_equal(self.follower.actions, [
            [5., 22., -25., -100., -27., 100.],
            [45., -22., 25., -92., 27., 96.5],
        ])
        self.assertEqual(rows[0]["clipped_joints"], ["wrist_flex", "gripper"])
        self.assertEqual(rows[1]["clipped_joints"], [])
        self.assertLessEqual(rows[0]["b_read_at"], rows[0]["a_write_started_at"])
        self.assertLessEqual(rows[0]["a_write_started_at"], rows[0]["a_verified_at"])
        self.assertLessEqual(rows[0]["a_verified_at"], rows[0]["a_feedback_at"])
        self.leader.send.assert_not_called()

    def test_gripper_limits_closing_holds_on_stall_and_reopens_from_a(self):
        gripper = GripperFollow(span=400)

        def command(requested, measured, time):
            return gripper.update(requested / 4, measured / 4, time) * 4

        # Motion greater than the contact threshold restarts the timer.
        self.assertEqual(command(14, 51, 0.0), 43)
        self.assertEqual(command(14, 40, 0.15), 32)
        self.assertEqual(command(14, 40, 0.25), 32)
        self.assertEqual(command(14, 40, 0.36), 38)
        self.assertEqual(gripper.phase, "holding")

        self.assertEqual(command(0, 39, 0.50), 38)
        self.assertEqual(command(3, 39, 0.56), 38)
        self.assertEqual(command(4, 39, 0.62), 43)
        self.assertEqual(command(8, 40, 0.68), 47)
        self.assertEqual(gripper.phase, "tracking")

        # A new close gesture returns to the mapped request with the closing cap.
        self.assertEqual(command(4, 47, 0.74), 39)
        self.assertEqual(gripper.phase, "closing")

    def test_overrun_uses_new_sample_and_does_not_catch_up_in_a_burst(self):
        b = np.array([0., 0., 0., 0., 0., 40.])
        reference = demos.alignment(self.leader, self.follower, b, self.follower.feedback())
        real_send = self.follower.send
        rows = []
        self.leader.feedback.side_effect = [b, b + 1, b + 2]

        def send(target, *, before_write):
            values = real_send(target, before_write=before_write)
            if len(self.follower.actions) == 1:
                self.clock.now += 0.21
            return values

        def key(timeout=0):
            self.clock.now += timeout
            return "s" if len(rows) == 3 else None

        with patch.object(self.follower, "send", side_effect=send):
            count = follow(self.leader, self.follower, self.manifest, None, "test",
                           reference=reference, read_key=key, clock=self.clock, on_sample=rows.append)
        self.assertEqual(count, 3)
        self.assertEqual([row["control_slot"] for row in rows], [0, 4, 5])
        self.assertAlmostEqual(rows[1]["b_read_at"] - rows[0]["b_read_at"], 4 / 15)
        self.assertAlmostEqual(rows[2]["b_read_at"] - rows[1]["b_read_at"], 1 / 15)
        self.assertEqual(rows[2]["b_state"], (b + 2).tolist())

    def test_scheduler_preserves_15_hz_with_wakeup_delay(self):
        b = np.array([0., 0., 0., 0., 0., 40.])
        reference = demos.alignment(self.leader, self.follower, b, self.follower.feedback())
        self.leader.feedback.return_value = b
        started = self.clock.now
        seen = []
        early_key = True

        def key(timeout=0):
            nonlocal early_key
            if timeout > 0 and early_key:
                early_key = False
                self.clock.now += timeout / 2
                return "v"
            if timeout > 0:
                self.clock.now += timeout + .004
            return None

        count = follow(self.leader, self.follower, self.manifest, None, "test",
                       reference=reference, read_key=key, clock=self.clock, duration_s=30,
                       on_sample=seen.append)
        self.assertEqual(count, 450)
        self.assertEqual([row["control_slot"] for row in seen], list(range(450)))
        self.assertAlmostEqual(seen[-1]["b_read_started_at"] - started, 449 / 15 + .004)

    def test_trial_persists_failed_tick_without_recording_an_episode(self):
        b = np.array([0., 0., 0., 0., 0., 40.])
        reference = demos.alignment(self.leader, self.follower, b, self.follower.feedback())
        self.session.mkdir()
        with (
            patch.object(self.leader, "feedback", return_value=b),
            patch.object(self.follower, "send", side_effect=RuntimeError("write failed")),
            patch.object(demos, "follow",
                         side_effect=lambda *args, **kwargs: follow(*args, clock=self.clock, **kwargs)),
            redirect_stdout(io.StringIO()),
        ):
            with self.assertRaisesRegex(RuntimeError, "write failed"):
                demos.capture_episode(self.session, "train", "scene", "test", self.leader,
                                      self.follower, self.manifest, lambda _: None,
                                      recording=False, reference=reference)
        [trace] = (self.session / "diagnostics").glob("follow-*.jsonl")
        start, tick, end = (json.loads(line) for line in trace.read_text().splitlines())
        self.assertEqual(start["joints"], list(JOINTS))
        self.assertEqual(tick["b_state"], b.tolist())
        self.assertEqual(tick["a_target"], reference.a.tolist())
        self.assertNotIn("a_verified_at", tick)
        self.assertEqual(end["error"], "write failed")
        self.assertFalse((self.session / "episodes").exists())

    def test_alignment_requires_stability_and_rejects_start_jump(self):
        b = np.array([0., 0., 0., 0., 0., 40.])
        moved = b.copy()
        moved[0] += 3
        with patch.object(demos, "leader_state", side_effect=[b, moved, b, b]):
            self.assertIsNone(demos.capture_alignment(self.leader, self.follower, sleep=lambda _: None))
        with patch.object(demos, "leader_state", return_value=b):
            reference = demos.capture_alignment(self.leader, self.follower, sleep=lambda _: None)
        np.testing.assert_array_equal(reference.target(b), self.follower.state)

        follower = Mock()
        follower.feedback.return_value = self.follower.state.copy()
        keys = iter("eatrqx")
        output = io.StringIO()
        with (
            patch.object(demos, "leader_state", return_value=moved),
            patch.object(demos, "capture_alignment", return_value=reference),
            patch.object(demos, "capture_episode") as capture,
            redirect_stdout(output),
        ):
            demos.operate(self.session, self.leader, follower, self.manifest, "test",
                          "train", "scene", lambda: next(keys))
        capture.assert_not_called()
        self.assertIn("映射目标与 A 当前姿态不一致", output.getvalue())

    def test_preflight_rejects_camera_that_never_delivers_a_new_frame(self):
        frozen_observation = self.follower.observe("test")

        def sleep(seconds):
            self.clock.now += seconds
        with patch.object(demos, "leader_state"), patch.object(
            self.follower, "observe", return_value=frozen_observation
        ):
            with self.assertRaisesRegex(RuntimeError, "未交付新帧"):
                demos.check_read_timing(self.leader, self.follower, self.manifest, Budgets(),
                                        clock=self.clock, sleep=sleep)

    def test_recording_recovers_from_stale_wrist_without_repeating_images(self):
        self.assert_recording_recovers_from_stale_wrist(.095, [0, 1])

    def test_recording_skips_expired_camera_slot_then_resumes(self):
        self.assert_recording_recovers_from_stale_wrist(.143, [0, 2])

    def assert_recording_recovers_from_stale_wrist(self, delay, slots):
        cameras = dict(self.manifest.data["cameras"])
        cameras["observation.images.wrist"] = {"source": "wrist", "shape": [3, 32, 32]}
        manifest = Manifest(self.manifest.path, dict(self.manifest.data, cameras=cameras))
        b = np.array([0., 0., 0., 0., 0., 40.])
        self.leader.feedback.return_value = b
        reference = demos.alignment(self.leader, self.follower, b, self.follower.feedback())
        journal = Journal(self.session, manifest, mode="demonstration", scene_id="table")
        first = self.clock.now
        wrist_resumes = first + delay

        original_observe = self.follower.observe

        def observe(task):
            sample = original_observe(task)
            return Observation(sample.state, {**sample.images, "wrist": sample.images["front"]},
                               task, sample.captured_at, sample.completed_at,
                               {**sample.camera_times, "wrist":
                                first if self.clock.now < wrist_resumes else self.clock.now})

        def key(timeout=0):
            self.clock.now += timeout
            return "s" if journal.index == 2 else None

        try:
            with patch.object(self.follower, "observe", side_effect=observe):
                self.assertEqual(follow(self.leader, self.follower, manifest, journal, "test",
                                        reference=reference, read_key=key, clock=self.clock), 2)
        finally:
            journal.close(complete=True, outcome="success")
        rows = validate_episode(self.session, manifest, demonstrations=True)["rows"]
        self.assertEqual([row["control_slot"] for row in rows], slots)
        self.assertGreaterEqual(rows[1]["camera_times"]["wrist"], wrist_resumes)
        self.assertEqual(len(self.follower.actions), 2)

    def test_single_key_without_enter_and_terminal_restoration(self):
        master, slave = pty.openpty()
        self.addCleanup(os.close, master)
        with os.fdopen(slave, "r") as terminal:
            initial = termios.tcgetattr(slave)
            with patch.object(demos.sys, "stdin", terminal), demos.single_keys() as read_key:
                os.write(master, b"rs")
                self.assertEqual(read_key(.5), "r")
                self.assertEqual(read_key(.5), "s")
            restored = termios.tcgetattr(slave)
            # Darwin sets PENDIN transiently when canonical mode is restored.
            restored[3] &= ~termios.PENDIN
            initial[3] &= ~termios.PENDIN
            self.assertEqual(restored, initial)

    def test_discard_then_keep_in_same_session_and_hold_until_release(self):
        for bucket in ("episodes", "discarded"):
            for split in demos.SPLITS:
                (self.session / bucket / split).mkdir(parents=True)
        follower = Mock()
        follower.observe.side_effect = self.follower.observe
        gaps = iter((1 / 15, 1 / 15, .14))

        def record_two(leader, follower, manifest, journal, task, *, read_key, reference, on_sample):
            self.assertIs(leader, self.leader)
            self.assertEqual(read_key(), "s")
            gap = next(gaps)
            for _ in range(2):
                obs = follower.observe(task)
                journal.append(obs, sent=dict(zip(KEYS, obs.state)), feedback=obs.state,
                               feedback_at=obs.completed_at)
                self.clock.now += gap

        reference = Mock()
        reference.target.return_value = self.follower.state.copy()
        follower.feedback.return_value = self.follower.state.copy()
        keys = iter("erarsdrskrskqx")
        output = io.StringIO()
        with (
            patch.object(demos, "follow", side_effect=record_two) as follow_mock,
            patch.object(demos, "leader_state"),
            patch.object(demos, "capture_alignment", return_value=reference) as capture_alignment,
            redirect_stdout(output),
        ):
            demos.operate(self.session, self.leader, follower, self.manifest, "test",
                          "train", "scene", lambda: next(keys))
        capture_alignment.assert_called_once_with(self.leader, follower, invert_joints=())
        self.assertEqual(follow_mock.call_count, 3)
        self.assertTrue(all(call.kwargs["reference"] is reference for call in follow_mock.call_args_list))
        follower.robot.enable_motion.assert_called_once()
        self.leader.robot.enable_motion.assert_not_called()
        outcomes = sorted(
            demos.read_json(path / "episode.json")["outcome"]
            for _, path in demos.episodes(self.session, "episodes")
        )
        self.assertEqual(outcomes, ["success", "unlabeled"])
        self.assertEqual(len(list(demos.episodes(self.session, "discarded"))), 1)
        terminal = output.getvalue()
        self.assertIn("已录制 1 条 · 已放弃 0 条 · 已保存 0 条 · 待处理 1 条", terminal)
        self.assertIn("已录制 1 条 · 已放弃 1 条 · 已保存 0 条 · 待处理 0 条", terminal)
        self.assertIn("已录制 2 条 · 已放弃 1 条 · 已保存 1 条 · 待处理 0 条", terminal)
        self.assertIn("已录制 3 条 · 已放弃 1 条 · 已保存 1 条 · 待处理 1 条", terminal)
        gap_detail = "frames 0–1: 140.00 ms > 133.33 ms"
        self.assertIn(gap_detail, terminal)
        self.assertIn("按 x 释放扭矩", terminal)

        with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
            selected, problems = demos.check(self.session, self.manifest)
        self.assertEqual(len(selected), 1)
        self.assertEqual(len(problems), 1)
        self.assertIn(gap_detail, problems[0])
