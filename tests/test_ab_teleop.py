"""Offline tests of B input, bounded A motion and the terminal recording lifecycle."""

from contextlib import redirect_stdout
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
from eai_robot.policy.contracts import JOINTS, KEYS, Manifest
from eai_robot.policy.data.recording import Journal, validate_episode
from eai_robot.policy.execution.leader_follower import follow, leader_state, passive_state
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

    def health(self):
        return {"torque_ok": True, "alarm": False}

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
        fake = Path(__file__).resolve().parents[1] / "configs/policy/fake.json"
        manifest = Manifest.load(fake)
        data = dict(manifest.data, action_hz=15)
        self.manifest = Manifest(manifest.path, data)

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
            with patch("eai_robot.policy.execution.leader_follower.leader_state", side_effect=[b0, b1, b1]):
                frames = follow(self.leader, self.follower, self.manifest, journal, Budgets(),
                                "pick the cube", read_key=read_key, clock=self.clock)
            journal.close(complete=True, outcome="success")
            self.assertEqual(frames, 2)
            rows = validate_episode(path, self.manifest, demonstrations=True)["rows"]
            self.assertEqual(rows[0]["leader_state"][0], -46)
            self.assertAlmostEqual(rows[0]["sent"][0], start_a[0] + 1)
            self.assertAlmostEqual(rows[0]["feedback"][0], start_a[0] + .5)
            self.leader.send.assert_not_called()
            paths.append(path)

        split = self.base / "split.json"
        split.write_text(json.dumps({"train": [0], "evaluation": [1]}))
        root = self.base / "dataset"
        export_dataset(paths, self.manifest, root=root, repo_id="local/ab_test", split_file=split)
        dataset = LeRobotDataset("local/ab_test", root=root)
        self.assertEqual(float(dataset[0]["observation.state"][0]), 25.)
        self.assertEqual(float(dataset[0]["action"][0]), 26.)
        self.assertAlmostEqual(float(dataset[0]["observation.images.front"][0, 0, 0]), 87 / 255)
        self.assertNotIn("leader_state", dataset[0])

    def test_disconnect_or_stop_before_write_blocks_a_target(self):
        zero = np.zeros(6)
        with patch("eai_robot.policy.execution.leader_follower.leader_state",
                   side_effect=[zero, ConnectionError("B disconnected")]):
            with self.assertRaisesRegex(ConnectionError, "B disconnected"):
                follow(self.leader, self.follower, self.manifest, None, Budgets(), "test",
                       read_key=lambda _: None, clock=self.clock)
        self.assertEqual(self.follower.actions, [])
        with patch("eai_robot.policy.execution.leader_follower.leader_state", return_value=zero):
            inputs = iter((None, "s"))
            self.assertEqual(follow(self.leader, self.follower, self.manifest, None, Budgets(), "test",
                                    read_key=lambda _: next(inputs), clock=self.clock), 0)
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
        for position in (57, 743):
            with self.subTest(position=position):
                np.testing.assert_array_equal(passive_state(self.leader, "A"), np.zeros(6))
                robot.bus._normalize.assert_called_with(dict.fromkeys(range(1, 7), position))
        for position in (56, 744):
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

    def test_preflight_rejects_duplicate_camera_frame(self):
        frozen_observation = self.follower.observe("test")
        with patch.object(demos, "leader_state"), patch.object(
            self.follower, "observe", return_value=frozen_observation
        ):
            with self.assertRaisesRegex(RuntimeError, "停帧"):
                demos.check_read_timing(self.leader, self.follower, self.manifest, Budgets(),
                                        clock=self.clock, sleep=lambda _: None)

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

        def record_two(leader, follower, manifest, journal, budgets, task, *, read_key):
            self.assertIs(leader, self.leader)
            self.assertEqual(read_key(), "s")
            for _ in range(2):
                obs = follower.observe(task)
                journal.append(obs, sent=dict(zip(KEYS, obs.state)), feedback=obs.state,
                               feedback_at=obs.completed_at)
                self.clock.now += 1 / manifest.data["action_hz"]

        keys = iter("ersdrskqx")
        output = io.StringIO()
        with patch.object(demos, "follow", side_effect=record_two), patch.object(
            demos, "leader_state"
        ), redirect_stdout(output):
            demos.operate(self.session, self.leader, follower, self.manifest, Budgets(), "test",
                          "train", "scene", lambda: next(keys))
        follower.robot.enable_motion.assert_called_once()
        self.leader.robot.enable_motion.assert_not_called()
        [(_, kept)] = list(demos.episodes(self.session, "episodes"))
        self.assertEqual(demos.read_json(kept / "episode.json")["outcome"], "success")
        self.assertEqual(len(list(demos.episodes(self.session, "discarded"))), 1)
        self.assertIn("按 x 释放扭矩", output.getvalue())
