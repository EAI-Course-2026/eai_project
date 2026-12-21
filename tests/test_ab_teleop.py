"""Offline tests of A input, bounded B motion and the terminal recording lifecycle."""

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

from eai_robot.interfaces.cli import demos
from eai_robot.data.collection import sessions
from eai_robot.data.collection import demo_collection
from eai_robot.calibration.servo.results import DEFAULT_FEEDBACK_SLACK
from eai_robot.core.contracts import JOINTS, KEYS, Manifest
from eai_robot.data.recording import Journal, validate_episode
from eai_robot.control.teleoperation.leader_follower import GripperFollow, follow, leader_state, passive_state
from eai_robot.policies.execution.runner import HardwareOwner
from eai_robot.policies.execution.safety import Budgets
from eai_robot.core.observations import Observation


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

    def test_a_input_controls_b_and_only_b_observation_is_exported(self):
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
        from eai_robot.data.datasets import export_dataset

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

    def test_collection_plan_preserves_quotas_and_color_pairs(self):
        from collections import Counter

        cards = {group: list(demo_collection.cards(group, "train")) for group in demo_collection.GROUPS}
        self.assertEqual({group: len(items) for group, items in cards.items()},
                         {"A": 50, "B": 50, "C": 50, "D-box": 15, "D-cup": 35})
        for color in ("red", "blue"):
            self.assertEqual(Counter(c["scene"]["target_zone"] for c in cards["A"]
                                     if c["scene"]["target_color"] == color), {"中间": 13, "近左": 12})
            self.assertEqual(Counter(c["scene"]["target_zone"] for c in demo_collection.cards("A", "evaluation")
                                     if c["scene"]["target_color"] == color), {"中间": 3, "近左": 2})
        for group in ("D-box", "D-cup"):
            self.assertEqual({c["scene"]["target_zone"] for c in cards[group]}, {"近左", "中间"})
        self.assertEqual(Counter(c["scene"]["difficulty"] for c in cards["B"]),
                         {"spaced": 20, "green_distractor": 20, "near_distractor": 10})
        for split in sessions.SPLITS:
            paired = list(demo_collection.cards("B", split))
            for first, second in zip(paired[::2], paired[1::2], strict=True):
                self.assertEqual(first["scene_id"], second["scene_id"])
                self.assertEqual({first["scene"]["target_color"], second["scene"]["target_color"]}, {"red", "blue"})
            self.assertEqual(len({card["scene_id"] for card in paired}), len(paired) // 2)
        self.assertEqual(Counter(c["scene"]["cubes_on_table_at_start"] for c in cards["C"] if c["scene"]["cubes_in_box_at_start"]),
                         {2: 4, 3: 4, 4: 2})
        self.assertEqual(Counter(c["scene"]["variation"] for c in cards["D-cup"]),
                         {"baseline": 20, "pen_angle": 10, "cup_position": 5})

    def test_collection_a_batches_colors_without_renumbering_existing_cards(self):
        cards = list(demo_collection.cards("A", "train"))
        self.assertEqual([card["scene"]["target_color"] for card in cards], ["red"] * 25 + ["blue"] * 25)
        self.assertEqual([card["scene"]["target_zone"] for card in cards[:25]],
                         ["中间"] * 13 + ["近左"] * 12)
        self.assertEqual([card["slot"] for card in cards[:5]], ["A-01", "A-03", "A-05", "A-07", "A-09"])
        self.assertEqual(cards[25]["slot"], "A-02")
        self.assertEqual(cards[25]["scene_id"], "so101-pnp-v1-train-A-02")
        self.assertEqual(cards[0]["scene"]["target_zone"], "中间")
        self.assertEqual(cards[25]["scene"]["target_zone"], "中间")
        with redirect_stdout(io.StringIO()) as prompt:
            demo_collection.print_card(cards[0], 50)
        self.assertIn("机械臂正前方", prompt.getvalue())

        for role in sessions.SPLITS:
            (self.session / "episodes" / role).mkdir(parents=True)
        for card, outcome in ((cards[0], "success"), (cards[25], "unlabeled")):
            path = self.session / "episodes/train" / card["slot"]
            path.mkdir()
            sessions.write_json(path / "collection.json", card)
            sessions.write_json(path / "episode.json", {"outcome": outcome})
        saved, total, pending, upcoming = sessions.collection_progress(self.session, "A", "train")
        self.assertEqual((saved, total, pending, upcoming["slot"]), (1, 50, [], "A-03"))
        for card in cards[1:25]:
            path = self.session / "episodes/train" / card["slot"]
            path.mkdir()
            sessions.write_json(path / "collection.json", card)
            sessions.write_json(path / "episode.json", {"outcome": "success"})
        self.assertEqual(sessions.collection_progress(self.session, "A", "train"), (25, 50, ["A-02"], None))

    def test_collection_a_holdout_uses_two_distinct_scenes_per_stratum(self):
        from collections import Counter

        selected = []
        for card in demo_collection.cards("A", "train"):
            path = self.base / card["slot"]
            path.mkdir()
            sessions.write_json(path / "collection.json", card)
            selected.append(("train", path, card["scene_id"]))
        partition = sessions.hold_out_a(selected, 2)
        self.assertEqual([role for role, _, _ in partition], ["train"] * 42 + ["evaluation"] * 8)
        self.assertEqual(len({scene for _, _, scene in partition}), 50)
        held_out = [demo_collection.read_collection(path)["scene"] for _, path, _ in partition[42:]]
        self.assertEqual(Counter((scene["target_color"], scene["target_zone"]) for scene in held_out), {
            ("red", "中间"): 2, ("red", "近左"): 2, ("blue", "中间"): 2, ("blue", "近左"): 2,
        })

    def test_collection_a_holdout_allows_partially_recorded_strata(self):
        from collections import Counter

        slots = {"A-21", "A-23", "A-25", "A-27", "A-29", "A-31", "A-33", "A-35", "A-37", "A-39",
                 "A-41", "A-43", "A-45", "A-49", "A-02", "A-04"}
        selected = []
        for card in demo_collection.cards("A", "train"):
            if card["slot"] not in slots:
                continue
            path = self.base / card["slot"]
            path.mkdir()
            sessions.write_json(path / "collection.json", card)
            selected.append(("train", path, card["scene_id"]))
        partition = sessions.hold_out_a(selected, 1)
        self.assertEqual(Counter(role for role, _, _ in partition), {"train": 13, "evaluation": 3})
        partial = [row for row in selected if demo_collection.read_collection(row[1])["slot"] != "A-04"]
        with self.assertRaisesRegex(ValueError, "须保留训练和评估样本"):
            sessions.hold_out_a(partial, 1)

    def test_reset_after_stop_exports_all_task_frames(self):
        from lerobot.datasets.lerobot_dataset import LeRobotDataset

        cameras = {
            "observation.images.top": {"source": "top", "shape": [3, 480, 640]},
            "observation.images.wrist": {"source": "wrist", "shape": [3, 480, 640]},
        }
        self.manifest = Manifest(self.session / "manifest.json", dict(self.manifest.data, cameras=cameras))
        demos.setup_manifest(self.session, self.manifest)
        image = np.full((480, 640, 3), 87, dtype=np.uint8)

        def simulated_follow(leader, follower, manifest, journal, task, *, read_key, reference, on_sample):
            for i in range(8):
                read_key(0)
                now = self.clock.now
                observation = Observation(follower.state, {"top": image, "wrist": image}, task, now, now,
                                          {"top": now, "wrist": now})
                journal.append(observation, sent=dict(zip(KEYS, observation.state)),
                               feedback=observation.state, feedback_at=observation.completed_at)
                self.clock.now += 1 / 15

        with patch.object(demos, "follow", side_effect=simulated_follow), redirect_stdout(io.StringIO()):
            for role in sessions.SPLITS:
                card = dict(next(demo_collection.cards("A", role)),task_only=True)
                keys = iter((None, None, None, None, None, None, None, "s"))
                recorded = demos.capture_episode(
                    self.session, role, card["scene_id"], card["task"], self.leader, self.follower,
                    self.manifest, lambda _: next(keys), recording=True, reference=None, card=card,
                )
                demos.keep_episode(recorded.directory, self.manifest)
                record = demo_collection.read_collection(recorded.directory)
                self.assertEqual(record["annotation"]["task_end_frame_exclusive"], 8)
                (recorded.directory/"automatic-return.jsonl").write_text("{}")
            self.assertEqual(demos.main(["build", "--session", str(self.session),
                                         "--profile", "task", "--name", "task"]), 0)
        task = LeRobotDataset("local/ab_teleop", root=self.session / "task")
        self.assertEqual(len(task), 16)

    def test_collection_markers_and_two_lerobot_exports(self):
        from lerobot.datasets.lerobot_dataset import LeRobotDataset

        cameras = {
            "observation.images.top": {"source": "top", "shape": [3, 480, 640]},
            "observation.images.wrist": {"source": "wrist", "shape": [3, 480, 640]},
        }
        self.manifest = Manifest(self.session / "manifest.json", dict(self.manifest.data, cameras=cameras))
        demos.setup_manifest(self.session, self.manifest)
        image = np.full((480, 640, 3), 87, dtype=np.uint8)

        def simulated_follow(leader, follower, manifest, journal, task, *, read_key, reference, on_sample):
            for i in range(8):
                read_key(0)
                now = self.clock.now
                observation = Observation(follower.state, {"top": image, "wrist": image}, task, now, now,
                                          {"top": now, "wrist": now})
                journal.append(observation, sent=dict(zip(KEYS, observation.state)),
                               feedback=observation.state, feedback_at=observation.completed_at)
                self.clock.now += 1 / 15

        with patch.object(demos, "follow", side_effect=simulated_follow), redirect_stdout(io.StringIO()):
            for role in sessions.SPLITS:
                card = next(demo_collection.cards("D-cup", role))
                keys = iter((None, None, "n", None, "n", None, "m", None))
                recorded = demos.capture_episode(
                    self.session, role, card["scene_id"], card["task"], self.leader, self.follower,
                    self.manifest, lambda _: next(keys), recording=True, reference=None, card=card,
                )
                demos.keep_episode(recorded.directory, self.manifest)
                annotation = demo_collection.read_collection(recorded.directory)["annotation"]
                self.assertEqual(annotation["stage_starts"], [0, 2, 4])
                self.assertEqual(annotation["task_end_frame_exclusive"], 6)
                self.assertEqual(sessions.collection_progress(self.session, "D-cup", role)[0], 1)
            cli = ["--session", str(self.session)]
            self.assertEqual(demos.main(["annotate", recorded.directory.name, *cli, "--stage-starts", "0", "2", "4",
                                         "--task-end", "6", "--recovery", "1:2:regrasp", "--pen-angle-deg", "-35"]), 0)
            for profile in ("task", "fineart"):
                self.assertEqual(demos.main(["build", *cli, "--profile", profile, "--name", profile]), 0)

        task = LeRobotDataset("local/ab_teleop", root=self.session / "task")
        fineart = LeRobotDataset("local/ab_teleop", root=self.session / "fineart")
        base_features = {
            "observation.state", "action", "observation.images.top", "observation.images.wrist",
            "timestamp", "frame_index", "episode_index", "index", "task_index",
        }
        for profile in ("task", "fineart"):
            info = sessions.read_json(self.session / profile / "meta/info.json")
            self.assertEqual(info["codebase_version"], "v3.0")
            self.assertEqual((info["fps"], info["robot_type"]), (15, "scs215_so101_follower"))
            extra = {"language_persistent", "language_events"} if profile == "fineart" else set()
            self.assertEqual(set(info["features"]), base_features | extra)
            for camera in cameras:
                self.assertEqual(info["features"][camera], {
                    "dtype": "image", "shape": [480, 640, 3], "names": ["height", "width", "channels"],
                })
            for field in ("observation.state", "action"):
                self.assertEqual(info["features"][field], {
                    "dtype": "float32", "shape": [6],
                    "names": ["shoulder_pan.pos", "shoulder_lift.pos", "elbow_flex.pos",
                              "wrist_flex.pos", "wrist_roll.pos", "gripper.pos"],
                })
        self.assertEqual((len(task), len(fineart)), (12, 16))
        self.assertEqual(task[0]["task"], demo_collection.PEN_CUP)
        self.assertNotIn("language_persistent", task[0])
        self.assertIn("then return the arm", fineart[0]["task"])
        timeline = fineart[0]["language_persistent"]
        self.assertEqual([row["content"] for row in timeline], [*demo_collection.CUP_STEPS, demo_collection.ARM_RETURN])
        self.assertEqual(fineart[0]["language_events"], [])
        self.assertEqual(set(timeline[0]), {"role", "content", "style", "timestamp", "camera", "tool_calls"})
        self.assertAlmostEqual(timeline[-1]["timestamp"], float(fineart[6]["timestamp"]))
        metadata = {}
        for profile in ("task", "fineart"):
            lines = (self.session / profile / "meta/eai_episodes.jsonl").read_text().splitlines()
            row = metadata[profile] = json.loads(lines[1])
            self.assertEqual(set(row), {
                "schema_version", "plan_id", "source_episode_id", "episode_index", "split", "slot",
                "collection_group", "task_family", "task", "scene_id", "scene", "recorded_frames",
                "exported_frames", "outcome", "segments", "recoveries",
            })
            self.assertEqual((row["schema_version"], row["plan_id"]), (1, "so101-pnp-v1"))
            self.assertEqual(row["outcome"], {"success": True, "task_end_frame_exclusive": 6, "targets_placed": 1})
            self.assertEqual(row["segments"][-1]["frames"], [6, 8])
            self.assertEqual(row["recoveries"], [{"frames": [1, 2], "reason": "regrasp"}])
            self.assertEqual(row["scene"]["pen_start_angle_deg"], -35)
        self.assertEqual(metadata["task"]["source_episode_id"], metadata["fineart"]["source_episode_id"])
        self.assertEqual((metadata["task"]["exported_frames"], metadata["fineart"]["exported_frames"]), (6, 8))

    def test_collection_contract_rejects_different_camera_layout_fps_and_subtask_text(self):
        manifest = self.manifest
        with self.assertRaisesRegex(ValueError, "数据契约"):
            demo_collection.validate_capture_schema(manifest)
        cameras = {
            "observation.images.top": {"source": "top", "shape": [3, 480, 640]},
            "observation.images.wrist": {"source": "wrist", "shape": [3, 480, 640]},
        }
        with self.assertRaisesRegex(ValueError, "15 Hz"):
            demo_collection.validate_capture_schema(Manifest(
                manifest.path, dict(manifest.data, cameras=cameras, action_hz=20),
            ))
        card = next(demo_collection.cards("D-cup", "train"))
        demo_collection.validate_card(card, "train")
        altered = {**card, "scene": {**card["scene"], "container_pose_id": "anywhere"}}
        with self.assertRaisesRegex(ValueError, "固定字段"):
            demo_collection.validate_card(altered, "train")
        annotation = {"task_end_frame_exclusive": 6, "stage_starts": [0, 2, 4],
                      "instructions": ["Pick up the pen.", "Turn it.", "Insert the pen and release it."]}
        with self.assertRaisesRegex(ValueError, "词表"):
            demo_collection.validate_annotation(card, annotation, 8)

    def test_disconnect_or_stop_before_write_blocks_b_target(self):
        zero = np.zeros(6)
        reference = demos.alignment(self.leader, self.follower, zero, self.follower.feedback())
        self.leader.feedback.side_effect = ConnectionError("A disconnected")
        with self.assertRaisesRegex(ConnectionError, "A disconnected"):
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
            patch("eai_robot.policies.execution.runner.subprocess.run", return_value=idle_port),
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

    def test_first_tick_keeps_hold_then_relative_motion(self):
        from eai_robot.control.teleoperation.leader_follower import HeldAlignment
        a = np.array([1.1,-.88,1.04,3.26,0.,10.])
        b = self.follower.feedback()
        held = b.copy()
        held[2] -= 5.5
        ref = HeldAlignment(held,a,np.ones(6),b,a.copy())
        self.leader.feedback.side_effect = [a+.2, a+[0,0,1,0,0,0]]
        def key(timeout=0):
            self.clock.now += timeout
            return "s" if len(self.follower.actions)==2 else None
        follow(self.leader,self.follower,self.manifest,None,"test",reference=ref,
               read_key=key,clock=self.clock)
        np.testing.assert_allclose(self.follower.actions,[held,held+[0,0,1,0,0,0]])
        self.follower.actions.clear()
        self.follower.state = b.copy()
        self.leader.feedback.side_effect = [a+2]
        self.assertEqual(follow(self.leader,self.follower,self.manifest,None,"test",
                                reference=ref,read_key=key,clock=self.clock),0)
        self.assertFalse(self.follower.actions)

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
        self.assertLessEqual(rows[0]["leader_read_at"], rows[0]["follower_write_started_at"])
        self.assertLessEqual(rows[0]["follower_write_started_at"], rows[0]["follower_verified_at"])
        self.assertLessEqual(rows[0]["follower_verified_at"], rows[0]["follower_feedback_at"])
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
        self.assertAlmostEqual(rows[1]["leader_read_at"] - rows[0]["leader_read_at"], 4 / 15)
        self.assertAlmostEqual(rows[2]["leader_read_at"] - rows[1]["leader_read_at"], 1 / 15)
        self.assertEqual(rows[2]["leader_state"], (b + 2).tolist())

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
        self.assertAlmostEqual(seen[-1]["leader_read_started_at"] - started, 449 / 15 + .004)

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
        self.assertEqual(tick["leader_state"], b.tolist())
        self.assertEqual(tick["follower_target"], reference.follower.tolist())
        self.assertNotIn("follower_verified_at", tick)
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
        self.assertIn("映射目标与 B 当前姿态不一致", output.getvalue())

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
            for split in sessions.SPLITS:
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
            sessions.read_json(path / "episode.json")["outcome"]
            for _, path in sessions.episodes(self.session, "episodes")
        )
        self.assertEqual(outcomes, ["success", "unlabeled"])
        self.assertEqual(len(list(sessions.episodes(self.session, "discarded"))), 1)
        terminal = output.getvalue()
        self.assertIn("已录制 1 条 · 已放弃 0 条 · 已保存 0 条 · 待处理 1 条", terminal)
        self.assertIn("已录制 1 条 · 已放弃 1 条 · 已保存 0 条 · 待处理 0 条", terminal)
        self.assertIn("已录制 2 条 · 已放弃 1 条 · 已保存 1 条 · 待处理 0 条", terminal)
        self.assertIn("已录制 3 条 · 已放弃 1 条 · 已保存 1 条 · 待处理 1 条", terminal)
        gap_detail = "frames 0–1: 140.00 ms > 133.33 ms"
        self.assertIn(gap_detail, terminal)
        self.assertIn("按 x 释放扭矩", terminal)

        with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
            selected, problems = sessions.check(self.session, self.manifest)
        self.assertEqual(len(selected), 1)
        self.assertEqual(len(problems), 1)
        self.assertIn(gap_detail, problems[0])
