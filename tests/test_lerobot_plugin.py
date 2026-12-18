"""Exercise the real plugin factory and standard CLI loops over a simulated serial SCS215 chain.

`SimulatedArm` answers on a fake serial port, so the bus framing, identity checks, verified
writes, torque release and the Robot/CLI code under test are the installed ones.
"""

from contextlib import redirect_stdout, nullcontext
import importlib
import importlib.metadata
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np
from lerobot.cameras.opencv import OpenCVCameraConfig
from lerobot.robots import make_robot_from_config
from lerobot.teleoperators.so_leader import SO101Leader
from lerobot_robot_scs215 import (
    SCS215MotorsBus,
    SCS215SO101Follower,
    SCS215SO101FollowerConfig,
)
from lerobot_robot_scs215.safety import JOINTS, feedback_in_range
from eai_robot.calibration.servo.results import load
from eai_robot.hardware.robots.so101 import DEFAULT_CALIBRATION, SO101Follower, SO101MotorsBus
from eai_robot.interfaces.input import keyboard as keyboard_controller
from scs215_sim import SimulatedArm

ROOT = Path(__file__).resolve().parents[1]
EEPROM_REGISTERS = {"Lock", "Min_Position_Limit", "Max_Position_Limit", "Model_Number", "ID"}


class FakeLeader(SO101Leader):
    def __init__(self):
        self.connected = False

    @property
    def is_connected(self):
        return self.connected

    def connect(self, calibrate=True):
        self.connected = True

    def disconnect(self):
        self.connected = False

    def get_action(self):
        return {f"{name}.pos": 50.0 if name == "gripper" else 0.0 for name in JOINTS}


class CrashingLeader(FakeLeader):
    """Answers twice, then the teleoperator process dies."""

    def __init__(self):
        super().__init__()
        self.answers = 0

    def get_action(self):
        self.answers += 1
        if self.answers > 2:
            raise OSError("teleoperator crashed")
        return super().get_action()


class PluginTests(unittest.TestCase):
    def keyboard_args(self):
        return type(
            "Args",
            (),
            dict(
                port="FAKE",
                reset_only=False, anchor=None,
                robot_id="test",
                calibration=DEFAULT_CALIBRATION,
                urdf=keyboard_controller.DEFAULT_URDF,
                speed_mm_s=5,
                control_hz=20,
                feedback_hz=2,
                max_joint_step_deg=5,
                joint_margin_deg=2,
                max_tracking_error_deg=12,
                ramp_s=0,
                gripper_speed_pct_s=30,
                gripper_reversed=False,
            ),
        )()

    def operator_terminal(self):
        self.enterContext(patch("sys.stdin.isatty", return_value=True))
        self.enterContext(patch("subprocess.run", return_value=Mock(returncode=1)))
        self.enterContext(patch("fcntl.ioctl"))
        self.enterContext(patch("eai_robot.interfaces.input.reset.terminal",
                                return_value=nullcontext(lambda: b"x")))

    def test_keyboard_overvoltage_prevents_enable(self):
        self.operator_terminal()
        hardware = SimulatedArm()
        hardware.voltage = 74
        with hardware.active(), patch("builtins.input", return_value="START KEYBOARD CONTROL"), \
             redirect_stdout(io.StringIO()), self.assertRaises(keyboard_controller.pair_ready.ResetPowerFault):
            keyboard_controller.run_controller(self.keyboard_args())
        self.assertEqual(hardware.writes, [])

    def test_b_reset_from_command_and_keyboard_use_same_serial_session(self):
        from types import SimpleNamespace
        self.operator_terminal()
        for standalone in (True, False):
            with self.subTest(standalone=standalone), tempfile.TemporaryDirectory() as directory:
                hardware = SimulatedArm()
                args = self.keyboard_args()
                args.reset_only = standalone
                args.trace = Path(directory) / "session.jsonl"
                args.compensate_home = True
                args.anchor = SimpleNamespace(follower=np.zeros(6))
                state = keyboard_controller.KeyboardState()
                state.home.set()
                def stop():
                    state.quit_requested.set()
                    return set()
                def confirm(delay=None):
                    return b"y" if delay is None else None
                phrase = "START B RESET" if standalone else "START KEYBOARD CONTROL"
                with hardware.active(), patch("builtins.input", return_value=phrase), \
                     patch.object(keyboard_controller, "keyboard", Mock()), \
                     patch.object(keyboard_controller, "KeyboardState", return_value=state), \
                     patch.object(state, "snapshot", side_effect=stop), \
                     patch("eai_robot.interfaces.input.reset.terminal",
                           side_effect=[nullcontext(confirm), nullcontext(lambda: b"x")]), \
                     redirect_stdout(io.StringIO()):
                    mapper = keyboard_controller.SO101JointMapper(hardware.calibration)
                    args.anchor.follower = np.array([mapper.raw_to_normalized(j, hardware.positions[j])
                                                     for j in JOINTS])
                    hardware.positions["shoulder_pan"] += 6
                    trace = io.StringIO()
                    self.assertEqual(keyboard_controller.run_controller(args, trace), 0)
                self.assertEqual(set(hardware.torque.values()), {0})
                report, = Path(directory).glob("reset-*.jsonl")
                self.assertIn("settled", json.loads(report.read_text().splitlines()[-1]))
                rows = list(map(json.loads, trace.getvalue().splitlines()))
                self.assertEqual(sum(r["event"] == "enable_hold" for r in rows), 1)
                self.assertEqual(sum(r["event"] == "resume" for r in rows), int(not standalone))

    def test_keyboard_does_not_seed_goals_before_robot_preflight(self):
        self.operator_terminal()
        hardware = SimulatedArm()
        elbow_endpoint = hardware.calibration["elbow_flex"].range_max
        hardware.positions["elbow_flex"] = elbow_endpoint + 1
        state = keyboard_controller.KeyboardState()
        enable = SCS215SO101Follower.enable_motion
        args = self.keyboard_args()
        args.speed_mm_s = 15
        trace = io.StringIO()

        keys = iter(({"w", "o"}, {"w"}, {"w"}, {"w"}, {"c"}, {"o", "c"}, set(), set()))

        def press_then_release():
            pressed = next(keys, None)
            if pressed is None:
                state.quit_requested.set()
                return set()
            return pressed

        def checked_enable(robot, motors):
            self.assertEqual(hardware.writes, [])
            return enable(robot, motors)

        with (
            hardware.active(),
            patch.object(
                SCS215SO101Follower,
                "enable_motion",
                autospec=True,
                side_effect=checked_enable,
            ),
            patch.object(state, "snapshot", side_effect=press_then_release),
            patch.object(keyboard_controller, "KeyboardState", return_value=state),
            patch.object(keyboard_controller, "keyboard", Mock()),
            patch("builtins.input", return_value="START KEYBOARD CONTROL"),
            redirect_stdout(io.StringIO()),
        ):
            self.assertEqual(
                keyboard_controller.run_controller(args, trace), 0
            )
        elbow_goals = [value for register, joint, value in hardware.writes
                       if register == "Goal_Position" and joint == "elbow_flex"]
        self.assertEqual(elbow_goals[0], elbow_endpoint)
        self.assertEqual(elbow_goals, sorted(elbow_goals, reverse=True))
        self.assertEqual(set(hardware.torque.values()), {0})
        rows = list(map(json.loads, trace.getvalue().splitlines()))
        self.assertEqual(rows[-1]["torque"], dict.fromkeys(JOINTS, 0))
        start, *ticks = [r for r in rows if r["event"] in {"start", "tick"}]
        writes = [r for r in rows if r["event"] == "write"]
        self.assertEqual(len(writes), sum(t["sent"] for t in ticks))
        for row in writes:
            self.assertEqual(row["supply"]["shoulder_lift"], {"load": 0, "voltage": 50})
        tick, *_, last_move = [row for row in ticks if row["sent"]]
        self.assertEqual(start["pre_enable_position_counts"]["elbow_flex"], elbow_endpoint + 1)
        self.assertEqual(start["position_counts"]["elbow_flex"], elbow_endpoint)
        self.assertEqual(tick["keys"], ["o", "w"])
        self.assertEqual(last_move["goal_counts"]["elbow_flex"], elbow_goals[-1])
        self.assertGreater(last_move["goal_tcp_mm"][0], start["goal_tcp_mm"][0])
        self.assertEqual(tick["pre_send_goal_counts"]["elbow_flex"], elbow_endpoint)
        self.assertEqual(tick["pre_send_position_counts"]["elbow_flex"], elbow_endpoint)
        self.assertTrue(tick["sent"])
        gripper = start["goal_counts"]["gripper"]
        self.assertGreater(tick["goal_counts"]["gripper"], gripper)
        close, = [row for row in ticks if row["keys"] == ["c"]]
        self.assertLess(close["goal_counts"]["gripper"], tick["goal_counts"]["gripper"])
        self.assertEqual(close["gripper_feedback"]["voltage_v"], 5.0)
        self.assertEqual(close["gripper_feedback"]["load_raw"], 0)
        self.assertEqual(close["goal_tcp_mm"], ticks[3]["goal_tcp_mm"])
        both, = [row for row in ticks if row["keys"] == ["c", "o"]]
        self.assertFalse(both["sent"])
        idle = [row for row in ticks if not row["keys"]]
        self.assertEqual(len(idle), 3)
        self.assertTrue(all(not row["sent"] and not row["keys"] for row in idle))

    def test_keyboard_rechecks_feedback_tolerance_after_confirmation(self):
        self.operator_terminal()
        hardware = SimulatedArm()
        elbow_endpoint = hardware.calibration["elbow_flex"].range_max
        hardware.positions["elbow_flex"] = elbow_endpoint + 5

        def confirm(_prompt):
            hardware.positions["elbow_flex"] = elbow_endpoint + 6
            return "START KEYBOARD CONTROL"

        with hardware.active(), patch("builtins.input", side_effect=confirm), \
             redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, "exceeds calibration tolerance.*elbow_flex=778"):
                keyboard_controller.run_controller(self.keyboard_args())
        self.assertEqual(hardware.writes, [])
        self.assertEqual(set(hardware.torque.values()), {0})

    def test_keyboard_can_open_a_reversed_gripper_without_moving_the_arm(self):
        self.operator_terminal()
        hardware = SimulatedArm()
        initial = dict(hardware.positions)
        state = keyboard_controller.KeyboardState()
        args = self.keyboard_args()
        args.gripper_reversed = True

        pressed = iter([{"o"}])
        def press_open():
            keys = next(pressed, set())
            if not keys:
                state.quit_requested.set()
            return keys

        with (
            hardware.active(),
            patch.object(state, "snapshot", side_effect=press_open),
            patch.object(keyboard_controller, "KeyboardState", return_value=state),
            patch.object(keyboard_controller, "keyboard", Mock()),
            patch("builtins.input", side_effect=["START KEYBOARD CONTROL", ""]),
            redirect_stdout(io.StringIO()),
        ):
            self.assertEqual(keyboard_controller.run_controller(args), 0)
        self.assertLess(hardware.positions["gripper"], initial["gripper"])
        self.assertEqual({n: hardware.positions[n] for n in JOINTS[:-1]},
                         {n: initial[n] for n in JOINTS[:-1]})
        self.assertEqual(set(hardware.torque.values()), {0})

    def test_keyboard_rejects_existing_torque_without_writes_or_release(self):
        self.operator_terminal()
        hardware = SimulatedArm()
        hardware.torque["shoulder_pan"] = 1
        with hardware.active(), patch("builtins.input") as confirmation:
            with self.assertRaisesRegex(
                RuntimeError, "Existing arm torque.*shoulder_pan=1"
            ):
                keyboard_controller.run_controller(self.keyboard_args())
            confirmation.assert_not_called()
        self.assertEqual(hardware.writes, [])
        self.assertEqual(hardware.torque["shoulder_pan"], 1)

    def test_keyboard_rotates_wrist_independently_and_keeps_its_count_during_translation(self):
        self.operator_terminal()
        hardware = SimulatedArm()
        hardware.positions.update(zip(JOINTS[:-1], (533, 315, 602, 325, 500), strict=True))
        initial = hardware.positions.copy()
        state = keyboard_controller.KeyboardState()
        keys = iter(({"j"}, {"l", "w"}, {"l"}, set(), {"w"}, {"w"}, {"w"}))
        trace = io.StringIO()
        args = self.keyboard_args()
        args.speed_mm_s = 50

        def next_keys():
            pressed = next(keys, None)
            if pressed is None:
                state.quit_requested.set()
                return set()
            return pressed

        with (
            hardware.active(),
            patch.object(state, "snapshot", side_effect=next_keys),
            patch.object(keyboard_controller, "KeyboardState", return_value=state),
            patch.object(keyboard_controller, "keyboard", Mock()),
            patch("builtins.input", side_effect=["START KEYBOARD CONTROL", ""]),
            redirect_stdout(io.StringIO()),
        ):
            self.assertEqual(keyboard_controller.run_controller(args, trace), 0)

        ticks = [r for r in map(json.loads, trace.getvalue().splitlines()) if r["event"] == "tick"]
        negative, simultaneous, positive, released, *rest = ticks
        self.assertLess(negative["goal_counts"]["wrist_roll"], initial["wrist_roll"])
        self.assertGreater(simultaneous["wrist_goal_deg"], negative["wrist_goal_deg"])
        self.assertGreater(positive["wrist_goal_deg"], simultaneous["wrist_goal_deg"])
        for tick in (negative, simultaneous, positive):
            self.assertTrue(tick["sent"])
            self.assertEqual({name: tick["goal_counts"][name] for name in JOINTS if name != "wrist_roll"},
                             {name: value for name, value in initial.items() if name != "wrist_roll"})
        chosen = positive["goal_counts"]["wrist_roll"]
        self.assertFalse(released["sent"])
        self.assertTrue(all(tick["goal_counts"]["wrist_roll"] == chosen for tick in rest))
        self.assertGreater(rest[-1]["goal_tcp_mm"][0], positive["goal_tcp_mm"][0])
        self.assertEqual(hardware.positions["wrist_roll"], chosen)
        self.assertEqual(set(hardware.torque.values()), {0})

    def config(self, **kwargs):
        return SCS215SO101FollowerConfig(
            port="FAKE", calibration_path=DEFAULT_CALIBRATION, **kwargs
        )

    def cli_args(self, *commands, **flags):
        return [
            *commands,
            "--robot.type=scs215_so101_follower",
            "--robot.port=FAKE",
            f"--robot.calibration_path={DEFAULT_CALIBRATION}",
            *[f"--{key}={value}" for key, value in flags.items()],
        ]

    # ---- 发现、身份与共享实现 ----
    def test_fresh_process_discovers_installable_plugin_and_dynamic_factory(self):
        code = """
from lerobot.utils.import_utils import register_third_party_plugins
register_third_party_plugins()
from lerobot.robots import RobotConfig, make_robot_from_config
cls=RobotConfig.get_choice_class('scs215_so101_follower')
robot=make_robot_from_config(cls(port='FAKE'))
assert robot.__class__.__module__ == 'lerobot_robot_scs215.robot'
assert not robot.is_connected
"""
        result = subprocess.run(
            [sys.executable, "-c", code],
            cwd=ROOT,
            capture_output=True,
            text=True,
            timeout=30,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(
            importlib.metadata.distribution("lerobot_robot_scs215").metadata["Name"],
            "lerobot_robot_scs215",
        )

    def test_built_and_direct_bus_share_the_plugin_classes(self):
        from eai_robot.hardware.drivers.lerobot_scs215 import SCS215MotorsBus as DirectBus

        self.assertIs(DirectBus, SCS215MotorsBus)
        self.assertIs(SO101MotorsBus, SCS215MotorsBus)
        self.assertIs(SO101Follower, SCS215SO101Follower)
        from eai_robot.calibration.servo import results as native

        self.assertEqual(native.JOINTS, JOINTS)
        for raw in (-1, 0, 57, 59, 60, 740, 743, 744, 1023, 1024, True):
            self.assertEqual(
                native.feedback_in_range(raw, 60, 740), feedback_in_range(raw, 60, 740)
            )

    def test_direct_backend_keeps_original_connection_error_and_configured_baud(self):
        from eai_robot.hardware.drivers.backends import LeRobotBackend

        bus = Mock(is_connected=False)
        bus.connect.side_effect = OSError("device unavailable")
        with patch(
            "eai_robot.hardware.drivers.lerobot_scs215.SCS215MotorsBus", return_value=bus
        ) as factory:
            with self.assertRaisesRegex(OSError, "device unavailable"):
                LeRobotBackend("FAKE", 500_000)
            factory.assert_called_once_with("FAKE", baudrate=500_000)
        bus.port_handler.closePort.assert_not_called()

    # ---- 连接：只读、身份、失败不留串口 ----
    def test_default_connect_observe_disconnect_preserves_external_torque(self):
        hardware = SimulatedArm()
        hardware.torque = dict.fromkeys(JOINTS, 1)
        with hardware.active():
            robot = make_robot_from_config(self.config())
            robot.connect()
            obs = robot.get_observation()
            self.assertEqual(set(obs), set(robot.action_features))
            robot.disconnect()
        self.assertEqual(hardware.writes, [])
        self.assertEqual(set(hardware.torque.values()), {1})
        self.assertFalse(hardware.port.is_open)

    def test_connect_sends_only_identity_and_limit_reads_at_the_configured_baud(self):
        hardware = SimulatedArm()
        with hardware.active():
            bus = SCS215MotorsBus("FAKE", calibration=load(DEFAULT_CALIBRATION), baudrate=500_000)
            bus.connect()
            bus.disconnect()
        self.assertEqual(hardware.port.baudrate, 500_000)
        self.assertEqual(hardware.writes, [])
        reads = {bytes(f[5:7]) for f in hardware.packets if f[4] == 2}
        # PING has no parameters; every other request is a READ of model, ID or the two limits.
        self.assertTrue(all(f[4] in (1, 2) for f in hardware.packets))
        self.assertEqual(
            reads, {bytes([3, 2]), bytes([5, 1]), bytes([9, 2]), bytes([11, 2])}
        )
        self.assertEqual(len(hardware.packets), 6 * 5)

    def test_connect_failure_closes_port_and_names_the_cause(self):
        for setup, message in (
            (("quiet", "shoulder_lift"), "ping.*shoulder_lift"),
            (("model", "shoulder_lift", 777), "expected SCS215 model"),
            (("id", "shoulder_lift", 9), "ID mismatch"),
            (("limit", "shoulder_lift", 1024), "invalid EEPROM limits"),
        ):
            hardware = SimulatedArm()
            kind, joint, *value = setup
            if kind == "quiet":
                hardware.quiet.add(joint)
            elif kind == "model":
                hardware.models[joint] = value[0]
            elif kind == "id":
                hardware.ids[joint] = value[0]
            else:
                low, _ = hardware.limits[joint]
                hardware.limits[joint] = (low, value[0])
            with self.subTest(setup[0]), hardware.active():
                robot = make_robot_from_config(self.config())
                with self.assertRaisesRegex((ConnectionError, RuntimeError), message):
                    robot.connect()
                self.assertFalse(robot.bus.is_connected)
                self.assertFalse(hardware.port.is_open)
                self.assertEqual(robot.bus.hardware_limits, {})
            self.assertEqual(hardware.writes, [])

    def test_servo_fault_byte_is_reported_without_retry_and_closes_port(self):
        hardware = SimulatedArm()
        hardware.status["elbow_flex"] = 0x40
        with hardware.active():
            robot = make_robot_from_config(self.config())
            with self.assertRaisesRegex(RuntimeError, "elbow_flex.*故障状态.*0x40"):
                robot.connect()
            self.assertFalse(robot.bus.is_connected)
        # One PING to the faulty servo, then the frame is dropped on the floor.
        self.assertEqual(len([f for f in hardware.packets if f[2] == 3]), 1)

    def test_read_retries_a_silent_servo_then_raises_connection_error(self):
        hardware = SimulatedArm()
        with hardware.active():
            robot = make_robot_from_config(self.config())
            robot.connect()
            hardware.quiet.add("wrist_roll")
            with self.assertRaisesRegex(
                ConnectionError, "Present_Position.*'wrist_roll'"
            ):
                robot.get_observation()
            robot.disconnect()

    def test_unplugged_cable_during_motion_raises_and_leaves_no_open_port(self):
        hardware = SimulatedArm()
        with hardware.active():
            robot = make_robot_from_config(self.config(enable_motion=True))
            robot.connect()
            hardware.unplugged = True
            with self.assertRaises(ConnectionError):
                robot.send_action({"shoulder_pan.pos": 0.0})
            # The release cannot be confirmed either: it is reported, and the port is still closed.
            with self.assertRaisesRegex(RuntimeError, "Torque release failed"):
                robot.disconnect()
        self.assertFalse(robot.bus.is_connected)
        self.assertFalse(hardware.port.is_open)

    # ---- 动作、扭矩与限幅 ----
    def test_relative_target_rejects_before_write_and_disconnect_releases(self):
        hardware = SimulatedArm()
        with hardware.active():
            robot = make_robot_from_config(
                self.config(enable_motion=True, max_relative_target=5)
            )
            robot.connect()
            hardware.writes.clear()
            with self.assertRaisesRegex(ValueError, "max_relative_target"):
                robot.send_action({"shoulder_pan.pos": 50.0})
            self.assertEqual(hardware.writes, [])
            robot.disconnect()
        self.assertEqual(set(hardware.torque.values()), {0})
        self.assertTrue(all(r == "Torque_Enable" for r, _, _ in hardware.writes))

    def test_lost_torque_rejects_without_goal_write(self):
        hardware = SimulatedArm()
        with hardware.active():
            robot = make_robot_from_config(self.config(enable_motion=True))
            robot.connect()
            hardware.torque["shoulder_pan"] = 0
            hardware.writes.clear()
            with self.assertRaisesRegex(RuntimeError, "torque lost"):
                robot.send_action({"shoulder_pan.pos": 0.0})
            self.assertEqual(hardware.writes, [])
            robot.disconnect()

    def test_motor_alarm_rejects_without_goal_write(self):
        hardware = SimulatedArm()
        with hardware.active():
            robot = make_robot_from_config(self.config(enable_motion=True))
            robot.connect()
            hardware.status["shoulder_pan"] = 0x20
            hardware.writes.clear()
            with self.assertRaisesRegex(RuntimeError, "shoulder_pan.*故障状态.*0x20"):
                robot.send_action({"shoulder_pan.pos": 0.0})
            self.assertEqual(hardware.writes, [])
            # Release is still sent, but the fault byte makes its read-back fail: that is reported.
            with self.assertRaisesRegex(RuntimeError, "Disconnect failed.*shoulder_pan"):
                robot.disconnect()
            self.assertIn(("Torque_Enable", "shoulder_pan", 0), hardware.writes)
        self.assertFalse(robot.bus.is_connected)
        self.assertFalse(hardware.port.is_open)

    def test_expired_policy_lease_checked_after_bus_validation_before_goal_write(self):
        hardware = SimulatedArm()
        with hardware.active():
            robot = make_robot_from_config(self.config(enable_motion=True))
            robot.connect()
            hardware.writes.clear()

            def expired():
                raise RuntimeError("lease expired during validation")

            with self.assertRaisesRegex(RuntimeError, "lease expired"):
                robot.send_action({"shoulder_pan.pos": 0.0}, before_write=expired)
            self.assertEqual(hardware.writes, [])
            robot.disconnect()

    def test_subset_enable_does_not_release_preexisting_gripper_torque(self):
        hardware = SimulatedArm()
        hardware.torque["gripper"] = 1
        with hardware.active():
            robot = make_robot_from_config(self.config())
            robot.connect()
            robot.enable_motion(list(JOINTS[:-1]))
            robot.send_action({"shoulder_pan.pos": np.float32(0)})
            robot.disconnect()
        self.assertEqual(hardware.torque["gripper"], 1)
        self.assertEqual({hardware.torque[n] for n in JOINTS[:-1]}, {0})
        self.assertFalse(any(n == "gripper" for _, n, _ in hardware.writes))

    def test_enable_preloads_measured_pose_and_submitted_goal_equals_recorded_action(self):
        hardware = SimulatedArm()
        c = hardware.calibration["shoulder_pan"]
        raw = (c.range_min + c.range_max) // 2 + 100
        hardware.positions["shoulder_pan"] = raw
        with hardware.active():
            robot = make_robot_from_config(self.config(enable_motion=True))
            robot.connect()
            goals = [(v, n) for r, n, v in hardware.writes if r == "Goal_Position"]
            self.assertEqual(goals[0][0], raw)  # first goal is the measured pose, before torque on
            self.assertEqual([n for _, n in goals], list(JOINTS))
            sent = robot.send_action(
                {"shoulder_pan.pos": -25.0, "gripper.pos": 80.0}
            )
            self.assertEqual(sent, {"shoulder_pan.pos": -25.0, "gripper.pos": 80.0})
            robot.disconnect()
            # Only the submitted joints are written, in submission order, after the preloaded pose.
            goals = [(v, n) for r, n, v in hardware.writes if r == "Goal_Position"][len(JOINTS):]
        # Normalised [-100, 100] and [0, 100] map linearly onto the calibrated raw range.
        expected = c.range_min + int(0.375 * (c.range_max - c.range_min))
        g = hardware.calibration["gripper"]
        self.assertEqual(goals, [(expected, "shoulder_pan"), (g.range_min + int(0.8 * (g.range_max - g.range_min)), "gripper")])
        self.assertEqual(hardware.positions["shoulder_pan"], expected)

    def test_failed_enable_releases_every_requested_motor(self):
        hardware = SimulatedArm()
        hardware.refuse.add(("shoulder_lift", 0x28, 1))  # Torque_Enable=1 ignored by the servo
        with hardware.active():
            robot = make_robot_from_config(self.config(enable_motion=True))
            with self.assertRaisesRegex(RuntimeError, "write/readback mismatch"):
                robot.connect()
            self.assertFalse(robot.bus.is_connected)
        self.assertEqual(set(hardware.torque.values()), {0})
        enabled = [(n, v) for r, n, v in hardware.writes + hardware.refused if r == "Torque_Enable"]
        self.assertEqual([n for n, v in enabled if v == 1], ["shoulder_pan", "shoulder_lift"])
        self.assertEqual(hardware.refused, [("Torque_Enable", "shoulder_lift", 1)])
        released = [n for n, v in enabled if v == 0]
        self.assertEqual(released[:2], ["shoulder_pan", "shoulder_lift"])

    def test_release_continues_after_one_failed_motor_and_reports_it(self):
        hardware = SimulatedArm()
        with hardware.active():
            robot = make_robot_from_config(self.config(enable_motion=True))
            robot.connect()
            hardware.quiet.add("elbow_flex")
            with self.assertRaisesRegex(RuntimeError, "Torque release failed.*elbow_flex"):
                robot.disconnect()
        self.assertEqual({hardware.torque[n] for n in JOINTS if n != "elbow_flex"}, {0})
        self.assertEqual(hardware.torque["elbow_flex"], 1)
        self.assertFalse(robot.bus.is_connected)

    def test_release_is_confirmed_by_readback_before_torque_is_trusted(self):
        hardware = SimulatedArm()
        hardware.refuse.add(("wrist_roll", 0x28, 0))
        with hardware.active():
            robot = make_robot_from_config(self.config(enable_motion=True))
            robot.connect()
            with self.assertRaisesRegex(RuntimeError, "Torque release failed.*wrist_roll"):
                robot.disconnect()
        self.assertEqual(hardware.torque["wrist_roll"], 1)

    def test_repeated_disconnect_and_stop_are_harmless(self):
        hardware = SimulatedArm()
        with hardware.active():
            robot = make_robot_from_config(self.config(enable_motion=True))
            robot.connect()
            robot.disconnect()
            robot.disconnect()
            robot.bus.disconnect()
        self.assertEqual(set(hardware.torque.values()), {0})
        self.assertFalse(robot.bus.is_connected)

    def test_out_of_range_observation_is_not_silently_clipped(self):
        hardware = SimulatedArm()
        with hardware.active():
            robot = make_robot_from_config(self.config())
            robot.connect()
            hardware.positions["shoulder_lift"] = hardware.calibration["shoulder_lift"].range_min - 6
            with self.assertRaisesRegex(RuntimeError, "observation outside"):
                robot.get_observation()
            robot.disconnect()
        self.assertEqual(hardware.writes, [])

    def test_observation_normalisation_follows_the_shared_calibration(self):
        hardware = SimulatedArm()
        with hardware.active():
            robot = make_robot_from_config(self.config())
            robot.connect()
            hardware.positions["shoulder_lift"] = hardware.calibration["shoulder_lift"].range_min
            hardware.positions["gripper"] = hardware.calibration["gripper"].range_max
            hardware.positions["shoulder_pan"] = hardware.calibration["shoulder_pan"].range_min
            obs = robot.get_observation()
            robot.disconnect()
        self.assertAlmostEqual(obs["shoulder_lift.pos"], -100.0)
        self.assertAlmostEqual(obs["gripper.pos"], 100.0)
        self.assertAlmostEqual(obs["shoulder_pan.pos"], -100.0)

    def test_camera_failure_closes_bus_before_motion_enable(self):
        hardware = SimulatedArm()
        hardware.camera.connect.side_effect = OSError("camera absent")
        with hardware.active():
            robot = make_robot_from_config(
                self.config(
                    enable_motion=True,
                    cameras={
                        "front": OpenCVCameraConfig(
                            index_or_path=0, width=3, height=2, fps=100
                        )
                    },
                )
            )
            with self.assertRaisesRegex(OSError, "camera absent"):
                robot.connect()
            self.assertFalse(robot.bus.is_connected)
        self.assertEqual(hardware.writes, [])

    # ---- 寄存器边界 ----
    def test_bus_never_touches_eeprom_and_has_no_sync_read(self):
        hardware = SimulatedArm()
        with hardware.active():
            bus = SCS215MotorsBus("FAKE", calibration=load(DEFAULT_CALIBRATION))
            bus.connect()
            bus.configure_motors()
            with self.assertRaises(RuntimeError):
                bus.write_calibration({})
            with self.assertRaises(NotImplementedError):
                bus.sync_read("Present_Position")
            self.assertEqual(bus.model_number_table, {"scs215": 1315})
            self.assertEqual(bus.model_resolution_table, {"scs215": 1024})
            with self.assertRaises(ValueError):
                bus.sync_write("Goal_Position", {"shoulder_pan": 2000}, normalize=False)
            bus.disconnect()
        self.assertEqual(hardware.writes, [])
        self.assertFalse(any(f[4] == 3 for f in hardware.packets))

    def test_writes_without_status_reply_are_still_verified_by_readback(self):
        hardware = SimulatedArm()
        hardware.ack_writes = False
        with hardware.active():
            robot = make_robot_from_config(self.config(enable_motion=True))
            robot.connect()
            robot.send_action({"shoulder_pan.pos": 0.0})
            robot.disconnect()
        self.assertEqual(set(hardware.torque.values()), {0})

    def test_acked_register_write_reports_a_lost_servo(self):
        hardware = SimulatedArm()
        with hardware.active():
            bus = SCS215MotorsBus("FAKE")
            bus.connect(handshake=False)
            bus.write("Goal_Velocity", "shoulder_pan", 300, normalize=False)
            self.assertIn(("Goal_Velocity", "shoulder_pan", 300), hardware.writes)
            hardware.quiet.add("shoulder_pan")
            with self.assertRaisesRegex(ConnectionError, "Goal_Velocity"):
                bus.write("Goal_Velocity", "shoulder_pan", 301, normalize=False)
            hardware.quiet.clear()
            hardware.status["shoulder_pan"] = 0x10
            with self.assertRaisesRegex(RuntimeError, "故障状态"):
                bus.write("Goal_Velocity", "shoulder_pan", 302, normalize=False)
            bus.disconnect()

    # ---- 标准 CLI ----
    def test_standard_calibrate_cli_verifies_current_file_without_any_write(self):
        module = importlib.import_module("lerobot.scripts.lerobot_calibrate")
        hardware = SimulatedArm()
        with (
            hardware.active(),
            patch.object(sys, "argv", self.cli_args("lerobot-calibrate", **{"robot.enable_motion": "true"})),
            patch("builtins.input", return_value=""),
            redirect_stdout(io.StringIO()),
        ):
            module.main()
        self.assertEqual(hardware.writes, [])

    def test_standard_teleoperate_cli_runs_real_loop_and_releases(self):
        module = importlib.import_module("lerobot.scripts.lerobot_teleoperate")
        hardware = SimulatedArm()
        flags = {
            "robot.enable_motion": "true",
            "teleop.type": "so101_leader",
            "teleop.port": "FAKE",
            "teleop.use_degrees": "false",
            "teleop_time_s": "0.01",
            "fps": "100",
        }
        with (
            hardware.active(),
            patch.object(sys, "argv", self.cli_args("lerobot-teleoperate", **flags)),
            patch.object(
                module, "make_teleoperator_from_config", return_value=FakeLeader()
            ),
            redirect_stdout(io.StringIO()),
        ):
            module.main()
        self.assertGreater(
            len([w for w in hardware.writes if w[0] == "Goal_Position"]), 6
        )
        self.assertEqual(set(hardware.torque.values()), {0})
        self.assertFalse(any(r in EEPROM_REGISTERS for r, _, _ in hardware.writes))

    def test_teleoperate_cli_releases_torque_when_the_teleoperator_dies(self):
        module = importlib.import_module("lerobot.scripts.lerobot_teleoperate")
        hardware = SimulatedArm()
        flags = {
            "robot.enable_motion": "true",
            "teleop.type": "so101_leader",
            "teleop.port": "FAKE",
            "teleop.use_degrees": "false",
            "teleop_time_s": "5",
            "fps": "100",
        }
        with (
            hardware.active(),
            patch.object(sys, "argv", self.cli_args("lerobot-teleoperate", **flags)),
            patch.object(
                module, "make_teleoperator_from_config", return_value=CrashingLeader()
            ),
            redirect_stdout(io.StringIO()),
            self.assertRaises(OSError),
        ):
            module.main()
        self.assertEqual(set(hardware.torque.values()), {0})
        self.assertFalse(hardware.port.is_open)

    def record_flags(self, output, **extra):
        flags = {
            "robot.enable_motion": "true",
            "teleop.type": "so101_leader",
            "teleop.port": "FAKE",
            "teleop.use_degrees": "false",
            "robot.cameras": "{front: {type: opencv, index_or_path: 0, width: 3, height: 2, fps: 100}}",
            "dataset.repo_id": "local/plugin_test",
            "dataset.root": str(output),
            "dataset.single_task": "simulated control",
            "dataset.push_to_hub": "false",
            "dataset.num_episodes": "1",
            "dataset.episode_time_s": "0.03",
            "dataset.reset_time_s": "0",
            "dataset.fps": "100",
            "dataset.video": "false",
            "play_sounds": "false",
        }
        flags.update(extra)
        return flags

    def test_standard_record_cli_saves_local_episode_and_rgb_frames(self):
        module = importlib.import_module("lerobot.scripts.lerobot_record")
        hardware = SimulatedArm()
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "dataset"
            events = {"exit_early": False, "stop_recording": False, "rerecord_episode": False}
            with (
                hardware.active(),
                patch.object(sys, "argv", self.cli_args("lerobot-record", **self.record_flags(output))),
                patch.object(
                    module, "make_teleoperator_from_config", return_value=FakeLeader()
                ),
                patch.object(
                    module, "init_keyboard_listener", return_value=(None, events)
                ),
                redirect_stdout(io.StringIO()),
            ):
                module.main()
            info = json.loads((output / "meta/info.json").read_text())
            self.assertEqual(info["total_episodes"], 1)
            self.assertGreater(info["total_frames"], 0)
            self.assertEqual(info["robot_type"], "scs215_so101_follower")
            self.assertEqual(
                info["features"]["observation.images.front"]["shape"], [2, 3, 3]
            )
            self.assertEqual(info["features"]["action"]["shape"], [6])
            self.assertEqual(
                info["features"]["action"]["names"], [f"{name}.pos" for name in JOINTS]
            )
            self.assertTrue(list(output.rglob("*.parquet")))
        self.assertEqual(set(hardware.torque.values()), {0})
        self.assertFalse(hardware.port.is_open)

    def test_record_cli_releases_torque_when_recording_raises(self):
        module = importlib.import_module("lerobot.scripts.lerobot_record")
        hardware = SimulatedArm()
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "dataset"
            events = {"exit_early": False, "stop_recording": False, "rerecord_episode": False}
            with (
                hardware.active(),
                patch.object(sys, "argv", self.cli_args(
                    "lerobot-record",
                    **self.record_flags(output, **{"dataset.episode_time_s": "5"}),
                )),
                patch.object(
                    module, "make_teleoperator_from_config", return_value=CrashingLeader()
                ),
                patch.object(
                    module, "init_keyboard_listener", return_value=(None, events)
                ),
                redirect_stdout(io.StringIO()),
                self.assertRaises(OSError),
            ):
                module.main()
        self.assertEqual(set(hardware.torque.values()), {0})
        self.assertFalse(hardware.port.is_open)

    # ---- 软件标定 ----
    def test_manual_calibration_is_backed_up_and_never_writes_eeprom(self):
        hardware = SimulatedArm()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "arm.json"
            original = DEFAULT_CALIBRATION.read_bytes()
            path.write_bytes(original)
            path.with_suffix(".meta.json").write_text('{"method":"old_snapshot"}')
            config = SCS215SO101FollowerConfig(port="FAKE", calibration_path=path)
            mins = {n: c.range_min + 1 for n, c in hardware.calibration.items()}
            maxes = {n: c.range_max - 1 for n, c in hardware.calibration.items()}
            with (
                hardware.active(),
                patch.object(
                    SCS215MotorsBus,
                    "record_ranges_of_motion",
                    return_value=(mins, maxes),
                ),
                patch("builtins.input", side_effect=["c", "", "SAVE"]),
                redirect_stdout(io.StringIO()),
            ):
                robot = make_robot_from_config(config)
                robot.connect(calibrate=False)
                robot.calibrate()
                robot.disconnect()
            self.assertEqual(load(path)["shoulder_lift"].range_min, 61)
            backups = [
                p
                for p in Path(directory).glob("arm.*.bak.json")
                if ".meta." not in p.name
            ]
            self.assertEqual(backups[0].read_bytes(), original)
            metadata = json.loads(path.with_suffix(".meta.json").read_text())
            self.assertFalse(metadata["eeprom_modified"])
            self.assertEqual(hardware.writes, [])

    def test_manual_calibration_creates_a_missing_directory(self):
        hardware = SimulatedArm()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "new" / "arm.json"
            mins = {n: c.range_min + 1 for n, c in hardware.calibration.items()}
            maxes = {n: c.range_max - 1 for n, c in hardware.calibration.items()}
            # No existing calibration: the "verify current file" prompt is skipped.
            with (
                hardware.active(),
                patch.object(SCS215MotorsBus, "record_ranges_of_motion", return_value=(mins, maxes)),
                patch("builtins.input", side_effect=["", "SAVE"]) as prompts,
                redirect_stdout(io.StringIO()),
            ):
                robot = make_robot_from_config(
                    SCS215SO101FollowerConfig(port="FAKE", calibration_path=path)
                )
                robot.connect(calibrate=False)
                robot.calibrate()
                robot.disconnect()
            self.assertEqual(prompts.call_count, 2)
            self.assertEqual(set(load(path)), set(JOINTS))
            self.assertEqual(hardware.writes, [])

    def test_cancelled_calibration_keeps_file_and_active_ranges(self):
        hardware = SimulatedArm()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "arm.json"
            path.write_bytes(DEFAULT_CALIBRATION.read_bytes())
            original = path.read_bytes()
            mins = {n: c.range_min + 1 for n, c in hardware.calibration.items()}
            maxes = {n: c.range_max - 1 for n, c in hardware.calibration.items()}
            with (
                hardware.active(),
                patch.object(
                    SCS215MotorsBus,
                    "record_ranges_of_motion",
                    return_value=(mins, maxes),
                ),
                patch("builtins.input", side_effect=["c", "", "cancel"]),
                redirect_stdout(io.StringIO()),
            ):
                robot = make_robot_from_config(
                    SCS215SO101FollowerConfig(port="FAKE", calibration_path=path)
                )
                robot.connect(calibrate=False)
                with self.assertRaisesRegex(RuntimeError, "cancelled"):
                    robot.calibrate()
                robot.disconnect()
            self.assertEqual(path.read_bytes(), original)
            self.assertEqual(hardware.writes, [])


if __name__ == "__main__":
    unittest.main()
