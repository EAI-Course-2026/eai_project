from __future__ import annotations

import unittest
from unittest.mock import Mock

import numpy as np

from eai_robot.interfaces.input.keyboard import (
    DEFAULT_URDF, EncoderJog, GripperJog, JogDynamics, direction_from_keys, orthogonal_trim, read_motion_feedback,
)
from eai_robot.calibration.servo.results import load
from eai_robot.runtime.execution.feedback import arm_degrees_from_raw
from eai_robot.geometry.joint_mapping import ARM_JOINT_NAMES, SO101JointMapper
from eai_robot.geometry.position_ik import DampedLeastSquaresIK
from eai_robot.geometry.urdf_fk import URDFFK
from eai_robot.hardware.robots.so101 import DEFAULT_CALIBRATION


class KeyboardDirectionTest(unittest.TestCase):
    def test_gripper_latches_after_contact_even_if_close_is_released(self):
        mapper = SO101JointMapper(load(DEFAULT_CALIBRATION))
        gripper = GripperJog(mapper, 284, False, 30, 0.05)
        self.assertEqual(gripper.update(-1, 284, 0), 278)
        self.assertEqual(gripper.update(-1, 284, 0.05), 276)
        self.assertEqual(gripper.update(0, 284, 0.15), 276)
        self.assertEqual(gripper.update(0, 284, 0.21), 282)
        self.assertEqual(gripper.phase, "holding")
        self.assertEqual(gripper.update(-1, 284, 0.5), 282)
        self.assertGreater(gripper.update(1, 284, 0.55), 284)
        self.assertEqual(gripper.phase, "opening")

    def test_gripper_can_close_freely_until_the_calibrated_endpoint(self):
        mapper = SO101JointMapper(load(DEFAULT_CALIBRATION))
        position = 280
        gripper = GripperJog(mapper, position, False, 30, 0.05)
        for tick in range(20):
            position = gripper.update(-1, position, tick * 0.05)
        self.assertEqual(position, mapper.calibration["gripper"].range_min)
        self.assertEqual(gripper.phase, "closing")
        gripper.update(0, position, 1)
        self.assertEqual(gripper.phase, "idle")

    def test_jog_ramps_and_drops_previous_joint_step_on_reversal(self):
        dynamics = JogDynamics(period_s=0.05, ramp_s=0.15, following_scale_deg=2)
        forward = direction_from_keys({"w"})
        np.testing.assert_allclose([dynamics.update(forward)[0] for _ in range(3)], [1/3, 2/3, 1])
        dynamics.preferred_step = np.ones(5)

        speed, _, preferred = dynamics.update(-forward)

        self.assertAlmostEqual(speed, 1/3)
        self.assertIsNone(preferred)

    def test_jog_uses_dynamic_lag_for_speed_and_joint_weights(self):
        dynamics = JogDynamics(period_s=0.05, ramp_s=0, following_scale_deg=2)
        forward = direction_from_keys({"w"})
        stationary = np.array([0, 0, 0, 4, 0])
        dynamics.observe(stationary, np.zeros(5), settled=True)
        speed0, weights0, _ = dynamics.update(forward)
        self.assertEqual(speed0, 1)
        np.testing.assert_allclose(weights0, np.ones(5))

        dynamics.observe(stationary + np.array([0, 0, 0, 2, 0]), np.zeros(5))
        speed, weights, _ = dynamics.update(forward)

        self.assertAlmostEqual(speed, 1 / np.sqrt(2))
        self.assertGreater(weights[3], weights[0])

        # Gravity droop relaxing toward zero (4 -> 1 deg) must not brake or penalize weights.
        dynamics.observe(np.array([0, 0, 0, 1, 0]), np.zeros(5))
        speed_relax, weights_relax, _ = dynamics.update(forward)
        self.assertEqual(speed_relax, 1)
        np.testing.assert_allclose(weights_relax, np.ones(5))

    def test_pitch_locked_differential_step_preserves_pitch_on_x_and_z_moves(self):
        fk = URDFFK(DEFAULT_URDF, "gripper_frame_link", ARM_JOINT_NAMES)
        mapper = SO101JointMapper(load(DEFAULT_CALIBRATION))
        initial = dict(zip(ARM_JOINT_NAMES, (533, 315, 602, 325, 500), strict=True))
        q0 = arm_degrees_from_raw(mapper, initial)
        pitch0 = float(np.sum(q0[1:4]))
        for disp in (np.array([0.002, 0.0, 0.0]), np.array([0.0, 0.0, 0.002])):
            ik = DampedLeastSquaresIK(fk, joint_margin_deg=2)
            q = q0.copy()
            for _ in range(10):
                pitch_delta = np.deg2rad(pitch0 - float(np.sum(q[1:4])))
                step = ik.differential_step(q, disp, 5, pitch_delta_rad=pitch_delta)
                self.assertTrue(step.success)
                q = step.joint_degrees
            self.assertLess(abs(float(np.sum(q[1:4])) - pitch0), 0.5)

    def test_orthogonal_trim_respects_deadband_direction_and_cap(self):
        origin = np.array([0.20, 0.0, 0.15])
        direction = np.array([1.0, 0.0, 0.0])
        # Pure along-axis motion + small 1.5 mm Z drift inside 2 mm deadband -> zero trim
        np.testing.assert_allclose(
            orthogonal_trim(origin + np.array([0.05, 0.0, -0.0015]), origin, direction, 0.001),
            np.zeros(3),
        )
        # 12 mm Z drop -> upward (+Z) trim, zero X/Y, capped at max_step_m
        trim = orthogonal_trim(origin + np.array([0.05, 0.0, -0.012]), origin, direction, 0.001)
        self.assertAlmostEqual(trim[0], 0.0)
        self.assertAlmostEqual(trim[1], 0.0)
        self.assertAlmostEqual(trim[2], 0.001)

    def test_encoder_targets_preserve_downward_jog_after_quantization(self):
        fk = URDFFK(DEFAULT_URDF, "gripper_frame_link", ARM_JOINT_NAMES)
        mapper = SO101JointMapper(load(DEFAULT_CALIBRATION))
        initial = dict(zip(ARM_JOINT_NAMES, (533, 315, 602, 325, 500), strict=True))
        q = arm_degrees_from_raw(mapper, initial)
        start = fk.forward_kinematics(q)[:3, 3]
        ik = DampedLeastSquaresIK(fk, joint_margin_deg=2)
        step = ik.differential_step(q, np.array([0.0, 0.0, -0.0025]), 5)
        encoder = EncoderJog(mapper, fk)
        targets, position = encoder.select(step, q, ik.lower_deg, ik.upper_deg, 5)

        self.assertTrue(step.success)
        self.assertGreater(start[2] - position[2], 0.002)
        action = encoder.action(targets)
        decoded = {name: mapper.normalized_to_raw(name, action[f"{name}.pos"]) for name in targets}
        self.assertEqual(decoded, targets)

    def test_feedback_rejects_unreceived_goal(self):
        robot = Mock()
        mapper = Mock()
        mapper.urdf_degrees_to_raw.return_value = 500

        def read(register, name, **kwargs):
            return {"Present_Position": 400, "Torque_Enable": 1, "Status": 0, "Goal_Position": 400}[
                register
            ]

        robot.bus.read.side_effect = read
        with self.assertRaisesRegex(
            RuntimeError, "goal was not accepted.*sent raw=500"
        ):
            read_motion_feedback(robot, mapper, np.zeros(5))

    def test_feedback_rejects_lost_torque(self):
        robot = Mock()
        robot.bus.read.return_value = 0
        with self.assertRaisesRegex(RuntimeError, "torque feedback is 0"):
            read_motion_feedback(robot, Mock(), np.zeros(5))

    def test_feedback_returns_actual_positions_when_goals_accepted(self):
        robot = Mock()
        mapper = Mock()
        mapper.urdf_degrees_to_raw.return_value = 500
        robot.bus.read.side_effect = lambda register, name, **kwargs: {
            "Present_Position": 400,
            "Torque_Enable": 1, "Status": 0,
            "Goal_Position": 500,
        }[register]
        self.assertEqual(
            read_motion_feedback(robot, mapper, np.zeros(5)),
            dict.fromkeys(ARM_JOINT_NAMES, 400),
        )

    def test_single_axis_keys(self) -> None:
        np.testing.assert_allclose(direction_from_keys({"w"}), [1.0, 0.0, 0.0])
        np.testing.assert_allclose(direction_from_keys({"s"}), [-1.0, 0.0, 0.0])
        np.testing.assert_allclose(direction_from_keys({"a"}), [0.0, 1.0, 0.0])
        np.testing.assert_allclose(direction_from_keys({"d"}), [0.0, -1.0, 0.0])
        np.testing.assert_allclose(direction_from_keys({"r"}), [0.0, 0.0, 1.0])
        np.testing.assert_allclose(direction_from_keys({"f"}), [0.0, 0.0, -1.0])

    def test_opposite_keys_cancel(self) -> None:
        np.testing.assert_allclose(
            direction_from_keys({"w", "s", "r", "f"}), [0.0, 0.0, 0.0]
        )

    def test_diagonal_is_normalized(self) -> None:
        direction = direction_from_keys({"w", "a", "r"})
        self.assertAlmostEqual(float(np.linalg.norm(direction)), 1.0)
        self.assertTrue(np.all(direction > 0))


if __name__ == "__main__":
    unittest.main()
