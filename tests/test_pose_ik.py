import unittest
from unittest.mock import Mock

import numpy as np

from eai_robot.control.planning.cartesian import ARM_JOINT_NAMES, URDF, URDFFK
from eai_robot.geometry.pose_ik import PoseIK, Attitude
from eai_robot.hardware.drivers.backends import FencedSerial
from eai_robot.runtime.ownership import MotionOwnership, Preempted
from eai_robot.runtime.primitives import gap_target
from eai_scs215.protocol import Bus


class PoseTests(unittest.TestCase):
    def setUp(self):
        fk = URDFFK(URDF, "gripper_frame_link", ARM_JOINT_NAMES)
        self.ik = PoseIK(fk, [-8, 4, 0], np.eye(4))
        self.q = np.array([10., -40., 65., 65., 22.])

    def test_roundtrip(self):
        for yaw in (False, True):
            goal = self.ik.pose(self.q, yaw)
            solved = self.ik.solve(goal, self.q+2, yaw)
            np.testing.assert_allclose(solved, self.q, atol=.1)
        self.assertAlmostEqual(self.ik.pose(self.q)[3], 90)
        np.testing.assert_allclose(self.ik.fk.forward_kinematics(self.q)[:3, 2], [0,0,-1], atol=.0001)
        with self.assertRaises(ValueError):
            self.ik.solve([900, 0, 500, 90, 0], self.q)

    def test_stationary_tcp_roll_and_line(self):
        desk = Mock()
        desk.angles.return_value = self.q
        xyz = self.ik.pose(self.q)[:3]
        for delta in (0, 3):
            plan = self.ik.plan(desk, {}, xyz+[delta,0,0], Attitude(90, -27),
                                15, .05, "line", lambda: None)
            self.assertTrue(plan.waypoints)
            self.assertLessEqual(len(plan.waypoints), 5)
            for point in plan.waypoints:
                self.assertLessEqual(point.position_error_m, .0001)
            self.assertAlmostEqual(plan.joint_path[-1][4], 27, delta=.05)
        with self.assertRaises(ValueError):
            Attitude.measured(self.q).update(roll=0, grasp_yaw=90)
        with self.assertRaises(ValueError):
            Attitude(60, 0).update(grasp_yaw=90)

    def test_gap(self):
        data = {"张开":{"gap_raw":[[10,300],[20,400]]}, "合拢":{"gap_raw":[[10,310],[20,410]]}}
        self.assertEqual(gap_target(data, 15, 300), 350)
        self.assertEqual(gap_target(data, 15, 420), 360)
        with self.assertRaises(ValueError):
            gap_target(data, 22, 420)

    def test_final_wire_fence(self):
        port = Mock()
        owner = MotionOwnership("run", 10, cancel=lambda:None, confirm_hold=lambda:True)
        lease = owner.acquire("old")
        bus = Bus(FencedSerial(port, lambda packet, tx: owner.send(lease, tx)))
        port.reset_input_buffer.side_effect = lambda: owner.takeover("next")
        with self.assertRaises(Preempted):
            bus.verified_write(1, 40, 1)
        with self.assertRaises(Preempted):
            bus.sync_positions({1: 340})
        port.write.assert_not_called()
