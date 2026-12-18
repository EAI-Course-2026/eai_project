"""Operator gates with a fake terminal and a fake B bus."""
from contextlib import nullcontext
from pathlib import Path
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from eai_robot.interfaces.input import keyboard, reset
from eai_robot.skills.ready import pair_ready as pair


class OperatorTests(TestCase):
    def setUp(self):
        self.args = SimpleNamespace(anchor=object(), compensate_home=True, trace=Path("session.jsonl"))
        self.owner = Mock()
        self.state = keyboard.KeyboardState()

    def menu(self, keys, effects):
        with patch.object(reset, "terminal", return_value=nullcontext(Mock(side_effect=keys))), \
             patch.object(reset, "ResetSkill") as factory:
            factory.return_value.reset.side_effect = effects
            result = reset.reset_menu(self.owner, self.args, self.state)
            factory.assert_called_once_with(self.owner, self.args.anchor, compensate=True)
            return result, factory.return_value.reset

    def test_no_scene_confirmation_no_motion(self):
        result, run = self.menu([b"n"], [])
        self.assertFalse(result)
        run.assert_not_called()

    def test_undervoltage_requires_h_and_new_confirmation(self):
        result, run = self.menu([b"y", b"h", b"y"], [pair.ResetSupplyError(), None])
        self.assertTrue(result)
        self.assertEqual(run.call_count, 2)
        self.assertNotEqual(*(call.kwargs["trace"] for call in run.call_args_list))

    def test_fault_does_not_offer_retry(self):
        for fault in (pair.ResetPowerFault, ConnectionError, pair.ResetCancelled):
            with self.assertRaises(fault):
                self.menu([b"y"], [fault()])

    def test_only_supported_release_disables_and_checks_every_axis(self):
        robot = self.owner.robot
        robot.bus.read.return_value = 0
        def key():
            robot.bus.disable_torque.assert_not_called()
            return next(keys)
        keys = iter([b" ", b"q", b"x"])
        with patch.object(reset, "terminal", return_value=nullcontext(key)):
            self.assertEqual(reset.release_supported(robot, pair.JOINTS), dict.fromkeys(pair.JOINTS, 0))
        robot.bus.disable_torque.assert_called_once()
        self.assertEqual(robot.bus.read.call_count, 6)

    def test_disconnect_never_releases(self):
        with patch.object(reset, "terminal", return_value=nullcontext(Mock(side_effect=EOFError))):
            with self.assertRaises(EOFError):
                reset.release_supported(self.owner.robot, pair.JOINTS)
        self.owner.robot.bus.disable_torque.assert_not_called()

    def test_keyboard_alarm_and_communication_loss_abort(self):
        robot = self.owner.robot
        robot.bus.read.side_effect = [400, 1, 1]
        with self.assertRaisesRegex(RuntimeError, "alarm"):
            keyboard.read_motion_feedback(robot, Mock(), None, command_raw={"wrist_roll": 400})
        robot.bus.read.side_effect = ConnectionError()
        with self.assertRaises(ConnectionError):
            keyboard.read_raw_motors(robot, pair.JOINTS)
        self.assertEqual(robot.bus.read.call_count, 4)
