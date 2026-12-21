"""Offline unit tests for ./robot CLI routing, formatting, raw group, and console."""
import io
import json
import os
import unittest
from unittest.mock import patch

from eai_robot.interfaces.cli import robot as robot_cli


def _sample_state(*, holder="operator", blocked=False, torque=True, enabled=True):
    return {
        "ok": True,
        "arm": "arm_02",
        "run": "11112222333344445555666677778888",
        "id": "abcd",
        "state": {
            "connected": True,
            "busy": False,
            "torque": torque,
            "enabled": enabled,
            "motion": "idle",
            "error": None,
            "joints": [
                {"name": "shoulder_pan", "raw": 349, "ratio": 0.42, "voltage": 5.0, "torque": torque, "status": 0},
            ],
            "targets": [349],
            "tcp": [180.2, -4.5, 62.1],
            "feedback_age_ms": 12,
            "current_hold_or_command_error_mm": 1.4,
            "joint_error_deg": 0.8,
            "ownership": {
                "holder": holder,
                "lease_id": 1 if holder else None,
                "ttl_s": 300,
                "remaining_s": 285.0 if holder else None,
                "blocked": blocked,
                "faulted": False,
            },
        },
    }


class RobotCliTests(unittest.TestCase):
    def test_parse_lease_accepts_raw_or_wrapped_acquire_json(self):
        lease = {"run": "r", "holder": "op", "lease_id": 1, "secret": "s"}
        self.assertIsNone(robot_cli.parse_lease(None))
        self.assertIsNone(robot_cli.parse_lease("null"))
        self.assertEqual(robot_cli.parse_lease(json.dumps(lease)), lease)
        self.assertEqual(robot_cli.parse_lease(json.dumps({"ok": True, "lease": lease})), lease)
        with self.assertRaises(ValueError):
            robot_cli.parse_lease("{bad")
        with self.assertRaises(ValueError):
            robot_cli.parse_lease("123")

    def test_help_and_parser_groups(self):
        help_text = robot_cli.parser().format_help()
        for token in ("Observation", "Lease", "Motion", "Low-level / debug", "console", "raw <cmd>", "--human"):
            self.assertIn(token, help_text)
        args = vars(robot_cli.parser().parse_args(["serve", "--arm", "arm_02", "--lease-ttl", "600"]))
        self.assertEqual(args["lease_ttl"], 600.0)
        raw_args = vars(robot_cli.parser().parse_args(["raw", "jog", "gripper", "5"]))
        self.assertEqual((raw_args["command"], raw_args["raw_command"], raw_args["joint"], raw_args["delta"]),
                         ("raw", "jog", "gripper", 5))

    def test_agent_default_json_vs_human_flag(self):
        err_reply = {
            "ok": False,
            "arm": "arm_02",
            "run": "r",
            "id": "1",
            "code": "motion_blocked",
            "error": "Preempted: motion lease revoked or expired; motion blocked",
        }
        with patch("eai_robot.runtime.arm_broker.request", return_value=err_reply):
            buf = io.StringIO()
            with patch("sys.stdout", buf), patch.dict(os.environ, {}, clear=False):
                os.environ.pop("RUA_LEASE", None)
                rc = robot_cli.main(["step", "x", "5"])
            self.assertEqual(rc, 1)
            payload = json.loads(buf.getvalue())
            self.assertEqual(payload["code"], "motion_blocked")
            self.assertNotIn("提示", buf.getvalue())

            buf_h = io.StringIO()
            with patch("sys.stdout", buf_h):
                rc_h = robot_cli.main(["-H", "step", "x", "5"])
            self.assertEqual(rc_h, 1)
            self.assertIn("[FAIL motion_blocked]", buf_h.getvalue())
            self.assertIn("unlock", buf_h.getvalue())

    def test_raw_command_dispatches_to_broker_action(self):
        calls = []

        def fake_request(action, args, lease=None):
            calls.append((action, args, lease))
            return _sample_state()

        reply = robot_cli.dispatch("raw", {"raw_command": "plan", "xyz": [1.0, 2.0, 3.0], "speed": 10},
                                   lease=None, broker_request=fake_request)
        self.assertTrue(reply["ok"])
        self.assertEqual(calls, [("plan", {"xyz": [1.0, 2.0, 3.0], "speed": 10}, None)])

    def test_console_auto_acquires_executes_and_releases(self):
        calls = []
        issued = {"run": "11112222333344445555666677778888", "holder": "operator", "lease_id": 3, "secret": "tok"}

        def fake_request(action, args, lease=None):
            calls.append((action, args, lease))
            if action == "state":
                return _sample_state(holder=None)
            if action == "acquire":
                return {"ok": True, "arm": "arm_02", "run": issued["run"], "id": "1", "lease": issued}
            if action in ("enable", "step"):
                return _sample_state(holder="operator")
            if action in ("heartbeat", "release"):
                return {"ok": True, "arm": "arm_02", "run": issued["run"], "id": "2"}
            raise AssertionError(f"unexpected action {action}")

        script = iter(["enable", "step x 5", "json", "state", "quit"])
        outputs = []
        rc = robot_cli.run_console(
            {"holder": "operator", "heartbeat": 60.0, "readonly": False, "json": False},
            input_fn=lambda _prompt: next(script),
            output_fn=outputs.append,
            broker_request=fake_request,
            env_lease="",
        )
        self.assertEqual(rc, 0)
        actions = [c[0] for c in calls]
        self.assertEqual(actions, ["state", "acquire", "enable", "step", "state", "release"])
        self.assertEqual(calls[2][2], issued)
        self.assertEqual(calls[3][1], {"axis": "x", "mm": 5})
        self.assertEqual(calls[-1][2], issued)
        # After toggling json mode, the state output is valid JSON
        self.assertTrue(json.loads(outputs[-2])["ok"])

    def test_console_enters_readonly_when_blocked_and_accepts_use(self):
        issued = {"run": "11112222333344445555666677778888", "holder": "operator", "lease_id": 4, "secret": "tok"}
        calls = []

        def fake_request(action, args, lease=None):
            calls.append((action, args, lease))
            if action == "state":
                return _sample_state(holder=None, blocked=True)
            if action == "acquire":
                return {"ok": False, "code": "motion_blocked", "error": "HoldUnconfirmed: motion blocked"}
            if action in ("heartbeat", "release"):
                return {"ok": True, "arm": "arm_02", "run": issued["run"], "id": "3"}
            raise AssertionError(f"unexpected action {action}")

        script = iter([f"use {json.dumps(issued)}", "quit"])
        outputs = []
        rc = robot_cli.run_console(
            {"holder": "operator", "heartbeat": 60.0, "readonly": False, "json": False},
            input_fn=lambda _prompt: next(script),
            output_fn=outputs.append,
            broker_request=fake_request,
            env_lease="",
        )
        self.assertEqual(rc, 0)
        self.assertEqual([c[0] for c in calls], ["state", "acquire", "heartbeat", "release"])
        self.assertTrue(any("只读 console" in line for line in outputs))
        self.assertTrue(any("已切换租约 #4" in line for line in outputs))

    def test_format_human_renders_tcp_dict_and_endpoint_residual(self):
        reply = _sample_state()
        reply["state"]["tcp"] = {"xyz_mm": [180.2, -4.5, 62.1]}
        reply["state"]["motion"] = "settled"
        reply["state"]["last_endpoint"] = {
            "error_mm": 4.8,
            "max_joint_err_counts": 6,
            "trims": 3,
            "target_mm": [185.0, -4.5, 62.1],
            "measured_mm": [180.2, -4.5, 62.1],
        }
        text = robot_cli.format_human("step", reply, in_console=True)
        self.assertIn("TCP: (180.2, -4.5, 62.1) mm", text)
        self.assertIn("endpoint: err=4.8mm, max_joint=6ct, trims=3", text)

    def test_console_heartbeat_failure_clears_lease_without_unbound_error(self):
        import time as _time
        issued = {"run": "11112222333344445555666677778888", "holder": "operator", "lease_id": 5, "secret": "tok"}
        hb_seen = []

        def fake_request(action, args, lease=None):
            if action == "state":
                return _sample_state(holder=None)
            if action == "acquire":
                return {"ok": True, "arm": "arm_02", "run": issued["run"], "id": "1", "lease": issued}
            if action == "heartbeat":
                hb_seen.append(lease)
                return {"ok": False, "code": "motion_blocked", "error": "HoldUnconfirmed: motion blocked"}
            return {"ok": True, "arm": "arm_02", "run": issued["run"], "id": "2"}

        def slow_input(_prompt):
            _time.sleep(0.15)
            return "quit"

        outputs = []
        with patch.object(robot_cli, "format_human", wraps=robot_cli.format_human):
            # Force a tiny heartbeat interval by setting ttl_s=0.05 in state reply
            orig_state = _sample_state(holder=None)
            orig_state["state"]["ownership"]["ttl_s"] = 0.05
            def req(action, args, lease=None):
                if action == "state":
                    return orig_state
                return fake_request(action, args, lease=lease)
            rc = robot_cli.run_console(
                {"holder": "operator", "heartbeat": 0.05, "readonly": False, "json": False},
                input_fn=slow_input,
                output_fn=outputs.append,
                broker_request=req,
                env_lease="",
            )
        self.assertEqual(rc, 0)
        self.assertTrue(hb_seen)
        self.assertTrue(any("后台续租失败 (motion_blocked)" in line for line in outputs))


if __name__ == "__main__":
    unittest.main()
