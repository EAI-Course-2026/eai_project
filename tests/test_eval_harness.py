"""Offline M0 tests: EpisodeRecorder, tool-profile ablations, Fast-RUA prompts, and MCP auto-lease."""
from __future__ import annotations

import json
import tempfile
from threading import Event
import unittest
from pathlib import Path

from eai_robot.calibration.workstation import load_workstation
from eai_robot.harness.model_io.contracts import ChatReply, ToolCall
from eai_robot.harness.robot.capabilities import RobotCapabilities
from eai_robot.harness.robot.demo import HarnessDemoProvider
from eai_robot.harness.robot.episode import create_harness_session
from eai_robot.harness.robot.prompts import build_layered_prompt
from eai_robot.harness.robot.recorder import EpisodeRecorder, summarize_ablation
from eai_robot.interfaces.cli.robot_tools import RobotTools


class _Scripted(HarnessDemoProvider):
    def __init__(self, *steps):
        super().__init__()
        self._steps = iter(steps)

    def complete(self, request, *, cancel):
        step = next(self._steps)
        if step is None:
            call = ToolCall(f"end{self.index}", "finish", {"status": "success", "summary": "done"})
        else:
            call = ToolCall(f"py{self.index}", "python", {"code": step})
        self.index += 1
        return ChatReply(request.request_id, request.session_id, request.generation,
                         tool_calls=(call,), finish_reason="tool_calls")


class PromptAndProfileTests(unittest.TestCase):
    def test_layered_prompts_keep_rules_world_checking_and_notes_identical_across_profiles(self):
        caps = RobotCapabilities(mode="dry_run", cameras=("top", "wrist"))
        notes = "Target is a 20 mm blue cube on the cutting mat."
        for embodiment in ("so101", "libero"):
            p_min = build_layered_prompt(caps, tool_profile="minimal", embodiment=embodiment, task_notes=notes)
            p_geo = build_layered_prompt(caps, tool_profile="geo", embodiment=embodiment, task_notes=notes)
            p_rua = build_layered_prompt(caps, tool_profile="rua", embodiment=embodiment, task_notes=notes)
            self.assertLessEqual(len(p_rua), 8192)
            self.assertIn(notes, p_min)
            self.assertIn(notes, p_rua)
            # Minimal prompt must not leak find/measure/goto/to_world
            self.assertNotIn("robo.find(", p_min)
            self.assertNotIn("robo.to_world(", p_min)
            self.assertNotIn("robo.goto(", p_min)
            self.assertIn("robo.step(", p_min)
            # Geo adds to_world/to_pixel but not find/goto
            self.assertIn("robo.to_world(", p_geo)
            self.assertNotIn("robo.find(", p_geo)
            # RUA exposes full set
            self.assertIn("robo.find(", p_rua)
            self.assertIn("robo.measure(", p_rua)
            self.assertIn("robo.goto(", p_rua)

    def test_minimal_profile_blocks_rua_methods_in_kernel_and_records_episode(self):
        with tempfile.TemporaryDirectory() as tmp:
            provider = _Scripted(
                'robo.look("top"); print(hasattr(robo, "find"), hasattr(robo, "goto"), hasattr(robo, "step"))',
                's = robo.step("x", 5); print(s.motion)',
                None,
            )
            recorder = EpisodeRecorder(
                tmp, suite="so101", task_id="blue_cube_pnp", init_state_id=0,
                tool_profile="minimal", model="deepseek-4.1-flash-1214",
            )
            session = create_harness_session(
                provider,
                frame_sources=provider.sources,
                tool_profile="minimal",
                embodiment="so101",
                recorder=recorder,
            )
            self.addCleanup(session.close)
            res = session.run_turn("put blue cube in white box")
            self.assertEqual(res.status, "completed")
            summary = recorder.finalize(status=res.status, success=False, summary=res.text)
            self.assertEqual(summary["tool_profile"], "minimal")
            self.assertEqual(summary["python_cells"], 2)
            self.assertEqual(summary["robot_calls"], 2)
            self.assertEqual(summary["motion_calls"], 1)
            self.assertTrue((Path(tmp) / recorder.episode_id / "trace.jsonl").is_file())
            self.assertTrue((Path(tmp) / recorder.episode_id / "summary.json").is_file())
            self.assertEqual(len(list((Path(tmp) / recorder.episode_id / "frames").glob("*.jpg"))), 1)


class AblationSummaryTests(unittest.TestCase):
    def test_paired_ablation_counts_and_delta(self):
        rows = [
            {"task_id": "t1", "init_state_id": 0, "tool_profile": "minimal", "success": False, "duration_s": 40.0, "model_requests": 8},
            {"task_id": "t1", "init_state_id": 0, "tool_profile": "rua", "success": True, "duration_s": 18.0, "model_requests": 4},
            {"task_id": "t1", "init_state_id": 1, "tool_profile": "minimal", "success": True, "duration_s": 30.0, "model_requests": 6},
            {"task_id": "t1", "init_state_id": 1, "tool_profile": "rua", "success": True, "duration_s": 15.0, "model_requests": 3},
            {"task_id": "t2", "init_state_id": 0, "tool_profile": "minimal", "success": False, "duration_s": 50.0, "model_requests": 10},
            {"task_id": "t2", "init_state_id": 0, "tool_profile": "rua", "success": False, "duration_s": 25.0, "model_requests": 5},
            {"task_id": "t3", "init_state_id": 0, "tool_profile": "rua", "success": True, "duration_s": 10.0, "model_requests": 2},
        ]
        report = summarize_ablation(rows)
        self.assertEqual(report["paired_episodes"], 3)
        self.assertEqual(report["unpaired_episodes"], 1)
        self.assertEqual(report["counts"], {
            "both_success": 1, "only_baseline": 0, "only_treatment": 1, "both_fail": 1,
        })
        self.assertAlmostEqual(report["delta_percentage_points"], 33.33, places=2)


class McpProfileAndAutoLeaseTests(unittest.TestCase):
    def test_minimal_profile_hides_and_rejects_rua_tools_and_auto_leases_with_heartbeat(self):
        calls = []
        heartbeat = Event()
        lease = {"run": "r1", "holder": "mcp-test", "lease_id": 7, "secret": "tok"}

        def fake_broker(action, args, lease=None):
            calls.append((action, args, lease))
            if action == "acquire":
                return {"ok": True, "lease": {"run": "r1", "holder": args["holder"], "lease_id": 7, "secret": "tok"}}
            if action == "heartbeat":
                heartbeat.set()
            if action in ("heartbeat", "release"):
                return {"ok": True}
            return {"ok": True, "state": {"motion": "reached"}}

        server = RobotTools(
            ["top"],
            workstation=load_workstation(),
            broker_request=fake_broker,
            profile="minimal",
            enable_motion=True,
            auto_lease=True,
            lease_holder="mcp-test",
            heartbeat_s=0.05,
        )
        try:
            server.handle({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {}})
            server.handle({"jsonrpc": "2.0", "method": "notifications/initialized"})
            names = {t["name"] for t in server.handle({"jsonrpc": "2.0", "id": 2, "method": "tools/list"})["result"]["tools"]}
            self.assertIn("robot_step", names)
            self.assertNotIn("robot_goto", names)
            self.assertNotIn("find_objects", names)
            self.assertNotIn("pixel_to_world", names)

            # Calling restricted tool returns JSON-RPC invalid params error
            bad = server.handle({
                "jsonrpc": "2.0", "id": 3, "method": "tools/call",
                "params": {"name": "robot_goto", "arguments": {"x": 200, "y": 0, "z": 100}},
            })
            self.assertIn("error", bad)

            # Calling allowed minimal motion tool uses auto-acquired lease
            ok = server.handle({
                "jsonrpc": "2.0", "id": 4, "method": "tools/call",
                "params": {"name": "robot_step", "arguments": {"axis": "x", "mm": 5}},
            })["result"]
            self.assertFalse(ok.get("isError", False))
            self.assertTrue(heartbeat.wait(5), "MCP lease worker did not send a heartbeat")
        finally:
            server.close()

        actions = [c[0] for c in calls]
        self.assertEqual(actions[0], "acquire")
        self.assertIn("step", actions)
        self.assertTrue(all(token == lease for action, _, token in calls if action in ("step", "heartbeat", "release")))
        self.assertEqual(actions[-1], "release")


if __name__ == "__main__":
    unittest.main()
