"""Offline episode integration with actual child processes and scripted providers."""
import json
from pathlib import Path
import sys
from threading import Event, Thread
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from eai_robot.harness.robot.capabilities import RobotCapabilities
from eai_robot.harness.robot.demo import DemoProvider, HarnessDemoProvider
from eai_robot.harness.robot.episode import Snapshot, create_harness_session
from eai_robot.harness.robot.skills import DryRunSkills
from eai_robot.harness.model_io.contracts import ChatReply, ToolCall
from eai_robot.harness.model_io.providers import ChatCompletionsProvider, ProviderConfig
from eai_robot.harness.model_io.responses import ResponsesProvider


from eai_robot.harness.robot.harness import EmbodimentCard, api_reference
from eai_robot.harness.robot.robot import Robot


class Script(DemoProvider):
    def __init__(self, *steps):
        super().__init__()
        self.steps = iter(steps)
        self.requests = []

    def complete(self, request, *, cancel):
        self.requests.append(request)
        step = next(self.steps)
        calls = []
        for code in step if isinstance(step, tuple) else [step]:
            if code is None:
                calls.append(ToolCall(f"end{self.index}", "finish", {"status": "success", "summary": "OK"}))
            else:
                calls.append(ToolCall(f"run{self.index}", "python", {"code": code}))
            self.index += 1
        state = {"output": [{"type": "function_call", "call_id": c.id, "name": c.name,
                              "arguments": json.dumps(c.arguments)} for c in calls]}
        return ChatReply(request.request_id, request.session_id, request.generation, tool_calls=tuple(calls),
                         finish_reason="tool_calls", provider_state=state)


def results(request):
    return [json.loads(m["content"])["data"] for m in request.messages if m["role"] == "tool"]


class EpisodeTests(unittest.TestCase):
    def session(self, provider, **options):
        self.skills = DryRunSkills({"stand": [0.5] * 6})
        self.events = []
        session = create_harness_session(provider, self.skills, capabilities=RobotCapabilities(),
                                         emit=self.events.append, **options)
        self.addCleanup(session.close)
        return session

    def test_api_reference_is_rendered_from_the_live_class(self):
        class CustomRobot(Robot):
            """A test embodiment."""

            def extra(self, count: int) -> str:
                """额外操作。

                count: 次数。
                """
                return str(count)

        reference = api_reference(CustomRobot)
        self.assertIn("class Robot\n    A test embodiment.", reference)
        self.assertIn("robo.extra(count: int) -> str\n    额外操作。", reference)
        self.assertIn("    count: 次数。", reference)
        self.assertNotIn("robo._call", reference)

    def test_embodiment_card_is_rendered_from_the_capability_profile(self):
        card = EmbodimentCard(
            mode="aruco_center_hardware", physical_execution=True, evidence="fixture only",
            physical_limits=(("payload_kg", None),),
            max_rounds=4, max_calls=8, timeout_s=30.0)
        rendered = card.render()
        self.assertIn("- robot: SO-101 机械臂", rendered)
        self.assertIn("- physical_limits: payload_kg=None", rendered)
        self.assertIn("- budgets: max_rounds=4 · max_calls=8 · timeout_s=30", rendered)

    def test_cells_share_one_notebook_and_block_private_state(self):
        provider = Script("x = 41", "print(x + 1)", "robo.__dict__", None)
        session = self.session(provider, max_rounds=5, max_calls=7, timeout_s=12.5)
        self.assertIn("max_rounds=5 · max_calls=7 · timeout_s=12.5", session.system_prompt)
        self.assertEqual(session.run_turn("run").status, "completed")
        self.assertIn("42", results(provider.requests[2])[-1]["stdout"])
        self.assertTrue(results(provider.requests[3])[-1]["exception"])

    def test_tracking_replay(self):
        provider = HarnessDemoProvider()
        session = self.session(provider, frame_sources=provider.sources)
        self.assertEqual(session.run_turn("track").status, "completed")
        self.assertEqual(provider.index, 4)
        task, = self.skills.tasks.values()
        self.assertEqual(task["state"], "cancelled")
        self.assertFalse(task["hardware_sent"])

    def test_visual_order_pruning_and_provider_shapes(self):
        provider = Script(('x=41; robo.look("top")', 'robo.look("wrist")'),
                          'robo.look("top"); x+1', None)
        session = self.session(provider, frame_sources=HarnessDemoProvider().sources)
        self.assertEqual(session.run_turn("look").status, "completed")
        first, second, last = provider.requests
        self.assertIn("robo.look", first.messages[0]["content"])
        self.assertEqual([m["role"] for m in second.messages[-4:]], ["assistant", "tool", "tool", "user"])
        self.assertEqual(results(last)[-1]["value"], "42")
        self.assertNotIn("base64", str(results(last)) + str(self.events))
        self.assertEqual(str(second.messages).count("base64,"), 2)
        self.assertEqual(str(last.messages).count("base64,"), 2)
        self.assertIn("旧图已移除", str(last.messages))
        config = ProviderConfig(base_url="http://127.0.0.1:1/v1", model="fixture", execution="local_process")
        for adapter, key, kind in [(ChatCompletionsProvider, "messages", "image_url"),
                                   (ResponsesProvider, "input", "input_image")]:
            client = adapter(config)
            self.addCleanup(client.close)
            body = client._request_kwargs(last)
            self.assertEqual(body[key][-1]["content"][-1]["type"], kind)

    def test_two_tasks_do_not_share_globals_or_finish(self):
        provider = Script("x=7", None, "x", None)
        session = self.session(provider)
        for _ in range(2):
            self.assertEqual(session.run_turn("run").status, "completed")
        self.assertNotIn("robo.look", session.system_prompt)
        self.assertIn("NameError", results(provider.requests[-1])[0]["exception"])
        self.assertEqual(len(provider.requests[2].messages), 2)

    def test_stale_missing_unsupported(self):
        provider = Script('robo.look("top")', 'robo.look("wrist")', 'robo.look("other")', None)
        session = self.session(provider, frame_sources={
            "top": lambda: Snapshot(b"", time.monotonic()-5, 1, 1), "wrist": lambda: None})
        self.assertEqual(session.run_turn("test").status, "completed")
        for result, code in zip(results(provider.requests[-1]),
                                ["stale_frame", "no_frame", "camera_unavailable"], strict=True):
            self.assertIn(code, result["exception"])
        self.assertNotIn("base64,", str(provider.requests))

    def test_mixed_finish_never_dispatches(self):
        provider = Script(('robo.detect("ArUco marker")', None))
        self.assertEqual(self.session(provider).run_turn("test").error_code, "finish_must_be_alone")
        self.assertFalse(self.skills._objects)

    def test_host_rejects_unknown_and_malformed_calls(self):
        provider = Script('robo._request("move", {})', 'robo.start_tracking(123)', None)
        self.assertEqual(self.session(provider).run_turn("test").status, "completed")
        first, second = results(provider.requests[-1])
        self.assertIn("unknown_method", first["value"])
        self.assertIn("invalid_arguments", second["exception"])
        self.assertFalse(self.skills.tasks)

    def test_call_budget_inside_one_cell(self):
        provider = Script("for i in range(10): robo.state()")
        session = self.session(provider, max_calls=3)
        self.assertEqual(session.run_turn("run").error_code, "robot_call_budget")

    def test_timeout_and_reuse(self):
        provider = Script("while True: pass", None)
        session = self.session(provider, timeout_s=1.5)
        started = time.monotonic()
        self.assertEqual(session.run_turn("loop").error_code, "tool_timeout")
        self.assertLess(time.monotonic()-started, 5)
        self.assertTrue(session.wait_for_idle())
        self.assertEqual(session.run_turn("next").status, "completed")

    def test_cancel_during_cell(self):
        observed = Event()
        def snapshot():
            observed.set()
            return None
        session = self.session(Script('try: robo.look("top")\nexcept Exception: pass\nwhile True: pass'),
                               frame_sources={"top": snapshot}, timeout_s=6)
        outcome = []
        thread = Thread(target=lambda: outcome.append(session.run_turn("test")))
        thread.start()
        self.assertTrue(observed.wait(4))
        session.cancel()
        thread.join(2)
        self.assertFalse(thread.is_alive())
        self.assertEqual(outcome[0].status, "cancelled")
        self.assertTrue(session.wait_for_idle())

    def test_local_stop_aborts_cell(self):
        provider = Script('robo.stop_motion(); robo.detect("ArUco marker")')
        self.assertEqual(self.session(provider).run_turn("test").status, "cancelled")
        self.assertFalse(self.skills._objects)

    def test_shared_preview_files(self):
        import struct
        import tempfile
        from eai_robot.harness.robot.episode import shared_source
        root = Path(__file__).resolve().parents[1] / "local_artifacts/tmp/agent-harness"
        root.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=root) as tmp:
            path = Path(tmp) / "camera.bin"
            jpeg = HarnessDemoProvider().sources["top"]().jpeg
            def publish():
                for _ in range(50):
                    temp = path.with_suffix(".new")
                    temp.write_bytes(struct.pack("!d", time.monotonic()) + jpeg)
                    temp.replace(path)
                    time.sleep(.01)
            writer = Thread(target=publish)
            writer.start()
            try:
                frame = shared_source(path)()
                self.assertEqual((frame.width, frame.height), (320, 240))
            finally:
                writer.join()

    def test_bounded_output_and_errors(self):
        provider = Script('print("x"*50000)', 'import os', 'robo.state()', None)
        session = self.session(provider)
        self.assertEqual(session.run_turn("test").status, "completed")
        first, second, third = results(provider.requests[-1])
        self.assertLess(len(first["stdout"]), 8100)
        self.assertIn("ImportError", second["exception"])
        self.assertIn("dry_run", third["value"])
