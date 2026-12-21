"""Offline episode integration with child Python kernel, unified RobotProxy, and PerceptionService."""
import json
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from eai_robot.harness.model_io.contracts import ChatReply, ToolCall
from eai_robot.harness.model_io.providers import ChatCompletionsProvider, ProviderConfig
from eai_robot.harness.model_io.responses import ResponsesProvider
from eai_robot.harness.robot.capabilities import RobotCapabilities
from eai_robot.harness.robot.demo import HarnessDemoProvider
from eai_robot.harness.robot.episode import create_harness_session
from eai_robot.harness.robot.harness import EmbodimentCard, api_reference
from eai_robot.harness.robot.robot import Robot


class Script(HarnessDemoProvider):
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
        state = {"output": [{"type": "function", "call_id": c.id, "name": c.name,
                              "arguments": json.dumps(c.arguments)} for c in calls]}
        return ChatReply(request.request_id, request.session_id, request.generation, tool_calls=tuple(calls),
                         finish_reason="tool_calls", provider_state=state)


def results(request):
    return [json.loads(m["content"])["data"] for m in request.messages if m["role"] == "tool"]


class EpisodeTests(unittest.TestCase):
    def session(self, provider, **options):
        self.events = []
        session = create_harness_session(provider, emit=self.events.append, **options)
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
        self.assertIn("robo.find(", reference)
        self.assertIn("robo.measure(", reference)
        self.assertIn("robo.goto(", reference)

    def test_embodiment_card_is_rendered_from_the_capability_profile(self):
        card = EmbodimentCard(
            mode="broker_motion", physical_execution=True, evidence="fixture only",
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

    def test_tabletop_perception_and_dry_run_motion_replay(self):
        provider = HarnessDemoProvider()
        session = self.session(provider, frame_sources=provider.sources)
        outcome = session.run_turn("find blue cube and rehearse goto")
        self.assertEqual(outcome.status, "completed")
        self.assertEqual(provider.index, 4)
        self.assertIn("离线回放完成", outcome.text)

    def test_readonly_mode_rejects_motion_calls(self):
        provider = Script(
            "try:\n    robo.goto(200, 0, 100)\nexcept Exception as e:\n    print(e.code)",
            None,
        )
        caps = RobotCapabilities(mode="readonly", physical_execution=False, allow_motion=False, cameras=("top",))
        from eai_robot.harness.robot.episode import DryRunRobot
        session = self.session(provider, robot=DryRunRobot(frame_sources=provider.sources), capabilities=caps)
        self.assertEqual(session.run_turn("try goto").status, "completed")
        self.assertIn("motion_not_authorized", results(provider.requests[1])[-1]["stdout"])

    def test_things_and_stop_abort_turn(self):
        provider = Script(
            'cubes = robo.find("blue cube"); print(len(robo.things), cubes[0].object_id in robo.things)',
            'robo.stop(); print("unreachable")',
        )
        session = self.session(provider, frame_sources=provider.sources)
        outcome = session.run_turn("find then stop")
        self.assertEqual(outcome.status, "cancelled")
        self.assertIn("1 True", results(provider.requests[1])[-1]["stdout"])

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
            body = client._request_kwargs(second)
            self.assertIn(kind, json.dumps(body[key]))


if __name__ == "__main__":
    unittest.main()
