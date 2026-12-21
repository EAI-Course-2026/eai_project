"""Provider/tool integration over real loopback HTTP and converged agent CLI checks."""
from contextlib import contextmanager, redirect_stdout
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
from pathlib import Path
import sys
from threading import Event, Thread
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from eai_robot.harness.agents.contracts import ToolContext, ToolResult
from eai_robot.harness.agents.loop import AgentSession
from eai_robot.harness.agents.tools import Tool, ToolRegistry
from eai_robot.harness.model_io.contracts import ChatRequest, ToolCall
from eai_robot.harness.robot.capabilities import RobotCapabilities
from eai_robot.harness.robot.demo import HarnessDemoProvider
from eai_robot.harness.robot.session import is_stop, run_stdin
from eai_robot.interfaces.cli.agent import cli as agent_cli


def answer(text="done", calls=(), reason=None):
    return {
        "id": "fixture", "object": "chat.completion", "created": 0, "model": "fixture",
        "choices": [{
            "index": 0,
            "message": {
                "role": "assistant", "content": text,
                "tool_calls": [{
                    "id": c.id, "type": "function",
                    "function": {"name": c.name, "arguments": json.dumps(c.arguments)},
                } for c in calls],
            },
            "finish_reason": reason or ("tool_calls" if calls else "stop"),
        }],
    }


@contextmanager
def service(responder):
    requests = []
    headers = []

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_POST(self):
            data = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            requests.append(data)
            headers.append(dict(self.headers))
            status, body = responder(data)
            raw = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(status)
            self.send_header("Content-Length", str(len(raw)))
            if status == 302:
                self.send_header("Location", "https://example.invalid/never-follow")
            self.end_headers()
            try:
                self.wfile.write(raw)
            except (BrokenPipeError, ConnectionAbortedError, ConnectionResetError):
                pass

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    server.daemon_threads = True
    thread = Thread(target=server.serve_forever, kwargs={"poll_interval": .01}, daemon=True)
    thread.start()
    try:
        yield f"http://127.0.0.1:{server.server_port}/v1/chat/completions", requests, headers
    finally:
        server.shutdown()
        server.server_close()
        thread.join(2)


def tool_context():
    return ToolContext("test", 0, time.monotonic() + 5, Event(), lambda: True, lambda _: None)


def request(timeout=10):
    return ChatRequest("r", "s", 0, ({"role": "user", "content": "test"},), (), timeout)


class AgentTests(unittest.TestCase):
    def test_capabilities_validate_mode_boundaries(self):
        cap = RobotCapabilities()
        self.assertEqual(cap.mode, "dry_run")
        self.assertFalse(cap.physical_execution)
        self.assertTrue(all(v is None for v in cap.describe()["physical_limits"].values()))
        with self.assertRaises(ValueError):
            RobotCapabilities(mode="dry_run", physical_execution=True)
        with self.assertRaises(ValueError):
            RobotCapabilities(mode="readonly", allow_motion=True)
        with self.assertRaises(ValueError):
            RobotCapabilities(mode="broker_motion", physical_execution=False, allow_motion=True)

    def test_local_stop_utterances_do_not_steal_compound_tasks(self):
        self.assertTrue(is_stop("停止"))
        self.assertTrue(is_stop("STOP"))
        self.assertFalse(is_stop("把蓝块放进白盒然后停止"))

    def test_cli_list_tools_and_offline_demo(self):
        out = io.StringIO()
        with redirect_stdout(out):
            rc = agent_cli.main(["--list-tools"])
        self.assertEqual(rc, 0)
        payload = json.loads(out.getvalue())
        self.assertEqual([t["function"]["name"] for t in payload["tools"]], ["python", "finish"])

        demo_out = io.StringIO()
        with redirect_stdout(demo_out):
            rc = agent_cli.main(["--demo"])
        self.assertEqual(rc, 0)
        lines = [json.loads(line) for line in demo_out.getvalue().splitlines() if line.strip()]
        completed = [line for line in lines if line.get("status") == "completed"]
        self.assertTrue(completed)
        self.assertIn("离线回放完成", completed[-1]["text"])

    def test_run_stdin_supports_immediate_stop(self):
        provider = HarnessDemoProvider()
        tools = ToolRegistry([Tool(
            {"type": "function", "function": {"name": "noop", "description": "noop",
             "parameters": {"type": "object", "properties": {}, "required": [], "additionalProperties": False}}},
            lambda args, ctx: ToolResult(True, "completed"),
        )])
        session = AgentSession(provider, tools)
        self.addCleanup(session.close)
        emitted = []
        rc = run_stdin(io.StringIO("停止\n"), session, emitted.append)
        self.assertEqual(rc, 0)
        self.assertEqual(emitted[0]["status"], "cancelled")


if __name__ == "__main__":
    unittest.main()
