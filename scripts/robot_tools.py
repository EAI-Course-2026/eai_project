"""Local stdio MCP server for explicitly shared camera observations. No model or motor access."""
import argparse
import base64
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from eai_robot.applications.camera_broker import Observer, ROLES, Unavailable, status


class CameraTools:
    def __init__(self, roles, observer=None):
        self.roles = sorted(set(roles))
        self.observer = observer or Observer()
        self.phase = "new"

    def tools(self):
        return [
            {"name": "camera_status", "description": "Check broker heartbeat and shared camera statistics.",
             "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False}},
            {"name": "get_observation", "description": "Return a fresh oriented JPEG from one shared camera.",
             "inputSchema": {"type": "object", "properties": {
                 "camera": {"type": "string", "enum": self.roles}},
                 "required": ["camera"], "additionalProperties": False}},
        ]

    def call(self, params):
        name, args = params["name"], params.get("arguments", {})
        if not isinstance(args, dict):
            raise ValueError
        try:
            if name == "camera_status" and not args:
                state = status(self.observer.directory)
                info = {r: state["stats"][r] for r in self.roles}
                return {"content": [{"type": "text", "text": json.dumps(info)}]}
            if (name != "get_observation" or set(args) != {"camera"}
                    or args["camera"] not in self.roles):
                raise ValueError
            jpeg, meta = self.observer.read(args["camera"])
            data = {key: meta[key] for key in ("run", "role", "seq", "rotation", "width", "height", "captured_at")}
            data["age_ms"] = round(1000 * (time.monotonic() - meta["monotonic"]), 1)
            return {"content": [{"type": "text", "text": json.dumps(data)},
                                {"type": "image", "mimeType": "image/jpeg",
                                 "data": base64.b64encode(jpeg).decode("ascii")}]}
        except (Unavailable, OSError):
            return {"isError": True, "content": [{"type": "text", "text": "Camera observation unavailable"}]}

    def handle(self, message):
        response = {"jsonrpc": "2.0", "id": None}
        if not isinstance(message, dict) or message.get("jsonrpc") != "2.0" or not isinstance(message.get("method"), str):
            return dict(response, error={"code": -32600, "message": "Invalid request"})
        method = message["method"]
        if "id" not in message:
            if method == "notifications/initialized" and self.phase == "negotiated":
                self.phase = "ready"
            return None
        response["id"] = message["id"]
        params = message.get("params", {})
        if method == "initialize" and self.phase == "new":
            self.phase = "negotiated"
            result = {"protocolVersion": "2025-06-18", "capabilities": {"tools": {}},
                      "serverInfo": {"name": "eai-camera", "version": "0.1.0"}}
        elif method == "ping":
            result = {}
        elif self.phase != "ready":
            return dict(response, error={"code": -32600, "message": "Session not ready"})
        elif method == "tools/list":
            result = {"tools": self.tools()}
        elif method == "tools/call":
            try:
                result = self.call(params)
            except (KeyError, ValueError, TypeError):
                return dict(response, error={"code": -32602, "message": "Unknown tool or invalid arguments"})
        else:
            return dict(response, error={"code": -32601, "message": "Method not found"})
        return dict(response, result=result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--view", action="append", choices=ROLES, required=True,
                        help="Camera that the MCP client may read. Repeat for both.")
    server = CameraTools(parser.parse_args().view)
    for line in sys.stdin:
        try:
            reply = server.handle(json.loads(line))
        except json.JSONDecodeError:
            reply = {"jsonrpc": "2.0", "id": None, "error": {"code": -32700, "message": "Parse error"}}
        if reply is not None:
            print(json.dumps(reply, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
