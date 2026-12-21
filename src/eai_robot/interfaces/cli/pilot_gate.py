"""One episode, one serial robot command gate. Only the host owns the lease."""

import json
import secrets
import shutil
import socketserver
import threading
import time
from contextlib import contextmanager
from pathlib import Path

from eai_robot.interfaces.cli.robot import _console_parser, dispatch

BASIC = {"state", "look", "step", "gripper", "pause"}
EXTRA = {
    "capabilities",
    "find",
    "segment",
    "things",
    "measure",
    "to-world",
    "to-pixel",
    "goto",
    "home",
}
MOTION = {"step", "gripper", "pause", "goto", "home"}
FLAGS = {
    "--open",
    "--close",
    "--ratio",
    "--opening-mm",
    "--camera",
    "--save-overlay",
    "--prompt",
    "--point",
    "--box",
    "--plane-height-mm",
    "--frame",
    "--pitch",
    "--roll",
    "--grasp-yaw",
    "--speed",
    "--dry-run",
}
CLIENT = """#!/usr/bin/env python
import json, os, socket, sys
with socket.socket(socket.AF_UNIX) as s:
    s.connect(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'gate.sock'))
    s.sendall(json.dumps([sys.argv[1:],os.getenv('RUA_LEASE')]).encode()+b'\\n')
    data = s.makefile().readline()
    print(data.strip())
    sys.exit(0 if data and json.loads(data).get('ok') else 1)
"""


def parse(profile, argv):
    allowed = BASIC | (EXTRA if profile == "rua" else set())
    if (
        not isinstance(argv, list)
        or not argv
        or not all(isinstance(x, str) for x in argv)
    ):
        raise ValueError("invalid command")
    if argv[0] not in allowed or any(
        x.startswith("--") and x.split("=")[0] not in FLAGS for x in argv
    ):
        raise ValueError("command not in profile")
    args = vars(_console_parser().parse_args(argv))
    name = args.pop("command")
    json.dumps(args, allow_nan=False)
    if args.get("camera", "top") != "top" or args.get("frame", "base_B") != "base_B":
        raise ValueError("top/base_B required")
    if name == "measure" and args["plane_height_mm"] not in (0, 20):
        raise ValueError("specify plane height 0 or 20")
    return name, args


class Gate:
    def __init__(self, folder, profile, lease, deadline, log, invoke=dispatch):
        self.folder, self.profile, self.lease = folder, profile, lease
        self.deadline, self.log, self.invoke = deadline, log, invoke
        self.token = json.dumps(
            {"episode": secrets.token_hex(16)}, separators=(",", ":")
        )
        self.closed = threading.Event()
        self.fault = None

    def stop(self, reason):
        self.fault = reason
        self.closed.set()

    def request(self, argv, token, work):
        name, args = parse(self.profile, argv)
        is_motion = name in MOTION and not (name == "goto" and args.get("dry_run"))
        if is_motion and token != self.token:
            raise ValueError("invalid episode authorization")
        if self.closed.is_set() or time.monotonic() >= self.deadline:
            raise ValueError("episode closed")
        self.log("command", argv=argv)
        reply = self.invoke(
            name,
            args,
            lease=self.lease if is_motion else None,
            things_path=self.folder / "things.json",
        )
        if not reply.get("ok") and (is_motion or name in {"look", "state"}):
            if reply.get("code") not in {
                "not_reached",
                "invalid_args",
                "unreachable",
                "out_of_range",
            }:
                self.stop(reply.get("code", "control_error"))
        for key in ("path", "overlay_path"):
            if reply.get(key):
                path = Path(reply[key])
                shutil.copyfile(path, self.folder / path.name)
                # Never follow a symlink supplied by the agent when writing a frame.
                target = work / (secrets.token_hex(12) + ".jpg")
                with target.open("xb") as dest:
                    dest.write(path.read_bytes())
                reply[key] = str(target)
        self.log("feedback", reply=reply)
        return reply


@contextmanager
def serve(gate, work):
    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            self.request.settimeout(3)
            try:
                argv, token = json.loads(self.rfile.readline(8192))
                reply = gate.request(argv, token, work)
            except (ValueError, TypeError, TimeoutError) as exc:
                reply = dict(ok=False, error=str(exc))
            except Exception as exc:
                gate.stop(type(exc).__name__)
                reply = dict(ok=False, error="dispatcher failure")
            try:
                self.wfile.write(json.dumps(reply, ensure_ascii=False).encode() + b"\n")
            except OSError:
                pass

    client = work / "robot"
    client.write_text(CLIENT)
    client.chmod(0o700)
    with socketserver.UnixStreamServer(str(work / "gate.sock"), Handler) as server:
        thread = threading.Thread(target=server.serve_forever, args=(0.1,), daemon=True)
        thread.start()
        try:
            yield
        finally:
            gate.closed.set()
            server.shutdown()
            thread.join()
