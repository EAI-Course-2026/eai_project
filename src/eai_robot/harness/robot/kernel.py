"""One disposable Python process per task. Process isolation is not an OS sandbox."""
from dataclasses import asdict
import json
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
from threading import Lock

from eai_robot.harness.agents.contracts import ToolResult
from eai_robot.harness.model_io.contracts import ProviderError
from .robot import TOOL_PROFILES

MAX_PACKET = 256 * 1024


def _packet(value):
    data = json.dumps(value, allow_nan=False, ensure_ascii=False).encode() + b"\n"
    if len(data) > MAX_PACKET:
        raise ValueError("oversized packet")
    return data


def worker(fd, profile="rua"):
    from .harness import CellRunner
    from .robot import proxy_class_for_profile

    proxy_cls = proxy_class_for_profile(profile)
    with socket.socket(fileno=fd) as channel, channel.makefile("rb") as reader:
        def request(name, args):
            channel.sendall(_packet(["call", name, args]))
            return json.loads(reader.readline(MAX_PACKET))

        runner = CellRunner(proxy_cls(request))
        while line := reader.readline(MAX_PACKET):
            result = runner.run_cell(json.loads(line))
            channel.sendall(_packet(["result", asdict(result)]))


_BOOT = """import sys
sys.path.insert(0, sys.argv[1])
from eai_robot.harness.robot.kernel import worker
worker(int(sys.argv[2]), sys.argv[3])
"""


class Kernel:
    def __init__(self, profile: str = "rua"):
        if profile not in TOOL_PROFILES:
            raise ValueError(f"tool_profile must be one of {TOOL_PROFILES}")
        self.profile = profile
        self.lock = Lock()
        self.closed = False
        self.proc = self.channel = self.workspace = None

    def _open(self, context):
        with self.lock:
            context.check_active()
            if self.closed:
                raise ProviderError("worker_closed")
            if self.proc is None:
                root = Path(__file__).resolve().parents[4] / "local_artifacts" / "tmp" / "agent-harness"
                root.mkdir(parents=True, exist_ok=True)
                self.workspace = tempfile.TemporaryDirectory(prefix="cell-", dir=root, ignore_cleanup_errors=True)
                self.channel, peer = socket.socketpair()
                with peer:
                    self.proc = subprocess.Popen(
                        [sys.executable, "-I", "-B", "-c", _BOOT, str(Path(__file__).resolve().parents[3]),
                         str(peer.fileno()), self.profile],
                        env={"HOME": self.workspace.name, "TMPDIR": self.workspace.name,
                             "PATH": "/usr/bin:/bin", "OPENBLAS_NUM_THREADS": "1"},
                        cwd=self.workspace.name, pass_fds=(peer.fileno(),),
                        stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                self.channel.settimeout(0.1)
            return self.channel

    def run(self, code, context, dispatch):
        if len(code.encode()) > 32000:
            return ToolResult(False, "rejected", error_code="cell_too_large")
        channel = self._open(context)
        try:
            channel.sendall(_packet(code))
            pending = bytearray()
            while True:
                context.check_active()
                try:
                    chunk = channel.recv(65536)
                except socket.timeout:
                    continue
                if not chunk:
                    raise ProviderError("worker_exited")
                pending.extend(chunk)
                if len(pending) > MAX_PACKET:
                    raise ProviderError("worker_overflow")
                if not pending.endswith(b"\n"):
                    continue
                message = json.loads(pending)
                pending.clear()
                context.check_active()
                match message:
                    case ["result", dict() as data]:
                        return ToolResult(**data)
                    case ["call", str() as name, dict() as arguments]:
                        result = dispatch(name, arguments, context)
                        context.check_active()
                        channel.sendall(_packet(asdict(result)))
                    case _:
                        raise ProviderError("worker_protocol")
        except (OSError, TypeError, ValueError) as exc:
            raise ProviderError("worker_protocol") from exc

    def close(self):
        with self.lock:
            self.closed = True
            if self.channel:
                self.channel.close()
            if self.proc:
                if self.proc.poll() is None:
                    self.proc.kill()
                self.proc.wait()
            if self.workspace:
                self.workspace.cleanup()
