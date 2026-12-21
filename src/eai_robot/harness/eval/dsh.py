"""Official DeepSeek Harness (dsh) headless engine, confined by one Seatbelt layer.

macOS refuses nested ``sandbox_apply``, so dsh runs with its own file policy set to
``danger-full-access`` while this module wraps the whole Node process in a deny-default
profile: reads limited to system paths, Node, the dsh package, the Python runtime and
the episode directory; writes only in the episode directory; network only to the
private model relay and the episode command gate. The real API key stays in the relay.
"""

import hashlib
import json
import os
import queue
import secrets
import signal
import subprocess
import threading
import time
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import httpx

from .deepseek_api import MODEL, api_key, sandbox

ROOT = Path(__file__).resolve().parents[4]
MODULES = ROOT / "local/dsh-pilot/node_modules"
CLI = MODULES / "@deepseek-ai/dsh/lib/bin.js"
PATCH = ROOT / "configs/eval/dsh-minimal.yml"
UPSTREAM = "https://api.deepseek.com/anthropic/v1/messages"
TOOLS = ["bash", "read_image"]
REQUEST_LIMIT = 300


def node_path():
    path = os.getenv("RUA_NODE") or subprocess.check_output(
        ["node", "-p", "process.execPath"], text=True
    ).strip()
    return Path(path).resolve()


def runtime():
    """Versions and digests recorded with every dsh episode."""
    if not CLI.exists():
        raise RuntimeError("install local dsh first (see docs/deepseek_pilot.md)")
    node = node_path()
    version = subprocess.check_output([str(node), "--version"], text=True).strip()
    package = json.loads((MODULES / "@deepseek-ai/dsh/package.json").read_text())
    return dict(
        node=str(node),
        node_version=version,
        dsh_version=package["version"],
        dsh_engines=package.get("engines", {}).get("node"),
        patch_sha256=hashlib.sha256(PATCH.read_bytes()).hexdigest(),
    )


def nesting_available():
    """sandbox-exec cannot run inside another Seatbelt sandbox."""
    try:
        probe = subprocess.run(
            ["/usr/bin/sandbox-exec", "-p", "(version 1)(allow default)", "/usr/bin/true"],
            capture_output=True,
            timeout=5,
        )
    except (OSError, subprocess.TimeoutExpired):
        return False
    return probe.returncode == 0


def _sse_meta(record, line):
    if not line.startswith("data:"):
        return
    try:
        event = json.loads(line[5:])
    except ValueError:
        return
    if event.get("type") == "message_start":
        message = event.get("message", {})
        record.update(model=message.get("model"), request_id=message.get("id"))
        record["usage"] = dict(message.get("usage") or {})
    elif event.get("type") == "message_delta":
        record.setdefault("usage", {}).update(event.get("usage") or {})
        record["stop_reason"] = (event.get("delta") or {}).get("stop_reason")


@contextmanager
def relay(deadline, stop, records, *, upstream=UPSTREAM, key=None, limit=REQUEST_LIMIT):
    """Private Messages relay: one model, two tools, bounded request count."""
    key = key or api_key()
    token = secrets.token_hex(24)
    lock = threading.Lock()
    count = [0]

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *_):
            pass

        def reject(self, code, reason):
            records.put(dict(n=None, rejected=reason))
            self.send_error(code)

        def do_GET(self):
            self.reject(404, "GET " + self.path.split("?")[0][-40:])

        def do_POST(self):
            self.connection.settimeout(30)
            if self.path.split("?")[0] != f"/{token}/v1/messages":
                return self.reject(403, "path")
            if stop.is_set() or time.monotonic() >= deadline:
                return self.reject(403, "closed")
            size = int(self.headers.get("Content-Length", 0))
            if not 0 < size <= 32_000_000:
                return self.reject(413, "size")
            data = self.rfile.read(size)
            try:
                body = json.loads(data)
                tools = sorted(t["name"] for t in body.get("tools", []))
            except (ValueError, KeyError, TypeError):
                return self.reject(400, "body")
            if body.get("model") != MODEL or tools != TOOLS:
                return self.reject(400, f"model/tools {body.get('model')} {tools}")
            with lock:
                if count[0] >= limit:
                    return self.reject(429, "request limit")
                count[0] += 1
                n = count[0]
            record = dict(
                n=n,
                requested_model=body.get("model"),
                thinking=body.get("thinking"),
                max_tokens=body.get("max_tokens"),
                messages=len(body.get("messages", [])),
            )
            started = time.monotonic()
            headers = {
                "x-api-key": key,
                "anthropic-version": self.headers.get("anthropic-version", "2023-06-01"),
                "content-type": "application/json",
            }
            try:
                with httpx.stream(
                    "POST",
                    upstream,
                    headers=headers,
                    content=data,
                    timeout=httpx.Timeout(max(1, deadline - time.monotonic()), connect=10),
                    trust_env=False,
                ) as response:
                    record["status"] = response.status_code
                    self.send_response(response.status_code)
                    self.send_header(
                        "Content-Type", response.headers.get("content-type", "text/plain")
                    )
                    self.send_header("Connection", "close")
                    self.end_headers()
                    self.close_connection = True
                    pending = ""
                    for chunk in response.iter_text():
                        if stop.is_set():
                            record["cancelled"] = True
                            break
                        self.wfile.write(chunk.encode())
                        self.wfile.flush()
                        pending += chunk
                        *lines, pending = pending.split("\n")
                        for line in lines:
                            _sse_meta(record, line.strip())
                    _sse_meta(record, pending.strip())
            except (OSError, httpx.HTTPError) as exc:
                record["error"] = type(exc).__name__
                self.close_connection = True
            record["elapsed_s"] = round(time.monotonic() - started, 3)
            records.put(record)

    with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server:
        server.daemon_threads = True
        thread = threading.Thread(target=server.serve_forever, args=(0.1,), daemon=True)
        thread.start()
        try:
            yield server.server_port, token
        finally:
            server.shutdown()
            thread.join()


def confine(work, node, port):
    """One deny-default Seatbelt profile for dsh and every shell it starts."""
    policy, env = sandbox(work, [node.parent.parent, MODULES, PATCH])
    # dsh file tools open each ancestor directory while resolving a path; this lists
    # names in those directories but grants no read access to their files.
    ancestors = " ".join(json.dumps(str(p)) for p in Path(work).resolve().parents)
    policy += f"""
    (allow file-read-data (literal {ancestors}))
    (allow network-outbound (remote ip "localhost:{port}"))
    (allow mach-lookup (global-name "com.apple.system.opendirectoryd.libinfo"))
    (allow ipc-posix-shm-read-data ipc-posix-shm-write-data ipc-posix-shm-write-create)
    (allow file-read* file-write* (literal "/dev/tty") (regex #"^/dev/ttys[0-9]+$") (literal "/dev/ptmx"))"""
    return policy, env


def _reader(stream, sink, tail=None):
    for line in stream:
        if tail is not None:
            tail.append(line[-500:])
            del tail[:-40]
        else:
            sink.put(line)
    if tail is None:
        sink.put(None)


def run_dsh(work, prompt, deadline, log, *, stop=None, upstream=UPSTREAM, key=None,
            limit=REQUEST_LIMIT):
    """run(work, task, deadline, log) contract. One fresh dsh process per call.

    Events: ``completion`` per step_end with official usage, ``tool_call`` and
    ``tool_result`` per tool event, ``model_request`` per relayed HTTP request.
    Reasoning text and credentials are never logged.
    """
    stop = stop or threading.Event()
    work = Path(work).resolve()
    node = node_path()
    info = runtime()
    home = work / ".dsh"
    tmp = work / ".tmp"
    home.mkdir(exist_ok=True)
    tmp.mkdir(exist_ok=True)
    records = queue.Queue()
    with relay(deadline, stop, records, upstream=upstream, key=key, limit=limit) as (
        port,
        token,
    ):
        policy, env = confine(work, node, port)
        env.update(
            DSH_HOME=str(home),
            TMPDIR=str(tmp),
            DEEPSEEK_API_KEY="local-only",
            DEEPSEEK_BASE_URL=f"http://127.0.0.1:{port}/{token}",
            PATH=f"{env['PATH']}:{node.parent}",
            NO_COLOR="1",
        )
        argv = [
            "/usr/bin/sandbox-exec",
            "-p",
            policy,
            str(node),
            str(CLI),
            "--profile",
            "headless",
            "--patch",
            str(PATCH),
            "--permission-mode",
            "danger-full-access",
            "--approval-policy",
            "never",
            "--json",
            prompt,
        ]
        log("engine", engine="dsh", **info, permission="outer-seatbelt+danger-full-access")
        lines = queue.Queue()
        tail = []
        proc = subprocess.Popen(
            argv,
            cwd=work,
            env=env,
            start_new_session=True,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        readers = [
            threading.Thread(target=_reader, args=(proc.stdout, lines), daemon=True),
            threading.Thread(target=_reader, args=(proc.stderr, None, tail), daemon=True),
        ]
        for t in readers:
            t.start()
        final = None
        steps = 0
        missing_usage = 0
        step_started = time.monotonic()
        tools = {}
        try:
            eof = False
            while not eof:
                while True:
                    try:
                        record = records.get_nowait()
                    except queue.Empty:
                        break
                    log("model_request", **record)
                if stop.is_set():
                    raise TimeoutError("gate closed")
                if time.monotonic() >= deadline:
                    raise TimeoutError("deadline")
                try:
                    line = lines.get(timeout=0.1)
                except queue.Empty:
                    continue
                if line is None:
                    eof = True
                    break
                try:
                    event = json.loads(line)
                except ValueError:
                    log("dsh_output", text=line[:300])
                    continue
                kind = event.get("type")
                if kind == "status" and event.get("phase") == "step_start":
                    step_started = time.monotonic()
                elif kind == "status" and event.get("phase") == "step_end":
                    steps += 1
                    usage = event.get("usage")
                    if not usage or type(usage.get("totalTokens")) is not int:
                        missing_usage += 1
                        log("completion", model=MODEL, usage=None, step=event.get("step"))
                    else:
                        log(
                            "completion",
                            model=MODEL,
                            usage=usage,
                            step=event.get("step"),
                            elapsed_s=round(time.monotonic() - step_started, 3),
                        )
                elif kind == "status" and event.get("phase") == "turn_end":
                    log("turn_end", reason=event.get("reason"))
                elif kind == "tool_call":
                    tools[event.get("callId")] = event.get("tool")
                    log("tool_call", name=event.get("tool"), input=event.get("input"))
                elif kind == "tool_result":
                    log(
                        "tool_result",
                        name=tools.get(event.get("callId")),
                        status=event.get("status"),
                        result=str(event.get("result", ""))[:2000],
                        error=event.get("error"),
                    )
                elif kind == "text":
                    log("assistant_text", text=event.get("text", "")[:2000])
                elif kind == "final":
                    final = event
            proc.wait(timeout=max(0.1, min(10, deadline - time.monotonic())))
        finally:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            proc.wait()
            for t in readers:
                t.join(2)
            for stream in (proc.stdout, proc.stderr):
                if stream is not None:
                    stream.close()
            while True:
                try:
                    log("model_request", **records.get_nowait())
                except queue.Empty:
                    break
                except TimeoutError:
                    break
    log(
        "dsh_exit",
        code=proc.returncode,
        steps=steps,
        missing_usage=missing_usage,
        stderr_tail="".join(tail)[-2000:],
    )
    reason = (final or {}).get("reason") or {}
    if proc.returncode or final is None or reason.get("kind") != "completed":
        raise RuntimeError(
            f"dsh ended: exit={proc.returncode} reason={reason.get('kind')} "
            f"stderr={''.join(tail)[-300:]!r}"
        )
    return final["text"]
