"""DeepSeek Flash, with two tools: sandboxed shell and image reading."""

import json
import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import httpx

MODEL = "deepseek-flash"
ENDPOINT = "https://api.deepseek.com/chat/completions"


def api_key():
    if key := os.getenv("DEEPSEEK_API_KEY"):
        return key
    import yaml

    path = Path.home() / ".dsh/.credentials.yaml"
    try:
        return yaml.safe_load(path.read_text())["refs"]["DEEPSEEK_API_KEY"]
    except (OSError, KeyError, TypeError, yaml.YAMLError):
        raise RuntimeError(
            "Set DEEPSEEK_API_KEY or configure the official dsh credential"
        ) from None


def tool(name, field, description):
    return {
        "type": "function",
        "function": {
            "name": name,
            "description": description,
            "parameters": {
                "type": "object",
                "properties": {field: {"type": "string"}},
                "required": [field],
                "additionalProperties": False,
            },
        },
    }


TOOLS = [
    tool(
        "shell",
        "command",
        "Run shell in episode directory. Python and OpenCV available. Files persist.",
    ),
    tool("read_image", "path", "View a workspace JPEG or PNG."),
]


def sandbox(work, extra=()):
    # The model cannot access the controller, credentials or network. Only the
    # per-episode UNIX socket connects the tool process to the robot dispatcher.
    work = work.resolve()
    paths = [
        "/usr",
        "/bin",
        "/System",
        "/Library/Apple",
        "/private/var/db/dyld",
        "/private/preboot",
        "/private/var/db/OSAnalytics",
        "/private/var/run",
        sys.base_prefix,
        str(Path(sys.executable).resolve().parents[1]),
        sys.prefix,
        str(work),
        *map(str, extra),
    ]
    reads = " ".join(f"(subpath {json.dumps(p)})" for p in paths)
    policy = f"""(version 1)(deny default)
    (allow process-exec process-fork sysctl-read file-map-executable)
    (allow file-read-metadata) (allow mach-lookup (global-name "com.apple.system.logger")) (allow file-read* (literal "/"))
    (allow file-read* {reads} (literal "/dev/null" "/dev/urandom" "/dev/random" "/dev/zero"))
    (allow file-write* (subpath {json.dumps(str(work))}) (literal "/dev/null"))
    (allow network-outbound (remote unix-socket (path {json.dumps(str(work / "gate.sock"))})))"""
    env = dict(
        HOME=str(work),
        TMPDIR=str(work),
        LANG="en_US.UTF-8",
        PATH=f"{sys.prefix}/bin:/usr/bin:/bin",
        PYTHONNOUSERSITE="1",
        PYTHONDONTWRITEBYTECODE="1",
    )
    return policy, env


def shell(work, command, deadline, limit=32000):
    if time.monotonic() >= deadline:
        raise TimeoutError
    policy, env = sandbox(work)
    with tempfile.TemporaryFile() as out:
        proc = subprocess.Popen(
            ["/usr/bin/sandbox-exec", "-p", policy, "/bin/sh", "-c", command],
            env=env,
            cwd=work,
            stdin=subprocess.DEVNULL,
            stdout=out,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            proc.wait(timeout=max(0, deadline - time.monotonic()))
        finally:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            proc.wait()
        out.seek(0)
        return proc.returncode, out.read(limit).decode(errors="replace")


def image_url(work, path, deadline):
    # Resolve inside sandbox to avoid symlinks or stale subprocesses reading host files.
    import shlex

    code, encoded = shell(work, "base64 -i " + shlex.quote(path), deadline, 4000000)
    if code:
        raise ValueError("image unavailable")
    mime = "png" if encoded.startswith("iVBOR") else "jpeg"
    if mime == "jpeg" and not encoded.startswith("/9j/"):
        raise ValueError("expected PNG or JPEG")
    return f"data:image/{mime};base64,{encoded.strip()}"


def run_api(work, prompt, deadline, log, *, exchange=None):
    messages = [
        {
            "role": "system",
            "content": "可自主编程、处理图像。机器人访问仅限任务所列 ./robot 命令。每次 shell 独立，文件保留。",
        },
        {"role": "user", "content": prompt},
    ]
    if exchange is None:
        key = api_key()

        def exchange(body, timeout):
            response = httpx.post(
                ENDPOINT,
                headers={"Authorization": "Bearer " + key},
                json=body,
                timeout=timeout,
                trust_env=False,
            )
            response.raise_for_status()
            return response.json()

    while (remaining := deadline - time.monotonic()) > 0:
        before = time.monotonic()
        data = exchange(
            dict(
                model=MODEL,
                messages=messages,
                tools=TOOLS,
                thinking={"type": "disabled"},
                max_tokens=4096,
            ),
            remaining,
        )
        usage = data["usage"]
        if data["model"] != MODEL or not all(
            type(usage.get(k)) is int
            for k in ("prompt_tokens", "completion_tokens", "total_tokens")
        ):
            raise RuntimeError("unexpected model or missing usage")
        log(
            "completion",
            elapsed_s=round(time.monotonic() - before, 3),
            model=data["model"],
            usage=usage,
            request_id=data.get("id"),
        )
        choice = data["choices"][0]
        message = choice["message"]
        if time.monotonic() >= deadline:
            break
        if not message.get("tool_calls"):
            if choice["finish_reason"] != "stop":
                raise RuntimeError("incomplete model response")
            return message["content"]
        messages.append(message)
        images = []
        for call in message["tool_calls"]:
            if time.monotonic() >= deadline:
                raise TimeoutError
            fn = call["function"]
            try:
                args = json.loads(fn["arguments"])
                if fn["name"] == "shell":
                    code, output = shell(work, args["command"], deadline)
                    result = f"exit={code}\n{output}"
                elif fn["name"] == "read_image":
                    url = image_url(work, args["path"], deadline)
                    images.append({"type": "image_url", "image_url": {"url": url}})
                    result = "image attached"
                else:
                    result = "unknown tool"
            except (KeyError, ValueError, TypeError) as exc:
                result = str(exc)
            log("tool", name=fn["name"], arguments=fn["arguments"], result=result)
            messages.append(
                {"role": "tool", "tool_call_id": call["id"], "content": result}
            )
        if images:
            messages.append({"role": "user", "content": images})
    raise TimeoutError
