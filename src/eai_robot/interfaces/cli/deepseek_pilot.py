"""Paired blue cube pilot. Only --live enables the real arm."""

import argparse
import functools
import hashlib
import json
import select
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import uuid
from contextlib import contextmanager
from pathlib import Path

import cv2
import httpx
import numpy as np

from eai_robot.config import ROOT
from eai_robot.harness.eval import dsh
from eai_robot.harness.eval.deepseek_api import MODEL, api_key, run_api, shell
from eai_robot.harness.eval.video import VIDEO_NAMES, record_rollout
from eai_robot.interfaces.cli.robot import dispatch
from eai_robot.runtime.camera_broker import Observer

from .pilot_gate import Gate, serve

PLAN = (
    ("P01", "minimal"),
    ("P01", "rua"),
    ("P02", "rua"),
    ("P02", "minimal"),
    ("P03", "minimal"),
    ("P03", "rua"),
)
TASKS = Path(__file__).resolve().parents[2] / "harness/prompts/tasks"
LIMIT = 900
# Each engine is a separate experiment: never mixed within a batch or a pair.
ENGINES = {
    "api": dict(provider="deepseek-api", thinking="disabled", total="total_tokens",
                prompt="prompt_tokens", completion="completion_tokens",
                cache_read="prompt_cache_hit_tokens", cache_write=None),
    "dsh": dict(provider="dsh-headless", thinking="dsh-default", total="totalTokens",
                prompt="inputTokens", completion="outputTokens",
                cache_read="cacheReadTokens", cache_write="cacheWriteTokens"),
}


def runner(engine, gate):
    if engine == "dsh":
        return functools.partial(dsh.run_dsh, stop=gate.closed)
    return run_api


def prompt(profile, token):
    text = (
        (TASKS / f"cli_ablation_{profile}.md")
        .read_text()
        .split("```text\n")[1]
        .split("```")[0]
    )
    if text.count("<RUA_LEASE>") != 1:
        raise ValueError("missing authorization placeholder")
    return text.replace("<RUA_LEASE>", token)


def save(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False))
    tmp.replace(path)


def require(cmd, args=None, lease=None):
    reply = dispatch(cmd, args or {}, lease=lease)
    if not reply.get("ok"):
        raise RuntimeError(f"{cmd}: {reply.get('code')} {reply.get('error')}")
    return reply


def state(powered=True, *, allow_paused_error=False):
    res = require("state")
    s = res["state"]
    owner = s["ownership"]
    if (
        res["arm"] != "arm_02"
        or not s["connected"]
        or s["busy"]
        or owner["faulted"]
        or owner["blocked"]
        or (s.get("error") and not (allow_paused_error and s["motion"] == "paused"))
    ):
        raise RuntimeError(f"arm unavailable: {s.get('error')} {owner}")
    if len(s["joints"]) != 6 or any(j["status"] for j in s["joints"]):
        raise RuntimeError("servo status alarm")
    if s["torque"] and (not s["enabled"] or not all(j["torque"] for j in s["joints"])):
        raise RuntimeError("partial or unmanaged torque")
    if powered and not (
        s["enabled"] and s["torque"] and all(j["torque"] for j in s["joints"])
    ):
        raise RuntimeError("torque or control lost")
    return s


@contextmanager
def control():
    s = state(False)
    if s["ownership"]["holder"]:
        raise RuntimeError("arm already leased")
    lease = require("acquire", {"holder": "ds-eval"})["lease"]
    done = threading.Event()
    lost = threading.Event()

    def renew():
        while not done.wait(min(15, s["ownership"]["ttl_s"] / 3)):
            try:
                require("heartbeat", lease=lease)
            except Exception:
                lost.set()
                return

    worker = threading.Thread(target=renew, daemon=True)
    worker.start()
    try:
        yield lease, lost
    except BaseException:
        # No automatic home, retry or torque release after an error.
        dispatch("pause", {}, lease=lease)
        raise
    finally:
        done.set()
        worker.join()
        require("release", lease=lease)
        print("控制租约已归还，扭矩反馈", require("state")["state"]["torque"])


def home(lease):
    result = require("home", lease=lease)
    if result["state"]["motion"] != "reached":
        raise RuntimeError("Ready unconfirmed")
    state()


def snapshot(dest):
    path = require("look", {"role": "top"})["path"]
    shutil.copyfile(path, dest)
    return cv2.imread(str(dest))


def confined(work, command, engine):
    """Run a probe command under the same profile the engine's shell gets."""
    if engine == "api":
        return shell(work, command, time.monotonic() + 10)
    policy, env = dsh.confine(work, dsh.node_path(), 9)
    proc = subprocess.run(
        ["/usr/bin/sandbox-exec", "-p", policy, "/bin/sh", "-c", command],
        cwd=work,
        env=env,
        stdin=subprocess.DEVNULL,
        capture_output=True,
        text=True,
        timeout=20,
    )
    return proc.returncode, proc.stdout


def check_environment(engine="api"):
    if not api_key():
        raise RuntimeError("missing DeepSeek API key")
    if engine == "dsh":
        if not dsh.nesting_available():
            raise RuntimeError(
                "sandbox-exec unavailable here; run the dsh engine from a normal operator terminal"
            )
        print("dsh", dsh.runtime())
    with tempfile.TemporaryDirectory(dir="/private/tmp") as tmp:
        work = Path(tmp) / "work"
        work.mkdir()
        sentinel = work.parent / "outside"
        sentinel.write_text("fixture")
        broker = ROOT / "local_artifacts/tmp/arm-broker"
        code, out = confined(
            work,
            "python -c 'import cv2; print(123)' && ! cat ../outside 2>/dev/null"
            f" && ! cat {ROOT}/AGENTS.md 2>/dev/null && ! ls {broker} 2>/dev/null"
            f" && ! cat {Path.home()}/.dsh/.credentials.yaml 2>/dev/null",
            engine,
        )
        if code or out.strip() != "123":
            raise RuntimeError("Python/OpenCV workspace isolation failed")


def preflight(engine="api"):
    check_environment(engine)
    s = state(False)
    if s["ownership"]["holder"]:
        raise RuntimeError("arm already leased")
    for role in ("top", "wrist"):
        frame = require("look", {"role": role})
        print(role, frame["width"], frame["height"], "rotation", frame["rotation"])
    cap = require("capabilities")
    print("perception", cap["perception"]["default_detector"])
    if not cap["cameras"]["top"]["allow_world_measurement"]:
        raise RuntimeError("top projection unavailable")
    with tempfile.TemporaryDirectory() as tmp:
        for cmd, args in [
            ("find", dict(query="blue cube", camera="top")),
            ("segment", dict(prompt="blue cube", camera="top")),
        ]:
            reply = dispatch(cmd, args, things_path=Path(tmp) / "objects.json")
            if not reply["ok"] and reply.get("code") != "not_found":
                raise RuntimeError(f"{cmd}: {reply.get('error')}")
    print("B 臂状态", s["motion"], "扭矩", s["torque"])


def agent_turn(gate, work, task, run, lost):
    """The deadline closes the gate even during a slow network request."""
    result = {}

    def checked_log(kind, **data):
        if gate.closed.is_set() or lost.is_set():
            raise TimeoutError
        gate.log(kind, **data)

    def call():
        try:
            result["text"] = run(work, task, gate.deadline, checked_log)
        except (TimeoutError, subprocess.TimeoutExpired):
            result["timeout"] = True
        except Exception as exc:
            if (
                isinstance(exc, httpx.TimeoutException)
                and time.monotonic() >= gate.deadline
            ):
                result["timeout"] = True
            else:
                result["error"] = exc

    thread = threading.Thread(target=call, daemon=True)
    with serve(gate, work):
        if lost.is_set():
            raise RuntimeError("lease heartbeat failed")
        thread.start()
        while thread.is_alive():
            if lost.is_set() or gate.fault:
                gate.closed.set()
                thread.join(10)
                raise RuntimeError(gate.fault or "lease heartbeat failed")
            if time.monotonic() >= gate.deadline:
                result["timeout"] = True
                break
            try:
                thread.join(0.1)
            except KeyboardInterrupt:
                gate.closed.set()
                thread.join(10)
                require("pause", lease=gate.lease)
                raise
        gate.closed.set()
        # Let the engine stop its process group before any pause, state read or home.
        thread.join(10)
        if time.monotonic() >= gate.deadline:
            result["timeout"] = True
        if result.get("timeout"):
            require("pause", lease=gate.lease)
    if gate.fault or lost.is_set():
        raise RuntimeError(gate.fault or "lease heartbeat failed")
    if "error" in result and not result.get("timeout"):
        raise result["error"]
    return ("timeout" if result.get("timeout") else "completed"), result.get("text", "")


def report(root):
    rows = [json.loads(f.read_text()) for f in sorted(root.glob("*/summary.json"))]
    engines = {row.get("engine", "api") for row in rows}
    if len(engines) > 1:
        raise RuntimeError(f"mixed engines in one batch: {sorted(engines)}")
    pairs = {}
    for row in rows:
        pairs.setdefault(row["position"], {})[row["profile"]] = row
    valid = [
        pair
        for pair in pairs.values()
        if all(type(pair.get(k, {}).get("success")) is bool for k in ("minimal", "rua"))
    ]
    rates = {
        k: sum(pair[k]["success"] for pair in valid) / len(valid) if valid else None
        for k in ("minimal", "rua")
    }
    invalid = {}
    for row in rows:
        if row.get("success") is None:
            key = row.get("grade") or row.get("status") or "ungraded"
            invalid[key] = invalid.get(key, 0) + 1
    totals = {
        key: sum(row.get(key) or 0 for row in rows)
        for key in ("tokens", "commands", "elapsed_s")
    }
    save(
        root / "report.json",
        dict(
            engine=next(iter(engines), None),
            paired=len(valid),
            rates=rates,
            attempts_total=len(rows),
            not_scored=invalid,
            totals=totals,
            usage_complete=all(row.get("usage_complete") for row in rows),
            pairs=pairs,
            attempts=rows,
        ),
    )
    return pairs


def confirm_home(info):
    """Home has no obstacle avoidance: the operator confirms an empty gripper."""
    print(info["position"], info["profile"], info["status"], info.get("agent_report", "")[:300])
    answer = input("核对空爪、回位路径净空后按回车回位；夹物或状态不明输入 stop 停批：")
    if answer.strip().lower() == "stop":
        raise RuntimeError("operator stopped before home")


def recorder(folder, info, engine, echo=""):
    """Thread-safe events.jsonl writer that aggregates usage per engine."""
    spec = ENGINES[engine]
    lock = threading.Lock()
    secret = [""]

    def log(kind, **data):
        with lock:
            if kind == "command":
                info["commands"] += 1
                print(echo, info["commands"], " ".join(data["argv"])[:80], flush=True)
            if kind == "completion":
                info["steps"] += 1
                usage = data.get("usage")
                if not usage or type(usage.get(spec["total"])) is not int:
                    info["steps_without_usage"] += 1
                else:
                    info["tokens"] += usage[spec["total"]]
                    info["prompt_tokens"] += usage.get(spec["prompt"], 0)
                    info["completion_tokens"] += usage.get(spec["completion"], 0)
                    if spec["cache_read"]:
                        info["cache_read_tokens"] += usage.get(spec["cache_read"], 0) or 0
                    if spec["cache_write"]:
                        info["cache_write_tokens"] += usage.get(spec["cache_write"], 0) or 0
                info["inference_s"] = round(
                    info["inference_s"] + data.get("elapsed_s", 0), 3
                )
            if kind == "model_request" and data.get("model"):
                info.setdefault("served_models", [])
                if data["model"] not in info["served_models"]:
                    info["served_models"].append(data["model"])
                if data.get("thinking") is not None:
                    info["thinking"] = data["thinking"]
            line = json.dumps(
                dict(at=time.time(), kind=kind, **data), ensure_ascii=False, default=str
            )
            if secret[0]:
                line = line.replace(secret[0], "[episode]")
            with (folder / "events.jsonl").open("a") as stream:
                print(line, file=stream)

    def hide(value):
        secret[0] = value

    return log, hide


def new_info(engine, limit, **extra):
    spec = ENGINES[engine]
    info = dict(
        **extra,
        engine=engine,
        model=MODEL,
        status="started",
        success=None,
        commands=0,
        tokens=0,
        prompt_tokens=0,
        completion_tokens=0,
        cache_read_tokens=0,
        cache_write_tokens=0,
        steps=0,
        steps_without_usage=0,
        inference_s=0.0,
        usage_complete=False,
        thinking=spec["thinking"],
        limit_s=limit,
        provider=spec["provider"],
    )
    if engine == "dsh":
        info["runtime"] = dsh.runtime()
    return info


def finish_turn(info, status, text, token, started):
    info.update(
        status=status,
        usage_complete=status == "completed"
        and info["steps"] > 0
        and not info["steps_without_usage"],
        agent_report=text.replace(token, "[episode]"),
        elapsed_s=round(time.monotonic() - started, 2),
    )


def episode(folder, point, profile, engine="api"):
    folder.mkdir()
    info = new_info(
        engine,
        LIMIT,
        position=point,
        profile=profile,
        prompt_sha256=hashlib.sha256(prompt(profile, "<RUA_LEASE>").encode()).hexdigest(),
    )
    save(folder / "summary.json", info)
    log, hide = recorder(folder, info, engine, f"{point} {profile}")

    try:
        with (
            control() as (lease, lost),
            tempfile.TemporaryDirectory(dir="/private/tmp") as tmp,
        ):
            log("initial_state", state=state())
            snapshot(folder / "initial.jpg")
            with record_rollout(folder, info):
                started = time.monotonic()
                gate = Gate(folder, profile, lease, started + LIMIT, log)
                token = json.loads(gate.token)["episode"]
                hide(token)
                task = prompt(profile, gate.token)
                (folder / "prompt.txt").write_text(prompt(profile, "<RUA_LEASE>"))
                status, text = agent_turn(
                    gate, Path(tmp), task, runner(engine, gate), lost
                )
                finish_turn(info, status, text, token, started)
            log("final_state", state=state(allow_paused_error=True))
            snapshot(folder / "final.jpg")
            save(folder / "summary.json", info)
            if lost.is_set():
                raise RuntimeError("lease lost")
            confirm_home(info)
            try:
                home(lease)
                log("ready", state=state())
                info["ready"] = True
            except Exception as exc:
                info["ready"] = False
                info["home_error"] = str(exc)[:300]
                log("home_failed", reason=type(exc).__name__, message=str(exc)[:300])
                print(f"回位未完成（本局成绩已保留）：{exc}", flush=True)
    except BaseException as exc:
        info.update(
            status="interrupted",
            reason=type(exc).__name__,
            ready=False,
            usage_complete=False,
        )
        log(
            "interrupted",
            reason=type(exc).__name__,
            message=str(exc)[:300] if isinstance(exc, RuntimeError) else "",
        )
        raise
    finally:
        save(folder / "summary.json", info)
        report(folder.parent)
    return info


def positions(root):
    path = root / "positions.json"
    if path.is_file():
        return json.loads(path.read_text())
    frame = snapshot(root / "reference.jpg")
    points = {}

    def click(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and len(points) < 3:
            points[f"P0{len(points) + 1}"] = [x, y]

    cv2.namedWindow("Positions")
    cv2.setMouseCallback("Positions", click)
    print("核对顶视底座朝下，点击三个可抓取起点，R 重选，回车保存，Q 退出")
    while True:
        view = frame.copy()
        for name, xy in points.items():
            cv2.drawMarker(view, tuple(xy), (0, 200, 255))
            cv2.putText(view, name, tuple(xy), 0, 0.6, (0, 200, 255), 2)
        cv2.imshow("Positions", view)
        key = cv2.waitKey(100) & 255
        if key == ord("r"):
            points.clear()
        if key == ord("q"):
            raise SystemExit
        if key in (10, 13) and len(set(map(tuple, points.values()))) == 3:
            save(path, points)
            cv2.destroyWindow("Positions")
            return points


def review_video(folder, info, *, keep=False):
    if info.get("video_status") != "pending":
        return
    print("本局录像已写入", folder, flush=True)
    while True:
        try:
            choice = "keep" if keep else input("录像：K 保留 / D 直接删除（回车提交）：").strip().lower()
        except EOFError:
            return
        if choice in {"k", "keep"}:
            info["video_status"] = "kept"
            break
        if choice in {"d", "delete"}:
            for name in VIDEO_NAMES.values():
                (folder / name).unlink(missing_ok=True)
            for stream in info["videos"].values():
                stream.pop("file", None)
            info["video_status"] = "deleted"
            break
    save(folder / "summary.json", info)


def grade(folder, info):
    print(
        info["position"], info["profile"], info["status"], info.get("agent_report", "")
    )
    cv2.imshow("Final", cv2.imread(str(folder / "final.jpg")))
    print("S 成功 / F 失败 / I 无效 / Q 暂停")
    while True:
        key = chr(cv2.waitKey(100) & 255).lower()
        if key == "q":
            raise SystemExit
        if key in ("s", "f", "i"):
            info.update(grade=key, success={"s": True, "f": False, "i": None}[key])
            save(folder / "summary.json", info)
            report(folder.parent)
            cv2.destroyWindow("Final")
            return


def place(point, xy):
    observer = Observer()
    cv2.namedWindow("Place")
    print("请将蓝块摆至", point, "，手离开工作区后在终端或 Place 窗口按回车，Q 暂停", flush=True)
    while True:
        data, _ = observer.read("top")
        view = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        cv2.drawMarker(view, tuple(xy), (0, 200, 255), cv2.MARKER_CROSS, 30, 2)
        cv2.imshow("Place", view)
        key = cv2.waitKey(150) & 255
        if key in (ord("q"), ord("Q")):
            raise SystemExit
        if key in (10, 13):
            cv2.destroyWindow("Place")
            print(f"已确认 {point}，开始本局...", flush=True)
            return
        if sys.stdin.isatty() and select.select([sys.stdin], [], [], 0)[0]:
            line = sys.stdin.readline().strip().lower()
            if line == "q":
                raise SystemExit
            cv2.destroyWindow("Place")
            print(f"已确认 {point}，开始本局...", flush=True)
            return


def batch_engine(root, requested):
    meta_path = root / "batch.json"
    existing = None
    if meta_path.is_file():
        existing = json.loads(meta_path.read_text()).get("engine")
    for summary in sorted(root.glob("*/summary.json")):
        engine = json.loads(summary.read_text()).get("engine", "api")
        if existing is not None and engine != existing:
            raise RuntimeError(f"mixed engines in batch: {existing} vs {engine}")
        existing = engine
    if existing is not None and existing != requested:
        raise RuntimeError(
            f"batch uses engine {existing!r}; refusing to resume with {requested!r}"
        )
    if not meta_path.is_file():
        save(
            meta_path,
            dict(engine=requested, suite="blue-cube-pilot", limit_s=LIMIT, plan=PLAN),
        )
    return requested


def live(root, engine="api", only_profile=None, retry_position=None, keep_video=False):
    batch_engine(root, engine)
    preflight(engine)
    points = positions(root)
    initialized = False
    for index, (point, profile) in enumerate(PLAN, 1):
        if (only_profile and profile != only_profile) or (retry_position and point != retry_position):
            continue
        prefix = f"{index:02}-{point}-{profile}-"
        attempts = sorted(root.glob(prefix + "*"))
        if attempts and retry_position is None:
            folder = attempts[-1]
            info = json.loads((folder / "summary.json").read_text())
            review_video(folder, info)
            if info.get("ready"):
                if not info.get("grade"):
                    grade(folder, info)
                continue
            if (
                input("上次中断。确认现场已恢复后输入 retry 重做本局，其他键退出：")
                != "retry"
            ):
                return
        if not initialized:
            print("首次回位，等待 Ready 后再摆块。")
            with control() as (lease, _):
                if not state(False)["enabled"]:
                    require("enable", lease=lease)
                state()
                home(lease)
            initialized = True
        place(point, points[point])
        folder = root / (prefix + str(time.time_ns()))
        try:
            info = episode(folder, point, profile, engine=engine)
        except Exception:
            summary = folder / "summary.json"
            if summary.is_file():
                review_video(folder, json.loads(summary.read_text()), keep=keep_video)
            raise
        review_video(folder, info, keep=keep_video)
        grade(folder, info)
    report(root)
    print(root / "report.json")


def smoke(mode):
    """No robot brokers or site images, even for a live model test."""
    with tempfile.TemporaryDirectory(dir="/private/tmp") as tmp:
        folder = Path(tmp)
        work = folder / "work"
        work.mkdir()
        archive = folder / "archive"
        archive.mkdir()
        source = folder / "sample.jpg"
        image = np.full((256, 256, 3), 255, np.uint8)
        cv2.circle(image, (128, 128), 65, (0, 0, 255), -1)
        cv2.imwrite(str(source), image)
        end = time.monotonic() + 120
        info = new_info(mode, 120, purpose="smoke")
        log, _ = recorder(archive, info, mode, "smoke")
        calls = []

        def tracked_log(kind, **data):
            if kind in ("tool", "tool_call"):
                calls.append(data.get("name"))
            if kind == "completion":
                print(MODEL, data.get("usage"))
            log(kind, **data)

        def camera(cmd, opts, **kw):
            return (
                {"ok": True, "path": str(source), "role": opts.get("role"), "run": "smoke", "seq": 1, "rotation": 0}
                if cmd == "look"
                else {"ok": False, "error": "not available in smoke"}
            )

        gate = Gate(archive, "minimal", None, end, tracked_log, camera)
        prompt_text = (
            "Use ./robot look top and read_image to identify the shape. "
            "Reply in English with color and shape only."
        )
        run = functools.partial(dsh.run_dsh, stop=gate.closed, limit=8) if mode == "dsh" else run_api
        with serve(gate, work):
            result = run(work, prompt_text, end, tracked_log)
        print(mode, result, "tokens", info["tokens"], "steps", info["steps"],
              "missing_usage", info["steps_without_usage"], "tools", calls)
        if info["steps_without_usage"] or not info["steps"]:
            raise RuntimeError("incomplete usage sample")
        if "read_image" not in calls or not all(
            x in result.lower() for x in ["red", "circle"]
        ):
            raise RuntimeError("synthetic observation not confirmed")


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("policy", choices=["deepseek"])
    parser.add_argument(
        "--suite", choices=["blue-cube-pilot"], default="blue-cube-pilot"
    )
    parser.add_argument("--engine", choices=tuple(ENGINES), default="api")
    parser.add_argument("--profile", choices=("minimal", "rua"), default=None)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--live", action="store_true")
    modes.add_argument("--check", action="store_true")
    modes.add_argument("--smoke", choices=["api", "dsh"])
    parser.add_argument("--resume", type=Path)
    parser.add_argument("--retry-position", choices=sorted({point for point, _ in PLAN}),
                        help="Record a new attempt at this position only, even if already graded")
    parser.add_argument("--keep-video", action="store_true", help="Keep both new episode videos")
    args = parser.parse_args(argv)
    if args.resume and not args.live:
        parser.error("--resume requires --live")
    if args.retry_position and not (args.live and args.resume and args.profile):
        parser.error("--retry-position requires --live, --resume and --profile")
    if args.keep_video and not args.live:
        parser.error("--keep-video requires --live")
    if args.check:
        preflight(args.engine)
    elif args.smoke:
        smoke(args.smoke)
    elif args.live:
        root = args.resume or ROOT / "outputs/eval" / f"{args.engine}-{uuid.uuid4().hex}"
        if args.resume and not (root / "positions.json").is_file():
            parser.error("missing pilot positions")
        root.mkdir(parents=True, exist_ok=True)
        print("批次目录", root, "引擎", args.engine)
        try:
            live(root, engine=args.engine, only_profile=args.profile,
                 retry_position=args.retry_position, keep_video=args.keep_video)
        finally:
            cv2.destroyAllWindows()
    else:
        print(
            f"预览（引擎 {args.engine}），未连接设备。"
            "--check 只读检查，--live 会使能并移动 B 臂。"
        )
        for i, (point, profile) in enumerate(PLAN, 1):
            if args.profile and profile != args.profile:
                continue
            print(i, point, profile, LIMIT, "s")


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError, ValueError, httpx.HTTPError) as exc:
        sys.exit(f"评测已停止 · {exc}")
