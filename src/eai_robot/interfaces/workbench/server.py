"""Local-only workbench HTTP server backed by the shared ./robot broker."""
from __future__ import annotations

import argparse
from contextlib import ExitStack, contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import threading
import time
import uuid
import webbrowser

from eai_robot.config import ROOT
from eai_robot.interfaces.cli.robot import dispatch as robot_dispatch
from eai_robot.perception.capture import watch
from eai_robot.runtime import camera_broker

ASSETS = Path(__file__).with_name("assets")
PROFILES = ("basic", "geometry", "tools")
ROLES = ("top", "wrist")

MIMES = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/app.css": ("app.css", "text/css; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
}


def build_stamp() -> str:
    try:
        res = subprocess.run(
            ["git", "rev-parse", "--short", "HEAD"],
            cwd=ROOT,
            capture_output=True,
            text=True,
            timeout=2,
        )
    except (OSError, subprocess.TimeoutExpired):
        return "-"
    return res.stdout.strip() if res.returncode == 0 else "-"


def _finite(val, name: str, *, lo: float | None = None, hi: float | None = None) -> float:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        raise ValueError(f"{name} 必须为数字")
    num = float(val)
    if not math.isfinite(num):
        raise ValueError(f"{name} 必须为有限数字")
    if lo is not None and num < lo:
        raise ValueError(f"{name} 不能小于 {lo}")
    if hi is not None and num > hi:
        raise ValueError(f"{name} 不能大于 {hi}")
    return num


def _summarize_state(reply: dict) -> dict:
    """Extract compact telemetry fields for event logs."""
    st = reply.get("state") if isinstance(reply, dict) else None
    if not isinstance(st, dict):
        return {}
    joints = st.get("joints") or []
    voltages = [j.get("voltage") for j in joints if isinstance(j, dict) and j.get("voltage") is not None]
    loads = [j.get("load") for j in joints if isinstance(j, dict) and j.get("load") is not None]
    tcp = (st.get("tcp") or {}).get("xyz_mm") if isinstance(st.get("tcp"), dict) else None
    return {
        "motion": st.get("motion"),
        "torque": st.get("torque"),
        "enabled": st.get("enabled"),
        "error": st.get("error"),
        "tcp_mm": tcp,
        "min_voltage": min(voltages) if voltages else None,
        "max_abs_load": max((abs(v) for v in loads), default=None),
        "voltages": voltages,
        "loads": loads,
    }


class CameraFeedTap:
    """Non-blocking dual camera reader: prefers 15 fps watch mmap tap, falls back to Observer."""

    def __init__(
        self,
        *,
        watch_dir: Path = watch.CACHE,
        broker_dir: Path = camera_broker.DIRECTORY,
        reader=None,
    ):
        self.watch_dir = Path(watch_dir)
        self.broker_dir = Path(broker_dir)
        self._custom_reader = reader
        self._observer = camera_broker.Observer(self.broker_dir)
        self._lock = threading.Lock()
        self._last_touch = 0.0
        self._cache: dict[str, tuple[bytes, float, int, int]] = {}
        self._seq = {"top": 0, "wrist": 0}

    def _touch_watcher(self) -> None:
        now = time.monotonic()
        if now - self._last_touch < 0.5:
            return
        try:
            self.watch_dir.mkdir(parents=True, exist_ok=True, mode=0o700)
            (self.watch_dir / "watching-broker").touch()
            self._last_touch = now
        except OSError:
            pass

    def _poll_watch(self, role: str) -> tuple[bytes, float, int] | None:
        self._touch_watcher()
        best = None
        try:
            for path in self.watch_dir.glob(f"broker-*-{role}.slot"):
                frame = watch.latest(path)
                if frame and (best is None or frame[1] > best[1]):
                    best = frame
        except OSError:
            return None
        return best

    def read_frame(self, role: str) -> tuple[bytes, dict] | None:
        if role not in ROLES:
            raise ValueError(f"unknown camera role: {role}")
        if self._custom_reader is not None:
            return self._custom_reader(role)

        frame = self._poll_watch(role)
        if frame is not None:
            jpeg, stamp, angle = frame
            with self._lock:
                prev = self._cache.get(role)
                if prev is None or stamp > prev[1]:
                    self._seq[role] += 1
                    self._cache[role] = (jpeg, stamp, angle, self._seq[role])
                jpeg, stamp, angle, seq = self._cache[role]
            age_ms = max(0.0, round((time.monotonic() - stamp) * 1000.0, 1))
            return jpeg, {
                "role": role,
                "seq": seq,
                "rotation": int(angle),
                "age_ms": age_ms,
                "source": "watch_tap",
            }

        try:
            jpeg, meta = self._observer.read(role, max_age_ms=800, timeout=0.15, request=True)
            age_ms = max(0.0, round((time.monotonic() - meta["monotonic"]) * 1000.0, 1))
            return jpeg, {
                "role": role,
                "seq": int(meta.get("seq", 0)),
                "rotation": int(meta.get("rotation", 0)),
                "width": int(meta.get("width", 640)),
                "height": int(meta.get("height", 480)),
                "age_ms": age_ms,
                "source": "observer",
            }
        except (camera_broker.Unavailable, OSError, ValueError, KeyError):
            with self._lock:
                cached = self._cache.get(role)
                if cached and time.monotonic() - cached[1] <= 2.0:
                    jpeg, stamp, angle, seq = cached
                    age_ms = max(0.0, round((time.monotonic() - stamp) * 1000.0, 1))
                    return jpeg, {
                        "role": role,
                        "seq": seq,
                        "rotation": int(angle),
                        "age_ms": age_ms,
                        "source": "cache",
                    }
            return None


class Workbench:
    """Stateful controller bridging the GUI HTTP API to ./robot dispatch()."""

    def __init__(
        self,
        *,
        profile: str = "tools",
        eval_mode: bool = False,
        log_dir: Path | None = None,
        auto_lease: bool = True,
        invoke=None,
        camera_feed: CameraFeedTap | None = None,
        camera_status=None,
    ):
        if profile not in PROFILES:
            raise ValueError(f"unsupported profile: {profile!r}; expected one of {PROFILES}")
        self.profile = profile
        self.eval_mode = bool(eval_mode)
        self.auto_lease = bool(auto_lease)
        self.invoke = invoke or robot_dispatch
        self.camera_feed = camera_feed or CameraFeedTap()
        self.camera_status = camera_status or camera_broker.status
        self.session_id = uuid.uuid4().hex[:10]
        self.build = build_stamp()

        if log_dir is None:
            base = ROOT / "outputs" / ("eval" if self.eval_mode else "workbench")
            stamp = time.strftime("%Y%m%d-%H%M%S")
            log_dir = base / f"gui-{self.profile}-{stamp}-{self.session_id}"
        self.log_dir = Path(log_dir)
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.events_path = self.log_dir / "events.jsonl"
        self.things_path = self.log_dir / "things.json"

        self._lock = threading.Lock()
        self._motion_lock = threading.Lock()
        self._log_lock = threading.Lock()
        self._lease: dict | None = None
        self._holder = "gui-eval" if self.eval_mode else "gui-workbench"
        self._busy_action: str | None = None
        self._last_feedback: dict | None = None
        self._last_detections: list[dict] = []
        self._last_overlay_path: Path | None = None
        self._last_click_world: dict | None = None
        self._client_meta: dict | None = None
        self._action_seq = 0
        self._episode_events_path: Path | None = None
        self._episode_started_at: float | None = None
        self._episode_commands = 0

        self._stop_hb = threading.Event()
        self._hb_thread: threading.Thread | None = None
        self._write_event(
            "session_start",
            profile=self.profile,
            eval_mode=self.eval_mode,
            build=self.build,
            session_id=self.session_id,
        )

    def _write_event(self, kind: str, **payload) -> None:
        record = {"at": time.time(), "monotonic": time.monotonic(), "kind": kind, **payload}
        line = json.dumps(record, ensure_ascii=False)
        with self._log_lock:
            with self.events_path.open("a", encoding="utf-8") as fh:
                fh.write(line + "\n")
            if self._episode_events_path is not None:
                with self._episode_events_path.open("a", encoding="utf-8") as efh:
                    efh.write(line + "\n")
                if kind == "ui_action":
                    self._episode_commands += 1

    def begin_episode(self, folder: Path) -> None:
        folder.mkdir(parents=True, exist_ok=True)
        with self._log_lock:
            self._episode_events_path = folder / "events.jsonl"
            self._episode_started_at = time.monotonic()
            self._episode_commands = 0
        self._write_event(
            "episode_start",
            folder=str(folder),
            profile=self.profile,
            eval_mode=self.eval_mode,
            client_meta=self._client_meta,
        )

    def end_episode(self) -> dict:
        with self._log_lock:
            started = self._episode_started_at
            commands = self._episode_commands
            elapsed_s = round(time.monotonic() - started, 2) if started is not None else 0.0
        self._write_event("episode_end", commands=commands, elapsed_s=elapsed_s)
        with self._log_lock:
            self._episode_events_path = None
            self._episode_started_at = None
            self._episode_commands = 0
        return {"commands": commands, "elapsed_s": elapsed_s}

    def _call(self, cmd: str, args: dict | None = None, *, use_lease: bool = False) -> dict:
        lease = self._lease if use_lease else None
        return self.invoke(cmd, args or {}, lease=lease, things_path=self.things_path)

    def start(self) -> None:
        if self.auto_lease:
            self.try_acquire_lease()
        self._stop_hb.clear()
        self._hb_thread = threading.Thread(
            target=self._heartbeat_loop, name="workbench-heartbeat", daemon=True
        )
        self._hb_thread.start()

    def close(self) -> None:
        self._stop_hb.set()
        if self._hb_thread is not None:
            self._hb_thread.join(timeout=2.0)
        self.try_release_lease()
        self._write_event("session_end", session_id=self.session_id)

    def _heartbeat_loop(self) -> None:
        while not self._stop_hb.wait(12.0):
            with self._lock:
                lease = self._lease
            if lease is None:
                continue
            try:
                res = self._call("heartbeat", {}, use_lease=True)
                if not res.get("ok"):
                    self._write_event("heartbeat_failed", reply=res)
                    if res.get("code") in {"unauthorized", "preempted", "expired"}:
                        with self._lock:
                            self._lease = None
            except Exception as exc:
                self._write_event("heartbeat_error", error=str(exc))

    def try_acquire_lease(self) -> dict:
        with self._lock:
            if self._lease is not None:
                return {"ok": True, "lease": self._lease, "already_held": True}
        res = self._call("acquire", {"holder": self._holder})
        if res.get("ok") and isinstance(res.get("lease"), dict):
            with self._lock:
                self._lease = res["lease"]
            self._write_event("lease_acquired", holder=self._holder, lease=res["lease"])
        else:
            self._write_event("lease_acquire_failed", holder=self._holder, reply=res)
        return res

    def try_release_lease(self) -> dict:
        with self._lock:
            lease = self._lease
        if lease is None:
            return {"ok": True, "released": False}
        res = self._call("release", {}, use_lease=True)
        with self._lock:
            self._lease = None
        self._write_event("lease_released", ok=bool(res.get("ok")))
        return res

    def _ensure_lease_for_motion(self) -> dict | None:
        with self._lock:
            if self._lease is not None:
                return None
        res = self.try_acquire_lease()
        if res.get("ok") and self._lease is not None:
            return None
        return {
            "ok": False,
            "code": res.get("code", "lease_unavailable"),
            "error": res.get("error") or "无法获取机械臂控制租约（可能被其他终端占用或 ./robot serve 未运行）",
        }

    def config_payload(self, host: str, port: int) -> dict:
        return {
            "profile": self.profile,
            "eval_mode": self.eval_mode,
            "host": host,
            "port": port,
            "build": self.build,
            "session_id": self.session_id,
            "log_dir": str(self.log_dir),
            "cameras": list(ROLES),
            "capabilities": {
                "geometry": self.profile in ("geometry", "tools"),
                "tools": self.profile == "tools",
                "allow_stop": not self.eval_mode,
                "allow_lease_release": not self.eval_mode,
            },
        }

    def snapshot(self) -> dict:
        arm_reply = self._call("state", {})
        arm_online = bool(arm_reply.get("ok"))
        state = arm_reply.get("state") if arm_online else None

        cam_info: dict = {"running": False, "cameras": {}}
        try:
            raw_cam = self.camera_status()
            if isinstance(raw_cam, dict):
                cam_info = {
                    "running": bool(raw_cam.get("running")),
                    "cameras": raw_cam.get("cameras") or {},
                    "stats": raw_cam.get("stats") or {},
                }
        except Exception as exc:
            cam_info = {"running": False, "error": str(exc), "cameras": {}}

        with self._lock:
            lease = self._lease
            busy_action = self._busy_action
            last_feedback = self._last_feedback
            detections = list(self._last_detections)
            has_overlay = self._last_overlay_path is not None and self._last_overlay_path.exists()
            click_world = self._last_click_world

        return {
            "ok": arm_online,
            "arm_online": arm_online,
            "arm_error": None if arm_online else arm_reply.get("error"),
            "arm": arm_reply.get("arm"),
            "state": state,
            "camera": cam_info,
            "lease": lease,
            "busy_action": busy_action,
            "last_feedback": last_feedback,
            "detections": detections,
            "has_overlay": has_overlay,
            "click_world": click_world,
            "profile": self.profile,
            "eval_mode": self.eval_mode,
        }

    def latest_overlay_bytes(self) -> bytes | None:
        with self._lock:
            path = self._last_overlay_path
        if path is None or not path.exists():
            return None
        try:
            return path.read_bytes()
        except OSError:
            return None

    def _require_profile(self, allowed: tuple[str, ...], action: str) -> None:
        if self.profile not in allowed:
            raise PermissionError(f"当前 profile={self.profile!r} 未开放 {action}")

    def perform(self, action: str, payload: dict | None = None) -> tuple[int, dict]:
        params = payload if isinstance(payload, dict) else {}
        if action == "client_meta":
            with self._lock:
                self._client_meta = dict(params)
            self._write_event("client_meta", meta=params)
            return 200, {"ok": True}

        if action == "clear_overlay":
            with self._lock:
                self._last_detections = []
                self._last_overlay_path = None
                self._last_click_world = None
            self._write_event("ui_clear_overlay")
            return 200, {"ok": True}

        if action == "lease":
            op = params.get("op")
            if op == "acquire":
                res = self.try_acquire_lease()
                return (200 if res.get("ok") else 409), res
            if op == "release":
                if self.eval_mode:
                    return 403, {"ok": False, "code": "forbidden", "error": "评测模式禁止释放控制租约"}
                res = self.try_release_lease()
                return (200 if res.get("ok") else 409), res
            return 400, {"ok": False, "code": "invalid_args", "error": "lease.op 须为 acquire 或 release"}

        if action == "stop":
            if self.eval_mode:
                self._write_event("blocked_action", ui_action="stop", reason="eval_mode")
                return 403, {"ok": False, "code": "forbidden", "error": "评测模式已禁用释放扭矩 (STOP)"}
            if params.get("confirm") is not True:
                return 400, {"ok": False, "code": "confirm_required", "error": "请先托稳机械臂并二次确认释放扭矩"}

        if action in ("to_world", "to_pixel"):
            self._require_profile(("geometry", "tools"), action)
        elif action in ("find", "measure", "things"):
            self._require_profile(("tools",), action)

        is_interrupt = action in ("pause", "stop")
        is_motion = action in ("enable", "step", "goto", "gripper", "home", "pause", "stop")
        if action == "goto" and params.get("dry_run"):
            is_motion = False

        if is_motion:
            err = self._ensure_lease_for_motion()
            if err is not None:
                return 409, err

        t0 = time.monotonic()
        with self._lock:
            self._action_seq += 1
            seq = self._action_seq

        if not is_interrupt and is_motion:
            if not self._motion_lock.acquire(blocking=False):
                return 409, {"ok": False, "code": "busy", "error": "上一条运动指令仍在执行，请等待完成或点击 PAUSE"}
            with self._lock:
                self._busy_action = action

        try:
            cmd, cmd_args, use_lease = self._translate_action(action, params)
            reply = self._call(cmd, cmd_args, use_lease=use_lease)
            elapsed_s = round(time.monotonic() - t0, 3)

            if action == "find" and reply.get("ok"):
                dets = reply.get("detections") or []
                overlay_src = reply.get("overlay_path")
                copied = None
                if overlay_src and Path(overlay_src).exists():
                    copied = self.log_dir / f"overlay-{seq:04d}.jpg"
                    shutil.copyfile(overlay_src, copied)
                with self._lock:
                    self._last_detections = list(dets)
                    if copied is not None:
                        self._last_overlay_path = copied

            elif action == "to_world" and reply.get("ok"):
                with self._lock:
                    self._last_click_world = {
                        "uv": list(cmd_args["uv"]),
                        "plane_height_mm": cmd_args.get("plane_height_mm", 0),
                        "xyz_mm": reply.get("xyz_mm"),
                    }

            feedback = {
                "seq": seq,
                "ui_action": action,
                "command": cmd,
                "args": cmd_args,
                "ok": bool(reply.get("ok")),
                "code": reply.get("code"),
                "error": reply.get("error"),
                "elapsed_s": elapsed_s,
                "telemetry": _summarize_state(reply),
                "at": time.time(),
            }
            if action == "goto" and params.get("dry_run"):
                preview = ((reply.get("state") or {}).get("preview")
                           if isinstance(reply.get("state"), dict) else None)
                feedback["preview"] = preview
            if action == "measure" and reply.get("ok"):
                feedback["measurement"] = reply.get("measurement")
            if action == "find" and reply.get("ok"):
                feedback["detections_count"] = len(reply.get("detections") or [])

            with self._lock:
                self._last_feedback = feedback

            self._write_event(
                "ui_action",
                seq=seq,
                ui_action=action,
                command=cmd,
                args=cmd_args,
                ok=bool(reply.get("ok")),
                code=reply.get("code"),
                error=reply.get("error"),
                elapsed_s=elapsed_s,
                telemetry=feedback["telemetry"],
            )
            return 200, {"ok": bool(reply.get("ok")), "feedback": feedback, "reply": reply}
        except PermissionError as exc:
            return 403, {"ok": False, "code": "forbidden", "error": str(exc)}
        except ValueError as exc:
            return 400, {"ok": False, "code": "invalid_args", "error": str(exc)}
        finally:
            if not is_interrupt and is_motion:
                with self._lock:
                    self._busy_action = None
                self._motion_lock.release()

    def _translate_action(self, action: str, params: dict) -> tuple[str, dict, bool]:
        if action in ("enable", "home", "pause", "stop", "things", "state", "capabilities"):
            return action, {}, action in ("enable", "home", "pause", "stop")

        if action == "step":
            axis = str(params.get("axis", "")).lower()
            if axis not in ("x", "y", "z"):
                raise ValueError("axis 必须为 x / y / z")
            mm = int(_finite(params.get("mm"), "mm", lo=-20, hi=20))
            if abs(mm) in (1, 5, 10):
                return "step", {"axis": axis, "mm": mm}, True
            if abs(mm) == 20:
                st = self._call("state", {})
                tcp = ((st.get("state") or {}).get("tcp") or {}).get("xyz_mm") if st.get("ok") else None
                if not tcp or len(tcp) != 3:
                    raise ValueError("无法读取当前 TCP，不能执行 20 mm 步进")
                target = [float(v) for v in tcp]
                target["xyz".index(axis)] += float(mm)
                speed = _finite(params.get("speed", 15), "speed", lo=2, hi=30)
                args = {"xyz": [round(v, 2) for v in target], "speed": speed}
                if params.get("pitch") is not None:
                    args["pitch"] = _finite(params["pitch"], "pitch", lo=-180, hi=180)
                return "goto", args, True
            raise ValueError("步幅仅支持 ±1 / ±5 / ±10 / ±20 mm")

        if action == "goto":
            xyz_raw = params.get("xyz")
            if not isinstance(xyz_raw, list) or len(xyz_raw) != 3:
                raise ValueError("xyz 必须为 3 个数值 [X, Y, Z]")
            xyz = [_finite(xyz_raw[0], "X", lo=-500, hi=600),
                   _finite(xyz_raw[1], "Y", lo=-500, hi=500),
                   _finite(xyz_raw[2], "Z", lo=-50, hi=450)]
            speed = _finite(params.get("speed", 15), "speed", lo=2, hi=30)
            dry_run = bool(params.get("dry_run", False))
            cmd_args: dict = {"xyz": xyz, "speed": speed, "dry_run": dry_run}
            if params.get("pitch") not in (None, ""):
                cmd_args["pitch"] = _finite(params["pitch"], "pitch", lo=-180, hi=180)
            if params.get("roll") not in (None, ""):
                cmd_args["roll"] = _finite(params["roll"], "roll", lo=-180, hi=180)
            if params.get("grasp_yaw") not in (None, ""):
                cmd_args["grasp_yaw"] = _finite(params["grasp_yaw"], "grasp_yaw", lo=-180, hi=180)
            return "goto", cmd_args, not dry_run

        if action == "gripper":
            mode = str(params.get("mode", ""))
            if mode == "open":
                return "gripper", {"ratio": 1}, True
            if mode == "close":
                return "gripper", {"ratio": 0}, True
            if mode == "opening_mm":
                mm = _finite(params.get("value"), "opening_mm", lo=8, hi=50)
                return "gripper", {"opening_mm": mm}, True
            if mode == "ratio":
                ratio = _finite(params.get("value"), "ratio", lo=0.0, hi=1.0)
                return "gripper", {"ratio": ratio}, True
            raise ValueError("gripper.mode 须为 open / close / opening_mm / ratio")

        if action == "to_world":
            uv_raw = params.get("uv")
            if not isinstance(uv_raw, list) or len(uv_raw) != 2:
                raise ValueError("uv 必须为 [U, V]")
            uv = [_finite(uv_raw[0], "U", lo=0, hi=2000), _finite(uv_raw[1], "V", lo=0, hi=2000)]
            plane = _finite(params.get("plane_height_mm", 0), "plane_height_mm", lo=-50, hi=300)
            return "to-world", {
                "uv": uv,
                "camera": "top",
                "plane_height_mm": plane,
                "frame": "base_B",
            }, False

        if action == "to_pixel":
            xyz_raw = params.get("xyz")
            if not isinstance(xyz_raw, list) or len(xyz_raw) != 3:
                raise ValueError("xyz 必须为 [X, Y, Z]")
            xyz = [_finite(v, k) for v, k in zip(xyz_raw, ("X", "Y", "Z"))]
            return "to-pixel", {"xyz": xyz, "camera": "top", "frame": "base_B"}, False

        if action == "find":
            query = str(params.get("query", "")).strip()
            if not query or len(query) > 120:
                raise ValueError("请输入 1–120 字符的查找目标描述")
            return "find", {
                "query": query,
                "camera": "top",
                "save_overlay": True,
                "max_results": int(params.get("max_results", 5)),
            }, False

        if action == "measure":
            query = str(params.get("query", "")).strip()
            if not query or len(query) > 120:
                raise ValueError("请指定要测距的对象 ID 或名称")
            plane = _finite(params.get("plane_height_mm", 20), "plane_height_mm", lo=-50, hi=300)
            return "measure", {
                "query": query,
                "camera": "top",
                "plane_height_mm": plane,
                "frame": "base_B",
            }, False

        raise ValueError(f"未知操作：{action}")


def make_handler(workbench: Workbench, *, host_label: str = "127.0.0.1"):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def _local_only(self) -> bool:
            host = self.headers.get("Host", "")
            port = self.server.server_port
            return host in {f"127.0.0.1:{port}", f"localhost:{port}"}

        def _send(self, code: int, body: bytes, mime: str = "application/json; charset=utf-8", extra: dict | None = None):
            self.send_response(code)
            self.send_header("Content-Type", mime)
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header(
                "Content-Security-Policy",
                "default-src 'self'; connect-src 'self'; img-src 'self' data: blob:; "
                "style-src 'self'; script-src 'self'; base-uri 'none'; frame-ancestors 'none'",
            )
            if extra:
                for k, v in extra.items():
                    self.send_header(k, str(v))
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _send_json(self, code: int, data: dict):
            self._send(code, json.dumps(data, ensure_ascii=False).encode("utf-8"))

        def _stream_camera(self, role: str):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            last_seq = -1
            try:
                while True:
                    res = workbench.camera_feed.read_frame(role)
                    if res is None:
                        time.sleep(0.15)
                        continue
                    jpeg, meta = res
                    seq = meta.get("seq", 0)
                    if seq != last_seq or last_seq < 0:
                        last_seq = seq
                        header = (
                            b"--frame\r\n"
                            b"Content-Type: image/jpeg\r\n"
                            b"Content-Length: " + str(len(jpeg)).encode("ascii") + b"\r\n\r\n"
                        )
                        self.wfile.write(header + jpeg + b"\r\n")
                        self.wfile.flush()
                    time.sleep(0.065)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

        def do_GET(self):
            if not self._local_only():
                return self._send_json(403, {"ok": False, "error": "forbidden"})
            path = self.path.split("?", 1)[0]
            if path == "/api/config":
                return self._send_json(200, workbench.config_payload(host_label, self.server.server_port))
            if path == "/api/state":
                return self._send_json(200, workbench.snapshot())
            if path == "/api/overlay/top.jpg":
                data = workbench.latest_overlay_bytes()
                if data is None:
                    return self._send_json(404, {"ok": False, "error": "no overlay"})
                return self._send(200, data, "image/jpeg")
            if path.startswith("/api/camera/"):
                parts = path.strip("/").split("/")
                if len(parts) == 4 and parts[2] in ROLES:
                    role, leaf = parts[2], parts[3]
                    if leaf == "stream.mjpg":
                        return self._stream_camera(role)
                    if leaf == "frame.jpg":
                        res = workbench.camera_feed.read_frame(role)
                        if res is None:
                            return self._send_json(503, {"ok": False, "error": f"{role} frame unavailable"})
                        jpeg, meta = res
                        return self._send(
                            200,
                            jpeg,
                            "image/jpeg",
                            extra={
                                "X-Frame-Seq": meta.get("seq", 0),
                                "X-Frame-Age-Ms": meta.get("age_ms", -1),
                                "X-Frame-Rotation": meta.get("rotation", 0),
                            },
                        )
                return self._send_json(404, {"ok": False, "error": "not found"})
            if path in MIMES:
                filename, mime = MIMES[path]
                return self._send(200, (ASSETS / filename).read_bytes(), mime)
            return self._send_json(404, {"ok": False, "error": "not found"})

        def do_POST(self):
            if not self._local_only():
                return self._send_json(403, {"ok": False, "error": "forbidden"})
            path = self.path.split("?", 1)[0]
            if path != "/api/action":
                return self._send_json(404, {"ok": False, "error": "not found"})
            origin = self.headers.get("Origin")
            expected = f"http://{self.headers.get('Host', '')}"
            if self.headers.get("X-Workbench") != "1" or (origin and origin != expected):
                return self._send_json(403, {"ok": False, "error": "forbidden"})
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 32768:
                    raise ValueError("请求体大小无效")
                body = json.loads(self.rfile.read(length))
                if not isinstance(body, dict) or not isinstance(body.get("action"), str):
                    raise ValueError("请求体必须包含 action 字符串")
                code, resp = workbench.perform(body["action"], body.get("payload") or {})
                return self._send_json(code, resp)
            except (ValueError, json.JSONDecodeError) as exc:
                return self._send_json(400, {"ok": False, "code": "invalid_args", "error": str(exc)})
            except PermissionError as exc:
                return self._send_json(403, {"ok": False, "code": "forbidden", "error": str(exc)})

    return Handler


def open_chrome_app(url: str, *, width: int = 1440, height: int = 900) -> bool:
    if sys.platform == "darwin":
        try:
            subprocess.Popen(
                [
                    "open",
                    "-na",
                    "Google Chrome",
                    "--args",
                    f"--app={url}",
                    f"--window-size={width},{height}",
                    "--window-position=0,0",
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            return True
        except OSError:
            pass
    webbrowser.open(url)
    return False


@contextmanager
def _record_screen(path: Path, info: dict):
    """Best-effort macOS screen recorder via screencapture -x -v."""
    if sys.platform != "darwin" or not shutil.which("screencapture"):
        info["screen_video"] = {"error": "screencapture unavailable"}
        yield
        return
    proc = subprocess.Popen(
        ["screencapture", "-x", "-v", str(path)],
        stdin=subprocess.DEVNULL,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
    )
    try:
        yield
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=6)
            except subprocess.TimeoutExpired:
                proc.terminate()
                proc.wait(timeout=3)
        if path.is_file() and path.stat().st_size > 0:
            info["screen_video"] = {"file": path.name}
        else:
            err = ""
            if proc.stderr is not None:
                err = proc.stderr.read().decode("utf-8", errors="replace").strip()
            info["screen_video"] = {"error": err or "screen capture did not produce a file"}


def review_episode_video(folder: Path, info: dict, *, input_fn=input) -> None:
    """Prompt operator to keep (K) or delete (D) recorded episode videos."""
    video_files: list[Path] = []
    for stream in (info.get("videos") or {}).values():
        if isinstance(stream, dict) and stream.get("file"):
            video_files.append(folder / stream["file"])
    screen = info.get("screen_video")
    if isinstance(screen, dict) and screen.get("file"):
        video_files.append(folder / screen["file"])
    if not video_files:
        return

    print("本局录像已写入", folder, flush=True)
    while True:
        try:
            choice = input_fn("录像：K 保留 / D 直接删除（回车提交）：").strip().lower()
        except EOFError:
            return
        if choice in {"k", "keep"}:
            info["video_status"] = "kept"
            break
        if choice in {"d", "delete"}:
            for path in video_files:
                path.unlink(missing_ok=True)
            for stream in (info.get("videos") or {}).values():
                if isinstance(stream, dict):
                    stream.pop("file", None)
            if isinstance(screen, dict):
                screen.pop("file", None)
            info["video_status"] = "deleted"
            break
    _save_json(folder / "summary.json", info)


def _save_json(path: Path, data: dict) -> None:
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    tmp.replace(path)


def _capture_top_snapshot(wb: Workbench, dest: Path) -> bool:
    frame = wb.camera_feed.read_frame("top")
    if frame is None:
        return False
    dest.write_bytes(frame[0])
    return True


def _interactive_record_loop(wb: Workbench, *, record_screen_flag: bool = False) -> None:
    from eai_robot.harness.eval.video import record_rollout

    idx = 0
    print(
        "\n=== Rollout 录像模式已就绪 ===\n"
        "按回车开始录一局（top.mp4 + wrist.mp4 + events.jsonl"
        + (" + screen.mov" if record_screen_flag else "")
        + "），输入 q 退出。\n",
        flush=True,
    )
    while True:
        try:
            cmd = input(f"按回车开始录制第 {idx + 1} 局（q 退出）：").strip().lower()
        except (EOFError, KeyboardInterrupt):
            print("", flush=True)
            return
        if cmd in {"q", "quit", "exit"}:
            return

        idx += 1
        ep_dir = wb.log_dir / f"{idx:02d}-gui-{wb.profile}-{time.time_ns()}"
        ep_dir.mkdir(parents=True, exist_ok=True)
        info: dict = {
            "episode": idx,
            "engine": "gui",
            "profile": wb.profile,
            "eval_mode": wb.eval_mode,
            "build": wb.build,
            "status": "recording",
        }
        _capture_top_snapshot(wb, ep_dir / "initial.jpg")
        wb.begin_episode(ep_dir)
        _save_json(ep_dir / "summary.json", info)
        try:
            with ExitStack() as stack:
                stack.enter_context(record_rollout(ep_dir, info))
                if record_screen_flag:
                    stack.enter_context(_record_screen(ep_dir / "screen.mov", info))
                print(f"● 正在录制第 {idx} 局 -> {ep_dir}", flush=True)
                try:
                    input("  完成后按回车结束录制（Ctrl+C 也可立即收尾）：")
                except KeyboardInterrupt:
                    print("\n收到中断，正在收尾录像…", flush=True)
        except Exception as exc:
            info["record_error"] = str(exc)
            print(f"录像异常：{exc}", flush=True)
        finally:
            stats = wb.end_episode()
            _capture_top_snapshot(wb, ep_dir / "final.jpg")
            info.update(status="completed", **stats)
            _save_json(ep_dir / "summary.json", info)

        review_episode_video(ep_dir, info)
        try:
            grade = input("评分：S 成功 / F 失败 / I 无效 / 回车跳过：").strip().lower()
        except (EOFError, KeyboardInterrupt):
            print("", flush=True)
            return
        if grade in {"s", "f", "i"}:
            info["grade"] = grade
            info["success"] = {"s": True, "f": False, "i": None}[grade]
            _save_json(ep_dir / "summary.json", info)


def run_server(
    *,
    host: str = "127.0.0.1",
    port: int = 8765,
    profile: str = "tools",
    eval_mode: bool = False,
    log_dir: Path | None = None,
    auto_lease: bool = True,
    open_app: bool = False,
    record: bool = False,
    record_screen: bool = False,
) -> int:
    if host not in ("127.0.0.1", "localhost"):
        raise ValueError("workbench server only binds to localhost / 127.0.0.1")
    wb = Workbench(
        profile=profile,
        eval_mode=eval_mode,
        log_dir=log_dir,
        auto_lease=auto_lease,
    )
    wb.start()
    httpd = ThreadingHTTPServer((host, port), make_handler(wb, host_label=host))
    actual_port = httpd.server_port
    url = f"http://{host}:{actual_port}"
    print(
        f"SO-101 Workbench [{profile}{' · EVAL' if eval_mode else ''}{' · REC' if record else ''}] -> {url}\n"
        f"Log dir: {wb.log_dir}",
        flush=True,
    )
    if open_app:
        open_chrome_app(url)

    def _shutdown(*_):
        threading.Thread(target=httpd.shutdown, daemon=True).start()

    if record:
        server_thread = threading.Thread(
            target=httpd.serve_forever, kwargs={"poll_interval": 0.25}, name="workbench-http", daemon=True
        )
        server_thread.start()
        try:
            _interactive_record_loop(wb, record_screen_flag=record_screen)
        finally:
            httpd.shutdown()
            server_thread.join(timeout=3)
            httpd.server_close()
            wb.close()
        return 0

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, _shutdown)
    try:
        httpd.serve_forever(poll_interval=0.25)
    finally:
        httpd.server_close()
        wb.close()
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="SO-101 single-screen workbench GUI (shares ./robot serve)")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--profile", choices=PROFILES, default="tools", help="Capability profile (default: tools)")
    parser.add_argument("--eval-mode", action="store_true", help="Lock out torque release and log session for CUA eval")
    parser.add_argument("--log-dir", type=Path, default=None)
    parser.add_argument("--no-lease", action="store_true", help="Start read-only without auto-acquiring arm lease")
    parser.add_argument("--open-app", action="store_true", help="Open Chrome --app 1440x900 standalone window")
    parser.add_argument("--record", action="store_true", help="Interactive terminal Enter-to-record rollout MP4s + events")
    parser.add_argument("--record-screen", action="store_true", help="With --record, also capture macOS screen.mov")
    args = parser.parse_args(argv)
    if args.record_screen and not args.record:
        parser.error("--record-screen requires --record")
    return run_server(
        host=args.host,
        port=args.port,
        profile=args.profile,
        eval_mode=args.eval_mode,
        log_dir=args.log_dir,
        auto_lease=not args.no_lease,
        open_app=args.open_app,
        record=args.record,
        record_screen=args.record_screen,
    )


if __name__ == "__main__":
    raise SystemExit(main())
