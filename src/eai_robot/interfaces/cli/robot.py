"""Robot Use Agent CLI: JSON-first for agents, --human and console for operators."""
import argparse
import json
import os
import shlex
import signal
import sys
from threading import Event, Lock, Thread
import time

from eai_robot.runtime import arm_broker as arm
from eai_robot.runtime import camera_broker as cameras

MOTION_COMMANDS = {"goto", "gripper", "home", "enable", "step", "execute", "jog", "joint", "run-policy"}

HELP_TEXT = """Robot Use Agent CLI.
Default output is single-line JSON (Agent mode).
Use -H/--human for readable output, or ./robot console for interactive testing.

Observation (read-only, no lease):
  capabilities           Workstation cameras, perception backends, and broker status
  state                  Connection, joints, torque, TCP, and lease status
  look <top|wrist>       Save fresh JPEG and return path + metadata
  cameras                Check camera broker status
  find <query> [opts]    Detect objects in a fresh camera frame (caches object_id)
  segment [opts]         Segment one object by --prompt, --point U V, or --box X Y W H
  things                 List unexpired object_ids cached by find/segment
  measure <id|query>     Project cached object_id or fresh query onto a known plane
  to-world U V [opts]    Project pixel to calibrated base_B/mat coordinates (mm)
  to-pixel X Y Z [opts]  Project calibrated coordinates (mm) to camera pixel

Lease (env RUA_LEASE holds lease JSON):
  acquire <holder>       Acquire motion lease (fails if held or blocked)
  heartbeat              Renew current lease deadline
  release                Release lease while keeping current HOLD/torque

Motion (requires lease; run enable first):
  enable                 Hold measured pose with torque
  home                   Return B arm to Ready pose (empty gripper)
  goto X Y Z [opts]      Move B arm TCP in base_B mm (line or joint path)
  gripper <opts>         Open, close, or set ratio / opening_mm
  step <x|y|z> <mm>      Relative TCP nudge (-10, -5, -1, 1, 5, 10 mm)
  run-policy [opts]      Run a learned policy (ACT/VLA) under the active Broker lease
  pause                  Interrupt motion and hold position with torque
  stop                   Interrupt and release torque (support the arm)

Low-level / debug:
  raw <cmd>              Legacy low-level broker commands: jog, joint, plan, execute

Operator & human sessions:
  serve --arm <arm>      Start Arm Broker daemon (operator terminal)
  console                Interactive human test shell (auto-lease + auto-heartbeat)
"""

EPILOG_TEXT = """Standalone tools (separate processes; keyboard/reset/preview open hardware directly):
  ./robot watch          View live dual-camera feed without touching hardware
  ./robot preview        Direct camera preview (exclusive camera lock)
  ./robot camera         Standalone Camera Broker daemon and query CLI
  ./robot record         Record top-view video from Camera Broker
  ./robot tools          Stdio MCP server for read-only camera observations
  ./robot keyboard       Direct keyboard teleop (exclusive serial port)
  ./robot reset          Direct B-arm Ready reset (exclusive serial port)
"""

CONSOLE_HELP = """Console commands:
  state | look <top|wrist> | cameras
  enable | home | goto X Y Z [--pitch P] [--roll R|--grasp-yaw Y] [--path line|joint] [--speed S]
  gripper (--open|--close|--ratio R|--opening-mm MM) | step <x|y|z> <mm>
  pause | stop | raw <jog|joint|plan|execute> ...
  acquire [holder] | release | heartbeat | use <lease_json>
  json (toggle raw JSON output) | help | quit
"""

HUMAN_HINTS = {
    "broker_offline": "先在操作者终端运行 ./robot serve --arm arm_02",
    "lease_missing": "先运行 ./robot acquire <name> 并设置 RUA_LEASE，或改用 ./robot console",
    "lease_revoked": "租约已过期或被接管；在 serve 终端输入 unlock 后重新 acquire，或输入 takeover <name>",
    "motion_blocked": "运动已锁定；在 serve 终端输入 unlock（解锁后可重新 acquire）或 takeover <name>",
    "lease_held": "当前由其他控制端持有租约；等待其 release，或在 serve 终端输入 takeover <name>",
    "not_enabled": "先执行 enable 上电保持当前姿态",
    "device_fault": "硬件故障已锁定；托稳机械臂后在 serve 终端输入 x 释放扭矩，确认零扭矩后重启 serve",
    "busy": "当前有动作在执行；等待完成或发送 pause 中断",
    "not_reached": "末端未在容差内到位，机械臂已保持当前姿态（未锁死），可查看 state 或重试",
    "timeout": "动作超时，已请求保持姿态；先执行 state 确认状态，不要盲目重试",
}

CONSOLE_HINTS = {
    "broker_offline": "先在操作者终端运行 ./robot serve --arm arm_02",
    "lease_missing": "输入 acquire 获取租约，或输入 use <takeover_json> 接入已有租约",
    "lease_revoked": "租约已失效；在 serve 终端输入 unlock 后在此输入 acquire，或输入 use <takeover_json>",
    "motion_blocked": "运动已锁定；在 serve 终端输入 unlock 后在此输入 acquire，或输入 use <takeover_json>",
    "lease_held": "当前由其他控制端持有；等待释放，或在 serve 终端输入 unlock / takeover",
    "not_enabled": "先输入 enable 上电保持当前姿态",
    "device_fault": "硬件故障已锁定；托稳机械臂后在 serve 终端输入 x 释放扭矩，确认零扭矩后重启 serve",
    "busy": "当前有动作在执行；等待完成或输入 pause 中断",
    "not_reached": "末端未在容差内到位，机械臂已保持当前姿态（未锁死），可输入 state 查看或直接重试",
    "timeout": "动作超时，已请求保持姿态；先输入 state 确认状态",
}


class _RootArgumentParser(argparse.ArgumentParser):
    def format_help(self):
        return (f"usage: {self.prog} [-h] [-H] <command> [args ...]\n\n"
                f"{HELP_TEXT}\n"
                f"Options:\n"
                f"  -h, --help             Show this help message (use ./robot <cmd> --help for details)\n"
                f"  -H, --human            Human-readable output with recovery hints (default: JSON)\n\n"
                f"{EPILOG_TEXT}")


class _ConsoleArgumentParser(argparse.ArgumentParser):
    def error(self, message):
        raise ValueError(message)

    def exit(self, status=0, message=None):
        if message:
            raise ValueError(message.strip())
        raise ValueError("")


def _add_robot_commands(commands, *, include_session=True, parser_cls=argparse.ArgumentParser):
    if include_session:
        owner = commands.add_parser("serve", help="Start Arm Broker daemon (operator terminal)")
        owner.add_argument("--arm", required=True, choices=("arm_01", "arm_02"))
        owner.add_argument("--profile", help="Optional workstation profile TOML")
        owner.add_argument("--cameras", action="store_true", help="Also own the two external cameras")
        owner.add_argument("--lease-ttl", type=float, default=arm.DEFAULT_LEASE_TTL,
                           help=f"Motion lease idle TTL in seconds (default: {arm.DEFAULT_LEASE_TTL})")

        console = commands.add_parser("console", help="Interactive human test shell (auto-lease + auto-heartbeat)")
        console.add_argument("--holder", default="operator", help="Lease holder name (default: operator)")
        console.add_argument("--heartbeat", type=float, default=15.0,
                             help="Auto-heartbeat interval in seconds (default: 15)")
        console.add_argument("--readonly", action="store_true", help="Start without acquiring a lease")
        console.add_argument("--json", action="store_true", help="Print raw JSON replies inside console")

    # Observation & Perception
    cap_cmd = commands.add_parser("capabilities", help="Report workstation cameras, perception backends, and broker status")
    cap_cmd.add_argument("--endpoint", default=None, help="Optional SAM 3 HTTP endpoint (or set RUA_PERCEPTION_ENDPOINT)")
    commands.add_parser("state", help="Read connection, joints, torque, TCP, and lease status")
    commands.add_parser("look", help="Save fresh JPEG and return path + metadata").add_argument(
        "role", choices=cameras.ROLES)
    commands.add_parser("cameras", help="Check camera broker status")

    find_cmd = commands.add_parser("find", help="Detect objects in a fresh camera frame")
    find_cmd.add_argument("query", help="Target description (e.g. 'blue cube', 'white box', 'aruco')")
    find_cmd.add_argument("--camera", choices=cameras.ROLES, default="top")
    find_cmd.add_argument("--backend", default=None, help="Perception backend name (default: auto)")
    find_cmd.add_argument("--endpoint", default=None, help="Optional SAM 3 HTTP endpoint (or RUA_PERCEPTION_ENDPOINT)")
    find_cmd.add_argument("--max-results", type=int, default=5)
    find_cmd.add_argument("--save-overlay", action="store_true",
                          help="Save annotated JPEG overlay and include its path")

    seg_cmd = commands.add_parser("segment", help="Segment one object by text, point, or box prompt")
    seg_cmd.add_argument("--prompt", default=None, help="Text description (e.g. 'blue cube')")
    seg_cmd.add_argument("--point", nargs=2, type=float, metavar=("U", "V"), default=None,
                         help="Display-frame pixel prompt (U V)")
    seg_cmd.add_argument("--box", nargs=4, type=float, metavar=("X", "Y", "W", "H"), default=None,
                         help="Display-frame box prompt (X Y W H)")
    seg_cmd.add_argument("--camera", choices=cameras.ROLES, default="top")
    seg_cmd.add_argument("--backend", default=None, help="Perception backend name (default: auto)")
    seg_cmd.add_argument("--endpoint", default=None, help="Optional SAM 3 HTTP endpoint (or RUA_PERCEPTION_ENDPOINT)")
    seg_cmd.add_argument("--save-overlay", action="store_true",
                         help="Save annotated JPEG overlay and include its path")

    commands.add_parser("things", help="List unexpired object_ids cached by find/segment")

    measure_cmd = commands.add_parser("measure", help="Project cached object_id or fresh query onto a known height plane")
    measure_cmd.add_argument("query", help="Cached object_id (e.g. obj_1) or target description")
    measure_cmd.add_argument("--camera", choices=cameras.ROLES, default="top")
    measure_cmd.add_argument("--plane-height-mm", type=float, default=None,
                             help="Known plane height above surface in mm (default: 0 = surface)")
    measure_cmd.add_argument("--surface", default="mat")
    measure_cmd.add_argument("--frame", default="base_B")
    measure_cmd.add_argument("--backend", default=None)
    measure_cmd.add_argument("--endpoint", default=None, help="Optional SAM 3 HTTP endpoint (or RUA_PERCEPTION_ENDPOINT)")

    to_world_cmd = commands.add_parser("to-world", help="Project pixel (U V) to calibrated world mm")
    to_world_cmd.add_argument("uv", nargs=2, type=float, metavar=("U", "V"))
    to_world_cmd.add_argument("--camera", choices=cameras.ROLES, default="top")
    to_world_cmd.add_argument("--plane-height-mm", type=float, default=None)
    to_world_cmd.add_argument("--surface", default="mat")
    to_world_cmd.add_argument("--frame", default="base_B")

    to_pixel_cmd = commands.add_parser("to-pixel", help="Project world mm (X Y Z) to camera pixel")
    to_pixel_cmd.add_argument("xyz", nargs=3, type=float, metavar=("X", "Y", "Z"))
    to_pixel_cmd.add_argument("--camera", choices=cameras.ROLES, default="top")
    to_pixel_cmd.add_argument("--frame", default="base_B")

    # Lease
    acq = commands.add_parser("acquire", help="Acquire motion lease")
    if include_session:
        acq.add_argument("holder", help="Caller identifier (e.g. agent, operator)")
    else:
        acq.add_argument("holder", nargs="?", default=None, help="Caller identifier")
    commands.add_parser("heartbeat", help="Renew current motion lease deadline")
    commands.add_parser("release", help="Release motion lease while keeping HOLD/torque")

    # Motion
    commands.add_parser("enable", help="Hold measured pose with torque")
    commands.add_parser("home", help="Return B arm to Ready pose (empty gripper)")

    rp = commands.add_parser("run-policy", help="Run a learned policy (ACT/VLA) under the active Broker lease")
    rp.add_argument("--task", required=True, help="Task instruction (e.g. 'Put the blue cube in the box.')")
    rp.add_argument("--seconds", dest="duration_s", type=float, default=25.0,
                    help="Rollout duration in seconds, (0, 60] (default: 25)")
    rp.add_argument("--manifest", default=None, help="Frozen policy manifest path (default: B-arm ACT 10k)")
    rp.add_argument("--limits", default=None, help="Pilot step limits JSON (default: configs/policy/b-pilot-limits.local.json)")
    rp.add_argument("--chunk-steps", type=int, default=30, help="Actions executed per chunk (default: 30)")
    rp.add_argument("--prefetch-steps", type=int, default=2, help="ACT async prefetch lead steps (default: 2)")
    rp.add_argument("--device", choices=("mps", "cpu", "cuda"), default="mps", help="Local inference device (default: mps)")
    rp.add_argument("--remote", default=None, help="Optional remote VLA HTTP server URL")
    rp.add_argument("--output", default=None, help="Optional rollout output directory")

    goto = commands.add_parser("goto", help="Move B arm TCP in base_B mm")
    goto.add_argument("xyz", nargs=3, type=float, metavar=("X", "Y", "Z"), help="Target position in base_B mm")
    goto.add_argument("--pitch", type=float, help="Tool pitch in degrees (90 = straight down)")
    rotation = goto.add_mutually_exclusive_group()
    rotation.add_argument("--roll", type=float, help="Tool roll in degrees")
    rotation.add_argument("--grasp-yaw", type=float, help="Table-plane grasp yaw in degrees")
    goto.add_argument("--path", choices=("line", "joint"), default="line", help="Path mode (default: line)")
    goto.add_argument("--speed", type=float, default=10, help="Speed in mm/s (2..30, default: 10)")
    goto.add_argument("--tcp", choices=("grasp_center", "fixed_finger_tip", "gripper_frame_link"),
                      default="grasp_center",
                      help="Target TCP frame (default: grasp_center)")
    goto.add_argument("--dry-run", action="store_true",
                      help="Check reachability via Broker preview without moving the arm")

    gripper = commands.add_parser("gripper", help="Move B arm gripper (open, close, ratio, or opening_mm)")
    grip = gripper.add_mutually_exclusive_group(required=True)
    grip.add_argument("--opening-mm", type=float, default=argparse.SUPPRESS, help="Calibrated opening in mm")
    grip.add_argument("--ratio", type=float, default=argparse.SUPPRESS, help="Normalized opening (0..1)")
    grip.add_argument("--open", dest="ratio", action="store_const", const=1, default=argparse.SUPPRESS,
                      help="Open gripper fully")
    grip.add_argument("--close", dest="ratio", action="store_const", const=0, default=argparse.SUPPRESS,
                      help="Close gripper fully")

    step = commands.add_parser("step", help="Relative TCP nudge in base frame (mm)")
    step.add_argument("axis", choices=("x", "y", "z"))
    step.add_argument("mm", type=int, choices=(-10, -5, -1, 1, 5, 10))

    commands.add_parser("pause", help="Interrupt motion and hold position with torque")
    commands.add_parser("stop", help="Interrupt and release torque (support the arm)")

    # Low-level / legacy debug commands
    raw = commands.add_parser("raw", help="Low-level broker debug commands (jog, joint, plan, execute)")
    raw_cmds = raw.add_subparsers(dest="raw_command", required=True, metavar="<raw_cmd>", parser_class=parser_cls)
    jog = raw_cmds.add_parser("jog", help="Relative joint motion in encoder counts (-5 or 5)")
    jog.add_argument("joint", choices=arm.JOINTS)
    jog.add_argument("delta", type=int, choices=(-5, 5))
    joint = raw_cmds.add_parser("joint", help="Set one joint to a calibrated travel percentage (0..100)")
    joint.add_argument("joint", choices=arm.JOINTS)
    joint.add_argument("percent", type=float)
    plan = raw_cmds.add_parser("plan", help="Preview absolute TCP path in base mm; no collision check")
    plan.add_argument("xyz", type=float, nargs=3, metavar=("X", "Y", "Z"))
    plan.add_argument("--speed", type=float, default=10)
    raw_cmds.add_parser("execute", help="Execute a fresh reachable preview").add_argument("preview_id")


def parser():
    cli = _RootArgumentParser(
        prog="./robot",
        description=HELP_TEXT,
        epilog=EPILOG_TEXT,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    cli.add_argument("-H", "--human", action="store_true",
                     help="Format output for human reading with recovery hints (default: JSON)")
    commands = cli.add_subparsers(dest="command", required=True, metavar="<command>")
    _add_robot_commands(commands, include_session=True)
    return cli


def _console_parser():
    cli = _ConsoleArgumentParser(prog="", add_help=False)
    commands = cli.add_subparsers(dest="command", required=True, parser_class=_ConsoleArgumentParser)
    _add_robot_commands(commands, include_session=False, parser_cls=_ConsoleArgumentParser)
    return cli


def parse_lease(raw):
    if raw is None or not str(raw).strip() or str(raw).strip() == "null":
        return None
    try:
        data = json.loads(raw)
    except json.JSONDecodeError as exc:
        raise ValueError(f"invalid RUA_LEASE JSON: {exc.msg}") from exc
    if data is None:
        return None
    if isinstance(data, dict) and isinstance(data.get("lease"), dict):
        data = data["lease"]
    if not isinstance(data, dict):
        raise ValueError("RUA_LEASE must be a JSON object")
    return data


def _format_ownership(ownership):
    if not isinstance(ownership, dict):
        return "unknown"
    if ownership.get("faulted"):
        return "FAULTED"
    if ownership.get("holder"):
        rem = ownership.get("remaining_s")
        ttl = ownership.get("ttl_s")
        rem_text = f"{rem:.0f}/{ttl:.0f}s" if rem is not None and ttl is not None else "?"
        return f"{ownership['holder']}#{ownership.get('lease_id')} ({rem_text})"
    if ownership.get("blocked"):
        return "BLOCKED (need serve unlock/takeover)"
    return "none"


def _extract_xyz(tcp):
    if isinstance(tcp, dict):
        xyz = tcp.get("xyz_mm")
        return xyz if isinstance(xyz, (list, tuple)) and len(xyz) == 3 else None
    if isinstance(tcp, (list, tuple)) and len(tcp) == 3:
        return tcp
    return None


def _format_endpoint(endpoint):
    if not isinstance(endpoint, dict):
        return None
    err = endpoint.get("error_mm")
    measured = endpoint.get("measured_mm")
    target = endpoint.get("target_mm")
    err_s = f"{err:.1f}mm" if isinstance(err, (int, float)) else "-"
    j_err = endpoint.get("max_joint_err_counts")
    j_s = f", max_joint={j_err}ct" if isinstance(j_err, (int, float)) else ""
    trims = endpoint.get("trims")
    t_s = f", trims={trims}" if isinstance(trims, int) else ""
    parts = [f"endpoint: err={err_s}{j_s}{t_s}"]
    if isinstance(target, (list, tuple)) and len(target) == 3:
        parts.append(f"target=({target[0]:.1f},{target[1]:.1f},{target[2]:.1f})")
    if isinstance(measured, (list, tuple)) and len(measured) == 3:
        parts.append(f"measured=({measured[0]:.1f},{measured[1]:.1f},{measured[2]:.1f})")
    return " | ".join(parts)


def format_human(command, result, *, in_console=False):
    if not result.get("ok"):
        code = result.get("code", "error")
        lines = [f"[FAIL {code}] {result.get('error', 'unknown error')}"]
        state = result.get("state")
        if isinstance(state, dict):
            ep = _format_endpoint(state.get("last_endpoint"))
            if ep:
                lines.append(ep)
        hints = CONSOLE_HINTS if in_console else HUMAN_HINTS
        if code in hints:
            lines.append(f"提示: {hints[code]}")
        return "\n".join(lines)

    if command == "acquire":
        lease = result["lease"]
        lines = [f"[OK] lease #{lease['lease_id']} holder={lease['holder']} run={lease['run'][:8]}"]
        if not in_console:
            lines.append(f"export RUA_LEASE='{json.dumps(lease, ensure_ascii=False)}'")
        return "\n".join(lines)
    if command == "heartbeat":
        return "[OK] heartbeat renewed"
    if command == "release":
        return "[OK] lease released (torque unchanged)"
    if command == "look":
        return (f"[OK] {result['role']} seq={result['seq']} "
                f"{result['width']}x{result['height']} rot={result['rotation']}deg "
                f"age={result['age_ms']}ms -> {result['path']}")
    if command == "cameras":
        parts = [f"[OK] cameras pid={result.get('pid')} run={str(result.get('run', ''))[:8]}"]
        for role, stats in (result.get("stats") or {}).items():
            parts.append(f"  {role}: seq={stats.get('seq')} fps={stats.get('fps')} age={stats.get('age_ms')}ms")
        return "\n".join(parts)

    state = result.get("state")
    if isinstance(state, dict):
        torque = "ON" if state.get("torque") else "OFF"
        enabled = "YES" if state.get("enabled") else "NO"
        lease_text = _format_ownership(state.get("ownership"))
        lines = [
            f"[OK] {result.get('arm', '?')} | motion={state.get('motion')} | "
            f"torque={torque} | enabled={enabled} | lease={lease_text}"
        ]
        xyz = _extract_xyz(state.get("tcp"))
        if xyz:
            err_mm = state.get("current_hold_or_command_error_mm")
            err_deg = state.get("joint_error_deg")
            age = state.get("feedback_age_ms")
            err_mm_s = f"{err_mm:.1f}mm" if isinstance(err_mm, (int, float)) else "-"
            err_deg_s = f"{err_deg:.1f}deg" if isinstance(err_deg, (int, float)) else "-"
            age_s = f"{age}ms" if age is not None else "-"
            lines.append(f"TCP: ({xyz[0]:.1f}, {xyz[1]:.1f}, {xyz[2]:.1f}) mm | "
                         f"err={err_mm_s} / {err_deg_s} | age={age_s}")
        if command != "state":
            ep = _format_endpoint(state.get("last_endpoint"))
            if ep:
                lines.append(ep)
        if command == "state":
            for joint in state.get("joints") or ():
                ratio = joint.get("ratio")
                ratio_s = f"{ratio * 100:5.1f}%" if isinstance(ratio, (int, float)) else "    - "
                volt = joint.get("voltage")
                volt_s = f"{volt:4.1f}V" if isinstance(volt, (int, float)) else "   - "
                tq = "ON " if joint.get("torque") else "OFF"
                lines.append(f"  {joint['name']:<14} raw={joint['raw']:4d}  {ratio_s}  "
                             f"{volt_s}  T={tq}  st={joint['status']}")
        return "\n".join(lines)

    return json.dumps(result, ensure_ascii=False, allow_nan=False)


_THINGS_TTL_S = 60.0
_THINGS_MAX = 64


def _make_perception(endpoint=None, existing=None):
    if existing is not None:
        return existing
    from eai_robot.perception.client import (
        HttpPerceptionClient,
        resolve_perception_endpoint,
        resolve_perception_timeout_s,
    )
    from eai_robot.perception.service import PerceptionService
    url = resolve_perception_endpoint(endpoint)
    if url:
        client = HttpPerceptionClient(url, name="sam3", timeout_s=resolve_perception_timeout_s())
        return PerceptionService(backends={"sam3": client}, default_detector="sam3", default_segmenter="sam3")
    return PerceptionService()


def _things_store_path(things_path=None):
    return things_path if things_path is not None else (cameras.DIRECTORY / "cli-things.json")


def _read_things_raw(store_path):
    if not store_path.is_file():
        return {"next_id": 1, "items": {}}
    try:
        data = json.loads(store_path.read_text(encoding="utf-8"))
        if isinstance(data, dict) and isinstance(data.get("items"), dict):
            return data
    except (OSError, json.JSONDecodeError):
        pass
    return {"next_id": 1, "items": {}}


def _save_things(store_path, detections, obs_meta):
    """Persist CLI detections (including mask_rle off-stdout) with a 60s wall-clock TTL."""
    from eai_robot.perception.contracts import encode_mask_rle
    now = time.time()
    store = _read_things_raw(store_path)
    items = {
        oid: entry for oid, entry in store["items"].items()
        if now - float(entry.get("stored_at", 0.0)) <= _THINGS_TTL_S
    }
    next_id = int(store.get("next_id", 1))
    saved = []
    for det in detections:
        oid = f"obj_{next_id}"
        next_id += 1
        desc = det.describe()
        desc["object_id"] = oid
        entry = {
            "object_id": oid,
            "stored_at": now,
            "detection": desc,
            "frame": {
                "run": obs_meta["run"],
                "role": obs_meta["role"],
                "seq": int(obs_meta["seq"]),
                "width": int(obs_meta["width"]),
                "height": int(obs_meta["height"]),
                "rotation": int(obs_meta["rotation"]),
                "monotonic": float(obs_meta["monotonic"]),
            },
        }
        if det.mask is not None:
            entry["mask_rle"] = encode_mask_rle(det.mask)
        items[oid] = entry
        saved.append(desc)
    while len(items) > _THINGS_MAX:
        oldest = next(iter(items))
        del items[oldest]
    store_path.parent.mkdir(parents=True, exist_ok=True)
    cameras.atomic(store_path, json.dumps({"next_id": next_id, "items": items}, ensure_ascii=False).encode("utf-8"))
    return saved


def _list_things(store_path):
    now = time.time()
    store = _read_things_raw(store_path)
    active = {}
    for oid, entry in store["items"].items():
        age = now - float(entry.get("stored_at", 0.0))
        if 0.0 <= age <= _THINGS_TTL_S:
            active[oid] = {**entry["detection"], "age_s": round(age, 2)}
    return active


def _load_thing(store_path, object_id):
    from eai_robot.perception.contracts import Detection, decode_mask_rle
    from eai_robot.robot import CameraObservation
    store = _read_things_raw(store_path)
    entry = store["items"].get(object_id)
    if entry is None:
        return None
    age = time.time() - float(entry.get("stored_at", 0.0))
    if age < 0.0 or age > _THINGS_TTL_S:
        raise RuntimeError(f"stale_object: cached {object_id!r} expired ({age:.1f}s > {_THINGS_TTL_S:.0f}s)")
    d = entry["detection"]
    f = entry["frame"]
    mask = decode_mask_rle(entry["mask_rle"]) if entry.get("mask_rle") is not None else None
    det = Detection(
        box_px=tuple(d["box_px"]),
        score=float(d["score"]),
        label=str(d["label"]),
        mask=mask,
        object_id=object_id,
        camera=f["role"],
        frame_id=(f["run"], int(f["seq"])),
        rotation_deg=int(f["rotation"]),
        captured_at=float(f["monotonic"]),
        backend=d.get("backend"),
    )
    obs = CameraObservation(
        jpeg=b"",
        captured_at=float(f["monotonic"]),
        width=int(f["width"]),
        height=int(f["height"]),
        rotation_deg=int(f["rotation"]),
        role=f["role"],
        run=f["run"],
        sequence=int(f["seq"]),
    )
    return det, obs


def _camera_rotation(role, *, camera_status=None):
    """Resolve displayed-view rotation (degrees) for ``role`` consistently with look/find/measure."""
    if camera_status is not None:
        try:
            state = camera_status()
            cam = (state.get("cameras") or {}).get(role) if isinstance(state, dict) else None
            if isinstance(cam, dict) and "rotation" in cam:
                return int(cam["rotation"]) % 360
        except Exception:
            pass
    try:
        from eai_robot.config import load_config
        from eai_robot.runtime.camera_broker import view_rotation

        return int(view_rotation(load_config(), role)) % 360
    except Exception:
        pass
    return 0


def dispatch(command, options, *, lease=None, broker_request=None,
             camera_status=None, camera_observer=None, perception_service=None,
             workstation=None, things_path=None):
    action = command
    args = dict(options)
    if command == "raw":
        action = args.pop("raw_command")
    req = broker_request or arm.request
    cam_status = camera_status or cameras.status
    store_path = _things_store_path(things_path)
    try:
        if action == "cameras":
            return dict(ok=True, **cam_status())
        if action == "capabilities":
            from eai_robot.calibration.workstation import load_workstation
            station = workstation or load_workstation()
            perc = _make_perception(args.get("endpoint"), perception_service)
            cams = {}
            for name in station.cameras:
                spec = station.camera(name)
                cams[name] = {
                    "status": getattr(spec, "status", "unknown"),
                    "allow_world_measurement": getattr(spec, "allow_world_measurement", True),
                    "width": spec.width,
                    "height": spec.height,
                    "rotation_deg": _camera_rotation(name, camera_status=cam_status),
                }
            return {
                "ok": True,
                "workspace_id": station.workspace_id,
                "cameras": cams,
                "perception": perc.describe(),
            }
        if action == "things":
            return {"ok": True, "things": _list_things(store_path)}
        if action == "look":
            role = args["role"]
            observer = camera_observer or cameras.Observer()
            data, meta = observer.read(role)
            path = cameras.DIRECTORY / f"{role}-{meta['run']}-{meta['seq']}.jpg"
            if not path.exists():
                cameras.atomic(path, data)
            return dict(ok=True, path=str(path), age_ms=round((time.monotonic() - meta["monotonic"]) * 1000), **meta)
        if action == "segment":
            from eai_robot.perception.service import annotate_detections, decode_observation_rgb
            from eai_robot.robot import CameraObservation
            if args.get("prompt") is None and args.get("point") is None and args.get("box") is None:
                raise ValueError("segment requires --prompt, --point U V, or --box X Y W H")
            role = args["camera"]
            observer = camera_observer or cameras.Observer()
            jpeg, meta = observer.read(role)
            obs = CameraObservation(jpeg, meta["monotonic"], meta["width"], meta["height"],
                                    meta["rotation"], role, meta["run"], meta["seq"])
            perc = _make_perception(args.get("endpoint"), perception_service)
            hit = perc.segment(
                args.get("prompt"),
                observation=obs,
                point_px=tuple(args["point"]) if args.get("point") is not None else None,
                box_px=tuple(args["box"]) if args.get("box") is not None else None,
                backend=args.get("backend"),
            )
            if hit is None:
                return {"ok": False, "code": "not_found", "error": "no object matched segment prompt"}
            saved = _save_things(store_path, [hit], meta)
            reply = {
                "ok": True,
                "camera": role,
                "frame_id": [meta["run"], meta["seq"]],
                "detection": saved[0],
            }
            if args.get("save_overlay"):
                labeled = [hit.with_context(object_id=saved[0]["object_id"])]
                overlay_bytes = annotate_detections(decode_observation_rgb(obs), labeled)
                overlay_path = cameras.DIRECTORY / f"overlay-seg-{role}-{meta['run']}-{meta['seq']}.jpg"
                cameras.atomic(overlay_path, overlay_bytes)
                reply["overlay_path"] = str(overlay_path)
            return reply
        if action in ("find", "measure"):
            from eai_robot.calibration.workstation import load_workstation
            from eai_robot.perception.service import annotate_detections, decode_observation_rgb
            from eai_robot.robot import CameraObservation
            perc = _make_perception(args.get("endpoint"), perception_service)
            if action == "measure":
                cached = _load_thing(store_path, args["query"])
                if cached is not None:
                    det, obs = cached
                    station = workstation or load_workstation()
                    measurement = perc.measure(
                        det,
                        workstation=station,
                        observation=obs,
                        plane_height_mm=args.get("plane_height_mm"),
                        surface=args.get("surface", "mat"),
                        frame=args.get("frame", "base_B"),
                        allow_outside_valid_region=True,
                    )
                    return {"ok": True, "cached": True, "detection": det.describe(),
                            "measurement": measurement.describe()}
            role = args["camera"]
            observer = camera_observer or cameras.Observer()
            jpeg, meta = observer.read(role)
            obs = CameraObservation(jpeg, meta["monotonic"], meta["width"], meta["height"],
                                    meta["rotation"], role, meta["run"], meta["seq"])
            found = perc.find(args["query"], observation=obs, backend=args.get("backend"),
                              max_results=args.get("max_results", 5))
            if action == "find":
                saved = _save_things(store_path, found, meta)
                reply = {
                    "ok": True,
                    "camera": role,
                    "frame_id": [meta["run"], meta["seq"]],
                    "detections": saved,
                }
                if args.get("save_overlay"):
                    labeled = [det.with_context(object_id=item["object_id"]) for det, item in zip(found, saved)]
                    overlay_bytes = annotate_detections(decode_observation_rgb(obs), labeled)
                    overlay_path = cameras.DIRECTORY / f"overlay-{role}-{meta['run']}-{meta['seq']}.jpg"
                    cameras.atomic(overlay_path, overlay_bytes)
                    reply["overlay_path"] = str(overlay_path)
                return reply
            if not found:
                return {"ok": False, "code": "not_found", "error": f"no object matched {args['query']!r}"}
            saved = _save_things(store_path, found[:1], meta)
            station = workstation or load_workstation()
            measurement = perc.measure(
                found[0],
                workstation=station,
                observation=obs,
                plane_height_mm=args.get("plane_height_mm"),
                surface=args.get("surface", "mat"),
                frame=args.get("frame", "base_B"),
                allow_outside_valid_region=True,
            )
            desc = measurement.describe()
            desc["object_id"] = saved[0]["object_id"]
            return {"ok": True, "cached": False, "detection": saved[0], "measurement": desc}
        if action == "to-world":
            from eai_robot.calibration.workstation import load_workstation
            from eai_robot.robot.projection import unproject
            station = workstation or load_workstation()
            rotation = _camera_rotation(args["camera"], camera_status=cam_status)
            point = unproject(
                station, tuple(args["uv"]), camera=args["camera"],
                rotation_deg=rotation,
                surface=args.get("surface", "mat"),
                plane_height_mm=args.get("plane_height_mm"),
                frame=args.get("frame", "base_B"),
                allow_outside_valid_region=True,
            )
            return {
                "ok": True,
                "xyz_mm": list(point.xyz_mm),
                "frame": point.frame,
                "source": point.source,
                "workspace_id": point.workspace_id,
                "camera": point.camera,
                "rotation_deg": rotation,
                "calibration_status": getattr(point, "calibration_status", None),
                "in_valid_region": getattr(point, "in_valid_region", None),
                "warning": getattr(point, "warning", None),
            }
        if action == "to-pixel":
            from eai_robot.calibration.workstation import load_workstation
            from eai_robot.robot.projection import project
            station = workstation or load_workstation()
            rotation = _camera_rotation(args["camera"], camera_status=cam_status)
            uv = project(
                station, tuple(args["xyz"]), camera=args["camera"],
                rotation_deg=rotation, frame=args.get("frame", "base_B"),
            )
            return {
                "ok": True,
                "pixel": [float(uv[0]), float(uv[1])],
                "camera": args["camera"],
                "rotation_deg": rotation,
            }
        if action == "goto" and args.pop("dry_run", False):
            preview_args = {k: v for k, v in args.items() if v is not None}
            preview = req("goto_preview", preview_args, lease=lease)
            return dict(preview, dry_run=True)
        if action == "run-policy":
            payload = {k: v for k, v in args.items() if v is not None}
            if req is arm.request:
                timeout = max(45.0, float(payload.get("duration_s", 25.0)) + 25.0)
                return req("run_policy", payload, lease=lease, timeout=timeout)
            return req("run_policy", payload, lease=lease)
        return req(action, args, lease=lease)
    except (OSError, KeyError, RuntimeError, ValueError) as exc:
        msg = str(exc)
        code = "stale_object" if msg.startswith("stale_object:") else (getattr(exc, "code", None) or arm.classify_error(exc))
        return dict(ok=False, code=code, error=msg)


def run_owner(options):
    stop = Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    camera_thread = None
    failed = []

    def capture():
        try:
            cameras.serve(stop)
        except Exception as exc:
            failed.append(str(exc))
            print(f"camera broker: {exc}", file=sys.stderr, flush=True)

    try:
        if options["cameras"]:
            camera_thread = Thread(target=capture, name="camera-owner", daemon=True)
            camera_thread.start()
            deadline = time.monotonic() + 18
            while not stop.wait(.05):
                if failed or time.monotonic() > deadline:
                    raise RuntimeError("camera startup failed")
                try:
                    if cameras.status()["pid"] == os.getpid():
                        break
                except cameras.Unavailable:
                    continue
            if stop.is_set():
                return
        arm.serve(options["arm"], stop, watchdog=options["lease_ttl"], profile_path=options.get("profile"))
    finally:
        stop.set()
        if camera_thread:
            camera_thread.join(8)


def run_console(options, *, input_fn=input, output_fn=print, broker_request=None,
                camera_status=None, camera_observer=None, env_lease=None):
    state_reply = dispatch("state", {}, broker_request=broker_request)
    if not state_reply.get("ok"):
        output_fn(format_human("state", state_reply, in_console=True))
        return 1

    arm_name = state_reply.get("arm", "arm")
    run_id = state_reply.get("run")
    ownership = (state_reply.get("state") or {}).get("ownership") or {}
    ttl = float(ownership.get("ttl_s") or arm.DEFAULT_LEASE_TTL)
    requested_hb = float(options.get("heartbeat", 15.0))
    if requested_hb <= 0:
        output_fn("[FAIL invalid_args] --heartbeat must be positive")
        return 2
    hb_interval = min(requested_hb, max(1.0, ttl / 3.0))
    holder = options.get("holder") or "operator"
    json_mode = bool(options.get("json"))

    lease_lock = Lock()
    current_lease = None
    stop_hb = Event()

    def set_lease(value):
        nonlocal current_lease
        with lease_lock:
            current_lease = value

    def get_lease():
        with lease_lock:
            return current_lease

    # Adopt a matching RUA_LEASE if provided; otherwise acquire unless --readonly.
    raw_env = os.environ.get("RUA_LEASE") if env_lease is None else env_lease
    if raw_env:
        try:
            candidate = parse_lease(raw_env)
        except ValueError as exc:
            output_fn(f"[WARN] 忽略无效的 RUA_LEASE: {exc}")
            candidate = None
        if candidate and candidate.get("run") == run_id:
            hb = dispatch("heartbeat", {}, lease=candidate, broker_request=broker_request)
            if hb.get("ok"):
                set_lease(candidate)
                output_fn(f"[OK] 已接入已有租约 #{candidate['lease_id']} ({candidate['holder']}), "
                          f"自动每 {hb_interval:.0f}s 续租")

    if get_lease() is None and not options.get("readonly"):
        acquired = dispatch("acquire", {"holder": holder}, broker_request=broker_request)
        if acquired.get("ok"):
            set_lease(acquired["lease"])
            output_fn(f"[OK] 已获取租约 #{acquired['lease']['lease_id']} ({holder}, TTL={ttl:.0f}s), "
                      f"自动每 {hb_interval:.0f}s 续租")
        else:
            output_fn(format_human("acquire", acquired, in_console=True))
            output_fn("已进入只读 console 模式；解锁后输入 acquire 即可获取控制权。")

    output_fn(format_human("state", state_reply, in_console=True))
    output_fn("输入 help 查看命令，输入 quit 退出。")

    def heartbeat_loop():
        nonlocal current_lease
        while not stop_hb.wait(hb_interval):
            lease = get_lease()
            if not lease:
                continue
            reply = dispatch("heartbeat", {}, lease=lease, broker_request=broker_request)
            if not reply.get("ok"):
                code = reply.get("code", "error")
                if code in ("lease_revoked", "motion_blocked", "lease_missing", "broker_offline"):
                    with lease_lock:
                        if current_lease == lease:
                            current_lease = None
                    output_fn(f"\n[lease] 后台续租失败 ({code}): {reply.get('error')}")

    hb_thread = Thread(target=heartbeat_loop, name="robot-console-heartbeat", daemon=True)
    hb_thread.start()
    cmd_parser = _console_parser()
    if input_fn is input:
        try:
            import readline  # noqa: F401  Enables arrow keys, line editing, and history in input().
        except ImportError:
            pass

    def render(cmd, reply):
        if json_mode:
            output_fn(json.dumps(reply, ensure_ascii=False, allow_nan=False))
        else:
            output_fn(format_human(cmd, reply, in_console=True))

    try:
        while True:
            active_lease = get_lease()
            tag = active_lease["holder"] if active_lease else "readonly"
            try:
                line = input_fn(f"robot[{arm_name}:{tag}]> ")
            except EOFError:
                break
            except KeyboardInterrupt:
                output_fn("输入 quit 退出（或 Ctrl-D）")
                continue

            line = line.strip()
            if not line:
                continue
            if line in ("quit", "exit", "q"):
                break
            if line in ("help", "?"):
                output_fn(CONSOLE_HELP.strip())
                continue
            if line == "json":
                json_mode = not json_mode
                output_fn(f"output mode: {'json' if json_mode else 'human'}")
                continue
            if line.startswith("use "):
                try:
                    candidate = parse_lease(line[4:].strip())
                except ValueError as exc:
                    output_fn(f"[FAIL invalid_args] {exc}")
                    continue
                if not candidate:
                    output_fn("[FAIL invalid_args] 请提供租约 JSON")
                    continue
                hb = dispatch("heartbeat", {}, lease=candidate, broker_request=broker_request)
                if hb.get("ok"):
                    set_lease(candidate)
                    output_fn(f"[OK] 已切换租约 #{candidate['lease_id']} ({candidate['holder']})")
                else:
                    render("heartbeat", hb)
                continue

            try:
                tokens = shlex.split(line)
            except ValueError as exc:
                output_fn(f"[FAIL invalid_args] {exc}")
                continue
            if tokens[0] in ("serve", "console"):
                output_fn("已在 console 会话中")
                continue

            try:
                parsed = vars(cmd_parser.parse_args(tokens))
            except ValueError as exc:
                if str(exc):
                    output_fn(f"[FAIL invalid_args] {exc}")
                continue

            command = parsed.pop("command")
            if command == "acquire" and not parsed.get("holder"):
                parsed["holder"] = holder

            action = parsed.get("raw_command") if command == "raw" else command
            lease = get_lease()
            try:
                reply = dispatch(command, parsed, lease=lease, broker_request=broker_request,
                                 camera_status=camera_status, camera_observer=camera_observer)
            except KeyboardInterrupt:
                if action in MOTION_COMMANDS and lease:
                    paused = dispatch("pause", {}, lease=lease, broker_request=broker_request)
                    render("pause", paused)
                else:
                    output_fn("已中断当前命令")
                continue

            if command == "acquire" and reply.get("ok"):
                set_lease(reply["lease"])
            elif command == "release" and reply.get("ok"):
                set_lease(None)
            elif not reply.get("ok") and reply.get("code") in ("lease_revoked", "motion_blocked"):
                if command != "acquire":
                    set_lease(None)

            render(action, reply)
    finally:
        stop_hb.set()
        hb_thread.join(2)
        lease = get_lease()
        if lease is not None:
            released = dispatch("release", {}, lease=lease, broker_request=broker_request)
            if released.get("ok"):
                output_fn("已释放租约（扭矩保持不变；如需卸力请托稳后执行 stop 或在 serve 终端按 x）。")
            else:
                output_fn(f"[WARN] 退出释放租约未确认: {released.get('error')}")
    return 0


def main(argv=None):
    options = vars(parser().parse_args(argv))
    human = options.pop("human")
    command = options.pop("command")
    if command == "serve":
        run_owner(options)
        return 0
    if command == "console":
        return run_console(options)

    action = options.get("raw_command") if command == "raw" else command
    lease = None
    try:
        if command not in ("capabilities", "cameras", "look", "find", "segment",
                           "things", "measure", "to-world", "to-pixel", "acquire", "state"):
            lease = parse_lease(os.environ.get("RUA_LEASE"))
        result = dispatch(command, options, lease=lease)
    except KeyboardInterrupt:
        if action in MOTION_COMMANDS:
            try:
                paused = arm.request("pause", {}, lease=lease)
                print(format_human("pause", paused) if human else json.dumps(paused, ensure_ascii=False))
            except (OSError, RuntimeError, ValueError) as exc:
                print(f"pause unconfirmed: {exc}", file=sys.stderr)
        return 130
    except ValueError as exc:
        result = dict(ok=False, code="invalid_args", error=str(exc))

    if human:
        print(format_human(action, result))
    else:
        print(json.dumps(result, ensure_ascii=False, allow_nan=False))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
