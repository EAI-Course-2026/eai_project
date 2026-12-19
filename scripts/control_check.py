"""Local B-arm control response checks: reset, dynamic tracking and static loads.

Every session writes manifest.json, trace.jsonl and report.json under
local_artifacts/experiments/control-check/<timestamp>/. Requires a TTY and
explicit operator confirmation before torque is enabled. On failure it stops
sending goals, keeps the last safe Goal_Position and never drops torque on its
own; release is confirmed with x after supporting the arm.
"""

from __future__ import annotations

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import re
import sys
import time
from typing import Any

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from eai_robot.calibration.servo.results import load as load_calibration
from eai_robot.config import ROOT, load_config
from eai_robot.core.contracts import JOINTS, sha256
from eai_robot.geometry import SO101_URDF
from eai_robot.geometry.joint_mapping import SO101JointMapper, load_sidecar
from eai_robot.interfaces.input.reset import terminal
from eai_robot.policies.execution.runner import HardwareOwner
from eai_robot.runtime.execution import response_check as rc
from eai_robot.calibration.servo import anchors
from eai_robot.runtime.execution import power
from eai_robot.control.reset import pair_ready
from eai_robot.control.reset.reset import ResetSkill

DEFAULT_READY = ROOT / "local/ready/ready-v2.json"
DEFAULT_OUT = ROOT / "local_artifacts/experiments/control-check"
SAFETY_MARGIN_COUNTS = 20
START_TOLERANCE_POINTS = 2.0


def _write_json(path: Path, payload: Any) -> None:
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )


def _emit(stream, payload: dict[str, Any]) -> None:
    stream.write(json.dumps(payload, ensure_ascii=False, allow_nan=False) + "\n")
    stream.flush()


def resolve_setup(ready_path: str | Path) -> dict[str, Any]:
    config = load_config()
    settings = config.get("teleop", {})
    roles = (settings.get("leader", "arm_01"), settings.get("follower", "arm_02"))
    if roles != ("arm_01", "arm_02"):
        raise ValueError("控制检查只支持登记的 A/B 臂，B 为 arm_02")
    arms = [dict(config["arms"][role]) for role in roles]
    for arm in arms:
        calibration = Path(arm["calibration"])
        if not calibration.is_absolute():
            calibration = ROOT / calibration
        arm["calibration"] = str(calibration.resolve())
    ready = Path(ready_path)
    if not ready.is_absolute():
        ready = (Path.cwd() / ready).resolve()
    if not ready.is_file():
        raise ValueError(f"固定起点文件不存在：{ready}")
    report = anchors.inspect(ready, settings, arms)
    anchor = anchors.reference(report)
    calibration_path = Path(arms[1]["calibration"])
    calibration = load_calibration(calibration_path)
    return {
        "arms": arms,
        "settings": settings,
        "ready_path": ready,
        "ready_sha256": sha256(ready),
        "calibration_path": calibration_path,
        "calibration_sha256": sha256(calibration_path),
        "calibration": calibration,
        "anchor": anchor,
        "port": arms[1]["port"],
        "baudrate": int(config.get("serial", {}).get("baudrate", 1_000_000)),
        "urdf_sha256": sha256(SO101_URDF),
    }


def _owner_config(setup: dict[str, Any]) -> dict[str, Any]:
    return {
        "port": setup["port"],
        "calibration": str(setup["calibration_path"]),
        "baudrate": setup["baudrate"],
    }


def _mapper(setup: dict[str, Any]) -> SO101JointMapper:
    return SO101JointMapper(
        setup["calibration"],
        **load_sidecar(setup["calibration_path"]),
    )


def parse_targets(
    specs: list[str] | None,
    center: np.ndarray,
    *,
    setup: dict[str, Any],
) -> list[dict[str, Any]]:
    """Parse ``name=joint:+delta,joint:-delta`` targets relative to ready."""
    if not specs:
        return [{"name": "ready", "target": rc.validate_command(center).tolist()}]
    pattern = re.compile(r"([a-zA-Z_]+)\s*[:=]\s*([+-]?(?:\d+(?:\.\d*)?|\.\d+))")
    mapper = _mapper(setup)
    calibration = setup["calibration"]
    targets = []
    names: set[str] = set()
    for index, spec in enumerate(specs):
        name, _, body = spec.partition("=")
        name = name.strip() or f"pose{index + 1}"
        if name in names:
            raise ValueError(f"目标名称重复：{name}")
        names.add(name)
        target = np.asarray(center, dtype=float).copy()
        body = body.strip()
        if body:
            for part in body.split(","):
                part = part.strip()
                if not part:
                    continue
                match = pattern.fullmatch(part)
                if match is None:
                    raise ValueError(f"{name}: 无法解析目标项 {part!r}，格式为 joint:+delta")
                joint, value = match.group(1), float(match.group(2))
                if joint not in JOINTS:
                    raise ValueError(f"{name}: 未知关节 {joint}")
                target[JOINTS.index(joint)] += value
        rc.validate_command(target, f"{name} target")
        # Commanded goals stay inside calibration with the same 20-count margin
        # used by the fixed-start reset path.
        for joint, value in zip(JOINTS, target, strict=True):
            raw = mapper.normalized_to_raw(joint, float(value), clip=False)
            cal = calibration[joint]
            if not cal.range_min + SAFETY_MARGIN_COUNTS <= raw <= cal.range_max - SAFETY_MARGIN_COUNTS:
                raise ValueError(
                    f"{name}: {joint} 目标 {value:.2f} 点换算为 {raw}，"
                    f"未留足 {SAFETY_MARGIN_COUNTS} 刻度余量"
                )
        targets.append({"name": name, "target": target.tolist()})
    return targets


def validate_plan(
    samples: list[dict[str, Any]],
    *,
    setup: dict[str, Any],
    max_command_step: float,
) -> None:
    mapper = _mapper(setup)
    calibration = setup["calibration"]
    previous: np.ndarray | None = None
    for sample in samples:
        command = rc.validate_command(sample["command"], "profile command")
        if previous is not None:
            step = float(np.max(np.abs(command - previous)))
            if step > max_command_step:
                raise ValueError(
                    f"{sample['trial']}/{sample['stage']}: 单步命令变化 {step:.2f} 点，"
                    f"超过限值 {max_command_step}"
                )
        previous = command
        for joint, value in zip(JOINTS, command, strict=True):
            raw = mapper.normalized_to_raw(joint, float(value), clip=False)
            cal = calibration[joint]
            if not cal.range_min + SAFETY_MARGIN_COUNTS <= raw <= cal.range_max - SAFETY_MARGIN_COUNTS:
                raise ValueError(
                    f"{sample['trial']}/{sample['stage']}: {joint} 命令换算为 {raw}，"
                    f"未留足 {SAFETY_MARGIN_COUNTS} 刻度余量"
                )


def make_session_dir(out_root: str | Path, mode: str) -> Path:
    base = Path(out_root)
    if not base.is_absolute():
        base = (ROOT / base).resolve()
    base.mkdir(parents=True, exist_ok=True)
    # Include microseconds so repeated commands never overwrite a trace.
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    path = base / f"{stamp}-{mode}"
    path.mkdir(parents=True, exist_ok=False)
    return path


def make_manifest(
    mode: str,
    setup: dict[str, Any],
    parameters: dict[str, Any],
    *,
    session_dir: Path,
) -> dict[str, Any]:
    return {
        "schema_version": 1,
        "mode": mode,
        "created_at": datetime.now().astimezone().isoformat(),
        "arm": "arm_02",
        "ready_file": str(setup["ready_path"]),
        "ready_sha256": setup["ready_sha256"],
        "calibration_sha256": setup["calibration_sha256"],
        "urdf_sha256": setup["urdf_sha256"],
        "parameters": parameters,
        "safety": {
            "margin_counts": SAFETY_MARGIN_COUNTS,
            "supply_observer": "power.supply_observer",
            "release": "operator-confirmed x after holding last Goal_Position",
            "max_tracking_error_points": parameters.get("max_tracking_error_points"),
            "max_command_step_points": parameters.get("max_command_step_points"),
        },
        "session_dir": str(session_dir),
        "state": "prepared",
    }


def preflight_start(
    owner: HardwareOwner,
    setup: dict[str, Any],
    *,
    center: np.ndarray | None,
) -> tuple[list[int], np.ndarray]:
    raw = pair_ready.read_raw(owner, powered=False)
    pair_ready.validate_start(owner, powered=False)
    points = rc.raw_to_points(raw, setup["calibration"])
    if center is not None:
        error = float(np.max(np.abs(points - center)))
        if error > START_TOLERANCE_POINTS:
            raise ValueError(
                f"当前 B 姿态偏离固定起点 {error:.2f} 点（允许 {START_TOLERANCE_POINTS} 点）；"
                "先运行 reset 回位，再运行本检查"
            )
    return raw, points


def _check_callback(read_key, clock, sleep):
    def check(delay: float = 0.0) -> None:
        if delay and delay > 0:
            until = clock() + delay
            while True:
                if read_key(0) is not None:
                    raise pair_ready.ResetCancelled("控制检查中止")
                remaining = until - clock()
                if remaining <= 0:
                    break
                sleep(min(remaining, 0.01))
        elif read_key(0) is not None:
            raise pair_ready.ResetCancelled("控制检查中止")
    return check


def execute_trace(
    owner: Any,
    samples: list[dict[str, Any]],
    *,
    mode: str,
    hz: float,
    trace_stream,
    read_key,
    max_tracking_error: float,
    max_command_step: float,
    clock=time.perf_counter,
    sleep=time.sleep,
) -> int:
    """Write a prepared profile at a fixed cadence and record every sample."""
    period = 1.0 / hz
    started = clock()
    total_s = float(samples[-1]["t"]) if samples else 0.0
    deadline = started + total_s + 5.0
    schedule_offset = 0.0

    def check(delay: float = 0.0) -> None:
        _check_callback(read_key, clock, sleep)(delay)

    def ensure_deadline() -> None:
        if clock() > deadline:
            raise TimeoutError("控制检查超时")

    def note(name: str, **fields: Any) -> None:
        _emit(trace_stream, {"event": name, "t": clock(), **fields})

    _emit(trace_stream, {"event": "session_start", "mode": mode, "t": started})
    observe = power.supply_observer(
        owner, check, ensure_deadline, note, clock, period, powered=True
    )
    last_command: np.ndarray | None = None
    index = 0
    try:
        while index < len(samples):
            item = samples[index]
            due = started + schedule_offset + float(item["t"])
            while True:
                remaining = due - clock()
                if remaining <= 0:
                    break
                check(min(remaining, 0.05))
            check()
            raw_measured, supply, paused_s = observe()
            feedback_at = clock()
            measured = rc.raw_to_points(raw_measured, owner.robot.calibration)
            command = rc.validate_command(item["command"], "profile command")
            error = measured - command
            if float(np.max(np.abs(error))) > max_tracking_error:
                raise RuntimeError(
                    f"跟踪误差 {float(np.max(np.abs(error))):.2f} 点超过限值 "
                    f"{max_tracking_error}（{item.get('trial')}/{item.get('stage')}）"
                )
            if last_command is not None and float(np.max(np.abs(command - last_command))) > max_command_step:
                raise RuntimeError(
                    f"指令单步变化超过 {max_command_step} 点（{item.get('trial')}/{item.get('stage')}）"
                )
            write_started = clock()
            allowance = max(0.2, 2.0 / hz) + paused_s

            def before_write() -> None:
                check()
                if clock() - due > allowance:
                    raise TimeoutError("目标写入迟到超过限值")

            sent = owner.send(command.tolist(), before_write=before_write)
            write_done = clock()
            _emit(
                trace_stream,
                {
                    "event": "sample",
                    "mode": mode,
                    "t": write_started,
                    "t_sched": due,
                    "t_feedback": feedback_at,
                    "write_ms": (write_done - write_started) * 1000.0,
                    "trial": item.get("trial"),
                    "stage": item.get("stage"),
                    "command": command.tolist(),
                    "measured": measured.tolist(),
                    "raw": [int(value) for value in raw_measured],
                    "supply": supply,
                    "paused_s": paused_s,
                    "sent": bool(sent),
                },
            )
            schedule_offset += paused_s
            last_command = command
            index += 1
            if index < len(samples):
                # Never queue a burst of missed ticks; record the skipped slots.
                next_due = started + schedule_offset + float(samples[index]["t"])
                if clock() > next_due + period:
                    missed = 0
                    while index < len(samples) and clock() > started + schedule_offset + float(samples[index]["t"]) + period:
                        index += 1
                        missed += 1
                    if missed:
                        note("skipped_slots", count=missed)
        _emit(trace_stream, {"event": "control_complete", "t": clock(), "samples": len(samples)})
        return len(samples)
    except BaseException as exc:
        _emit(
            trace_stream,
            {"event": "error", "t": clock(), "error": str(exc), "type": type(exc).__name__},
        )
        raise


def _release_prompt(robot: Any, key) -> tuple[bool, str]:
    print("\n停止发令。托稳 B 臂后按 x 释放扭矩；Ctrl-C 退出将保持当前扭矩。", flush=True)
    while True:
        try:
            value = key(None)
        except KeyboardInterrupt:
            return False, "未确认释放，保持当前扭矩"
        except EOFError:
            return False, "终端断开，保持当前扭矩"
        if value in (b"x", "x"):
            break
    robot.bus.disable_torque(list(JOINTS), num_retry=0)
    torque = {
        name: int(robot.bus.read("Torque_Enable", name, normalize=False, num_retry=0))
        for name in JOINTS
    }
    if any(torque.values()):
        return False, f"释放未确认：{torque}"
    robot.torque_touched = False
    return True, "六轴扭矩回读均为 0"


def _require_interactive_terminal(description: str) -> None:
    if not sys.stdin.isatty():
        raise RuntimeError("必须在交互终端运行")
    print(description, flush=True)


def _write_report(session_dir: Path, mode: str, outcome: str, error: str | None,
                  metrics: dict[str, Any] | None, release: dict[str, Any]) -> dict[str, Any]:
    report = {
        "schema_version": 1,
        "mode": mode,
        "finished_at": datetime.now().astimezone().isoformat(),
        "outcome": outcome,
        "error": error,
        "metrics": metrics,
        "torque_release": release,
    }
    _write_json(session_dir / "report.json", report)
    manifest_path = session_dir / "manifest.json"
    if manifest_path.exists():
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        manifest["state"] = outcome
        manifest["finished_at"] = report["finished_at"]
        manifest["error"] = error
        _write_json(manifest_path, manifest)
    return report


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    reset = sub.add_parser("reset", help="用现有 ResetSkill 回固定起点并记录追踪/停顿/超调")
    reset.add_argument("--ready", type=Path, default=DEFAULT_READY)
    reset.add_argument("--out-root", type=Path, default=DEFAULT_OUT)
    reset.add_argument("--compensate-home", action="store_true", help="沿用带载回位端点补偿")

    common_track = dict(
        help="从 fixed ready 做小幅关节空间正弦/圆轨迹，测相位滞后、幅值比、圆度和抖动",
    )
    track = sub.add_parser("track", **common_track)
    track.add_argument("--ready", type=Path, default=DEFAULT_READY)
    track.add_argument("--out-root", type=Path, default=DEFAULT_OUT)
    track.add_argument("--hz", type=float, default=15.0, help="控制周期（实际使用 15 Hz）")
    track.add_argument("--amplitude", type=float, default=3.0, help="各轴幅值，标定百分点")
    track.add_argument("--frequencies", default="0.1,0.2,0.3", help="逗号分隔的频率 Hz")
    track.add_argument("--cycles", type=float, default=2.0)
    track.add_argument("--axes", default="shoulder_lift,elbow_flex", help="逗号分隔的驱动轴")
    track.add_argument("--phase-deg", type=float, default=90.0, help="相邻轴相位差")
    track.add_argument("--ramp-s", type=float, default=0.4)
    track.add_argument("--settle-s", type=float, default=0.3)
    track.add_argument("--max-tracking-error", type=float, default=12.0, help="硬中止跟踪误差，点")
    track.add_argument("--max-command-step", type=float, default=2.0, help="单步指令最大变化，点")

    load = sub.add_parser("load", help="从 ready 慢速移动到指定目标并保持，测下垂/漂移/振荡")
    load.add_argument("--ready", type=Path, default=DEFAULT_READY)
    load.add_argument("--out-root", type=Path, default=DEFAULT_OUT)
    load.add_argument("--hz", type=float, default=15.0)
    load.add_argument("--target", action="append", default=[],
                      help="name=joint:+delta,...，delta 为标定百分点；例：left=shoulder_pan:+4")
    load.add_argument("--move-s", type=float, default=2.0)
    load.add_argument("--hold-s", type=float, default=2.0)
    load.add_argument("--hold-settle-s", type=float, default=0.5)
    load.add_argument("--max-tracking-error", type=float, default=12.0)
    load.add_argument("--max-command-step", type=float, default=2.0)
    return parser


def _positive_list(text: str, name: str) -> tuple[float, ...]:
    try:
        values = tuple(float(item.strip()) for item in text.split(",") if item.strip())
    except ValueError as exc:
        raise ValueError(f"{name} 必须是逗号分隔数字") from exc
    if not values or any(not math.isfinite(value) or value <= 0 for value in values):
        raise ValueError(f"{name} 必须包含正的有限数值")
    return values


def _validated_args(args) -> argparse.Namespace:
    if args.command == "reset":
        return args
    if not 5.0 <= args.hz <= 30.0:
        raise ValueError("--hz 必须在 5..30")
    if not 0.5 <= args.max_tracking_error <= 30.0:
        raise ValueError("--max-tracking-error 必须在 0.5..30 点")
    if not 0.05 <= args.max_command_step <= 5.0:
        raise ValueError("--max-command-step 必须在 0.05..5 点")
    if args.command == "track":
        if not 5.0 <= args.hz <= 30.0:
            raise ValueError("--hz 必须在 5..30")
        if not 0.5 <= args.amplitude <= 10.0:
            raise ValueError("--amplitude 必须在 0.5..10 点")
        if not 0.5 <= args.cycles <= 20.0:
            raise ValueError("--cycles 必须在 0.5..20")
        if not 0.0 <= args.ramp_s <= 2.0 or not 0.0 <= args.settle_s <= 2.0:
            raise ValueError("--ramp-s 和 --settle-s 必须在 0..2 s")
        args.frequencies = _positive_list(args.frequencies, "--frequencies")
        if any(not 0.02 <= value <= 2.0 for value in args.frequencies):
            raise ValueError("频率必须在 0.02..2 Hz")
        axes = tuple(item.strip() for item in args.axes.split(",") if item.strip())
        if not axes or len(set(axes)) != len(axes) or any(axis not in JOINTS for axis in axes):
            raise ValueError("--axes 必须是逗号分隔的不重复关节名")
        args.axes = axes
    else:
        if not 0.2 <= args.move_s <= 15.0:
            raise ValueError("--move-s 必须在 0.2..15 s")
        if not 0.2 <= args.hold_s <= 60.0:
            raise ValueError("--hold-s 必须在 0.2..60 s")
        if not 0.0 <= args.hold_settle_s < args.hold_s:
            raise ValueError("--hold-settle-s 必须满足 0 <= value < --hold-s")
    return args


def main(argv: list[str] | None = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)
    try:
        args = _validated_args(args)
        setup = resolve_setup(args.ready)
        center = np.asarray(setup["anchor"].follower, dtype=float)
        calibration = setup["calibration"]
        mode = args.command
        samples: list[dict[str, Any]] = []
        trials: list[dict[str, Any]] = []
        targets: list[dict[str, Any]] = []
        parameters: dict[str, Any] = {}

        if mode == "reset":
            parameters = {
                "compensate_home": bool(args.compensate_home),
                "ready_points": center.tolist(),
            }
        elif mode == "track":
            samples, trials = rc.generate_track(
                center,
                hz=args.hz,
                amplitude=args.amplitude,
                frequencies=args.frequencies,
                cycles=args.cycles,
                axes=args.axes,
                phase_degrees=args.phase_deg,
                ramp_s=args.ramp_s,
                settle_s=args.settle_s,
            )
            validate_plan(samples, setup=setup, max_command_step=args.max_command_step)
            parameters = {
                "control_hz": args.hz,
                "amplitude_points": args.amplitude,
                "frequencies_hz": list(args.frequencies),
                "cycles": args.cycles,
                "axes": list(args.axes),
                "phase_degrees": args.phase_deg,
                "ramp_s": args.ramp_s,
                "settle_s": args.settle_s,
                "trials": trials,
                "center_points": center.tolist(),
                "max_tracking_error_points": args.max_tracking_error,
                "max_command_step_points": args.max_command_step,
            }
        else:
            targets = parse_targets(args.target, center, setup=setup)
            samples, metadata = rc.generate_load(
                center,
                targets,
                hz=args.hz,
                move_s=args.move_s,
                hold_s=args.hold_s,
                hold_settle_s=args.hold_settle_s,
            )
            validate_plan(samples, setup=setup, max_command_step=args.max_command_step)
            parameters = {
                "control_hz": args.hz,
                "targets": metadata,
                "center_points": center.tolist(),
                "move_s": args.move_s,
                "hold_s": args.hold_s,
                "hold_settle_s": args.hold_settle_s,
                "max_tracking_error_points": args.max_tracking_error,
                "max_command_step_points": args.max_command_step,
            }

        session_dir = make_session_dir(args.out_root, mode)
        manifest = make_manifest(mode, setup, parameters, session_dir=session_dir)
        _write_json(session_dir / "manifest.json", manifest)
        trace_path = session_dir / "trace.jsonl"
        print(f"控制检查 {mode}：输出目录 {session_dir}", flush=True)
        print(f"固定起点 {setup['ready_path']}（sha256 {setup['ready_sha256'][:12]}…）", flush=True)
        if mode == "track":
            print(
                f"关节轨迹 {args.axes}，幅值 {args.amplitude:g} 点，频率 {args.frequencies} Hz，"
                f"控制 {args.hz:g} Hz，共 {len(samples)} 帧",
                flush=True,
            )
        elif mode == "load":
            print(
                f"目标 {[item['name'] for item in targets]}，移动 {args.move_s:g}s，保持 {args.hold_s:g}s，"
                f"控制 {args.hz:g} Hz",
                flush=True,
            )

        owner = HardwareOwner(None, _owner_config(setup))
        outcome = "error"
        error: str | None = None
        metrics: dict[str, Any] | None = None
        release: dict[str, Any] = {"confirmed": False, "detail": "未启用扭矩"}
        torque_active = False
        try:
            owner.connect()
            preflight_start(owner, setup, center=None if mode == "reset" else center)
            description = (
                "B 臂空爪回位（默认工作区净空，途中任意键停止）。"
                if mode == "reset"
                else "B 臂控制检查（默认工作区净空，途中任意键停止）。"
            )
            _require_interactive_terminal(description)
            owner.robot.enable_motion()
            torque_active = True
            manifest["state"] = "running"
            _write_json(session_dir / "manifest.json", manifest)

            with terminal() as key:
                def motion_key(timeout=None):
                    return key(timeout if timeout is not None else 0)

                try:
                    if mode == "reset":
                        ResetSkill(owner, setup["anchor"], compensate=args.compensate_home).reset(
                            read_key=key,
                            trace=trace_path,
                        )
                    else:
                        with trace_path.open("x", encoding="utf-8", buffering=1) as stream:
                            execute_trace(
                                owner,
                                samples,
                                mode=mode,
                                hz=args.hz,
                                trace_stream=stream,
                                read_key=motion_key,
                                max_tracking_error=args.max_tracking_error,
                                max_command_step=args.max_command_step,
                            )
                    outcome = "completed"
                except KeyboardInterrupt:
                    outcome = "interrupted"
                    error = "KeyboardInterrupt"
                except Exception as exc:
                    outcome = (
                        "interrupted"
                        if isinstance(exc, pair_ready.ResetCancelled)
                        else "error"
                    )
                    error = f"{type(exc).__name__}: {exc}"
                finally:
                    try:
                        released, detail = _release_prompt(owner.robot, key)
                    except BaseException as exc:
                        released, detail = False, f"释放核对异常：{type(exc).__name__}: {exc}"
                    release = {"confirmed": released, "detail": detail}
                    if not released:
                        # Preserve the physical torque state on port close; the operator
                        # was told that torque remains enabled.
                        owner.robot.torque_touched = False
                    print(f"扭矩：{detail}", flush=True)
        except BaseException as exc:
            outcome = "cancelled" if isinstance(exc, KeyboardInterrupt) else "error"
            error = f"{type(exc).__name__}: {exc}"
            print(f"控制检查未完成：{error}", flush=True)
        finally:
            if owner.robot is not None:
                if torque_active and not release.get("confirmed"):
                    # Never let owner.close()/disconnect() drop torque implicitly.
                    try:
                        owner.robot.torque_touched = False
                    except Exception:
                        pass
                owner.close()

        if outcome in {"completed", "interrupted", "error"} and trace_path.exists():
            try:
                if mode == "reset":
                    metrics = rc.analyze_reset(
                        trace_path,
                        calibration=calibration,
                        target_points=center,
                    )
                elif mode == "track":
                    metrics = rc.analyze_track(trace_path, trials, hz=args.hz)
                else:
                    metrics = rc.analyze_load(trace_path, targets, hz=args.hz)
            except Exception as exc:
                error = (f"{error}; " if error else "") + f"指标计算失败：{type(exc).__name__}: {exc}"
        report = _write_report(session_dir, mode, outcome, error, metrics, release)
        if metrics is not None:
            print(rc.format_summary(mode, metrics), flush=True)
        print(f"结果：{report['outcome']}；报告 {session_dir / 'report.json'}", flush=True)
        if error:
            print(f"原因：{error}", flush=True)
        return 0 if outcome == "completed" and release.get("confirmed") else 1
    except (OSError, ValueError, RuntimeError, TimeoutError, ConnectionError) as exc:
        raise SystemExit(f"错误：{exc}") from exc


if __name__ == "__main__":
    raise SystemExit(main())
