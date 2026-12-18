"""Read-only arm kinematics calibration: capture angle marks, then fit raw->URDF.

No torque, goal position, EEPROM or camera access.  The capture keeps a detailed
20 Hz trace (raw counts, read latency, diagnostics) like the frozen range capture.
The fit produces a new sidecar candidate next to the capture; it never replaces
the active calibration or sidecar.

Angle convention: measured joint angle in URDF degrees for the selected joint,
with the same positive direction used by the current URDF/joint mapping.
"""
import argparse
from contextlib import contextmanager
from datetime import datetime
import hashlib
import json
import math
import select
import statistics as stats
import subprocess
import sys
import time
from pathlib import Path

from eai_robot.calibration.servo.results import JOINTS, load
from eai_robot.control.kinematics.joint_mapping import (
    ARM_JOINT_NAMES, RAW_TO_URDF_KEY, SO101JointMapper, URDF_LIMITS, load_sidecar,
)
from eai_robot.config import ROOT, load_config
from eai_robot.policy.execution.runner import PortLease

BASE = ROOT / "local_artifacts/experiments/arm-kinematics"
LABELS = ("底座旋转", "肩抬", "肘弯曲", "腕俯仰", "腕旋转")
ARMS = {"B": "arm_02", "A": "arm_01"}
PERIOD_S = 0.05


def _display_path(path):
    path = Path(path).resolve()
    return str(path.relative_to(ROOT)) if path.is_relative_to(ROOT) else str(path)


def save(path, data):
    tmp = path.with_suffix(".pending")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    tmp.replace(path)


@contextmanager
def connect(settings):
    from lerobot_robot_scs215.bus import SCS215MotorsBus

    port = settings["port"]
    lease = PortLease(port)
    lease.acquire()
    try:
        for device in {port, port.replace("/cu.", "/tty.")}:
            if not Path(device).is_char_device():
                raise RuntimeError(f"未找到串口 {device}")
            check = subprocess.run(["lsof", "-t", "--", device], capture_output=True)
            if check.returncode != 1 or check.stderr or check.stdout:
                raise RuntimeError(f"串口占用或无法确认 {device}")
        bus = SCS215MotorsBus(port, baudrate=settings.get("baudrate", 1_000_000))
        bus.connect(validate_calibration=False)
        try:
            yield bus
        finally:
            bus.disconnect(disable_torque=False)
    finally:
        lease.release()


def summary(values):
    return dict(
        n=len(values),
        minimum=min(values),
        maximum=max(values),
        median=stats.median(values),
        std=round(stats.pstdev(values), 3),
        spread=max(values) - min(values),
    )


@contextmanager
def line_commands():
    fd = sys.stdin.fileno()

    def read_command(timeout=0):
        if not select.select([fd], [], [], timeout)[0]:
            return None
        line = sys.stdin.readline()
        if line == "":
            raise EOFError("终端已关闭")
        return line.strip()

    yield read_command


def capture(label, settings, folder, bus, read_command, *,
            baseline_samples=100, mark_samples=25, max_spread=3, period=PERIOD_S):
    """Zero-torque manual angle marks with detailed trace.  Returns marks."""
    calibration_path = ROOT / settings["calibration"]
    old = load(calibration_path)
    mapper = SO101JointMapper(old, **load_sidecar(calibration_path))
    folder.mkdir(parents=True)
    original_bytes = calibration_path.read_bytes()
    (folder / "original.json").write_bytes(original_bytes)
    zero_path = calibration_path.with_suffix(".zero.json")
    if zero_path.exists():
        (folder / "original.zero.json").write_bytes(zero_path.read_bytes())
    save(folder / "meta.json", dict(
        schema_version=1,
        kind="arm_kinematics_angle_capture",
        arm=label,
        asset=ARMS[label],
        time=datetime.now().astimezone().isoformat(),
        joints=list(ARM_JOINT_NAMES),
        calibration=_display_path(calibration_path),
        original_sha256=hashlib.sha256(original_bytes).hexdigest(),
        eeprom=bus.hardware_limits,
        period_s=period,
        baseline_samples=baseline_samples,
        mark_samples=mark_samples,
        max_mark_spread=max_spread,
        torque_writes=0,
    ))
    print(f"\n{label} 臂运动学角度采集  {folder}", flush=True)
    print("保持零扭矩；只手动移动当前关节，其余关节尽量不动。", flush=True)
    print("命令：j <关节名或1-5> 切换；m <角度deg> 记录当前姿态及角度；u 撤销；q 结束。", flush=True)
    print("角度单位：URDF 关节角（度），正方向与现有 URDF/映射约定一致。", flush=True)

    marks = []
    baseline = [[] for _ in JOINTS]
    current_joint = 0
    window = None
    previous = None
    jumps = {name: [] for name in JOINTS}
    tick = 0
    start = due = diag_due = status_due = time.monotonic()
    diagnostics = None
    with (folder / "trace.jsonl").open("x", buffering=1, encoding="utf-8") as stream:
        def log(**row):
            stream.write(json.dumps(dict(tick=tick, t=time.monotonic() - start, **row)) + "\n")

        def read(reg, name):
            return bus.read(reg, name, normalize=False, num_retry=0)

        while True:
            time.sleep(max(0, due - time.monotonic()))
            now = time.monotonic()
            due = max(due + period, now + 0.001)
            if now >= diag_due:
                diagnostics = {
                    n: dict(
                        torque=read("Torque_Enable", n),
                        status=read("Status", n),
                        voltage_v=read("Present_Voltage", n) / 10,
                        temperature_c=read("Present_Temperature", n),
                        load=read("Present_Load", n),
                    ) for n in JOINTS
                }
                log(event="diagnostics", motors=diagnostics)
                if any(d["torque"] for d in diagnostics.values()):
                    raise RuntimeError("检测到带扭矩关节，请勿手动扳动。未改变扭矩。")
                if any(d["status"] for d in diagnostics.values()):
                    print("\n舵机报警", diagnostics, flush=True)
                diag_due = now + 1
            raw, times = [], []
            for n in JOINTS:
                raw.append(read("Present_Position", n))
                times.append(time.monotonic() - start)
            if previous:
                for n, a, b in zip(JOINTS, previous, raw):
                    if abs(b - a) > 512:
                        jumps[n].append([tick, a, b])
                        log(event="jump", joint=n, before=a, after=b)
            previous = raw
            log(event="sample", raw=raw, read_s=times, joint=ARM_JOINT_NAMES[current_joint],
                mark_index=len(marks), holding=window is not None)

            if tick < baseline_samples:
                for arr, value in zip(baseline, raw):
                    arr.append(value)
                if tick == baseline_samples - 1:
                    save(folder / "baseline.json", {n: summary(v) for n, v in zip(JOINTS, baseline)})
                    print("基线 min–max", " ".join(f"{min(v)}–{max(v)}" for v in baseline), flush=True)
                    print("基线完成。按 j 选择关节；移动后输入 m 角度；u 撤销；q 结束。", flush=True)
                tick += 1
                continue

            if now >= status_due:
                angle_now = mapper.raw_to_urdf_degrees(ARM_JOINT_NAMES[current_joint], raw[current_joint], clip=False)
                print(f"[{now - start:6.1f}s] {current_joint + 1} {ARM_JOINT_NAMES[current_joint]} "
                      f"raw {raw[current_joint]:4}  旧映射 {angle_now:+7.2f}°  已记 {len(marks)} 点", flush=True)
                status_due = now + 2

            if window is not None:
                window["samples"].append(raw[current_joint])
                if len(window["samples"]) >= mark_samples:
                    values = window["samples"]
                    spread = max(values) - min(values)
                    mark = dict(
                        joint=window["joint"],
                        angle_deg=window["angle_deg"],
                        raw=int(round(stats.median(values))),
                        raw_all=list(raw),
                        n=len(values),
                        minimum=min(values),
                        maximum=max(values),
                        median=stats.median(values),
                        std=round(stats.pstdev(values), 3),
                        spread=spread,
                        t=now - start,
                    )
                    window = None
                    if spread > max_spread:
                        log(event="mark_reject", reason="spread", **{k: v for k, v in mark.items() if k != "t"})
                        print(f"  波动 {spread} 格超过 {max_spread}，本次不记录；请保持静止后重按 m。", flush=True)
                    else:
                        marks.append(mark)
                        save(folder / "marks.json", marks)
                        log(event="mark", **{k: v for k, v in mark.items() if k != "t"})
                        print(f"  已记 {mark['joint']} raw={mark['raw']} angle={mark['angle_deg']}° "
                              f"波动 {spread} 格（共 {len(marks)} 点）", flush=True)
                    tick += 1
                    continue

            command = read_command(0) if window is None else None
            if command:
                parts = command.strip().split()
                if not parts:
                    pass
                elif parts[0].lower() in {"q", "quit", "exit"}:
                    break
                elif parts[0].lower() == "u":
                    if marks:
                        removed = marks.pop()
                        save(folder / "marks.json", marks)
                        log(event="undo", joint=removed["joint"], raw=removed["raw"],
                            angle_deg=removed["angle_deg"], remaining=len(marks))
                        print(f"  已撤销 {removed['joint']} {removed['angle_deg']}°，剩余 {len(marks)} 点", flush=True)
                    else:
                        print("  没有可撤销的点。", flush=True)
                elif parts[0].lower() in {"j", "joint"} and len(parts) == 2:
                    wanted = parts[1]
                    if wanted.isdigit() and 1 <= int(wanted) <= len(ARM_JOINT_NAMES):
                        current_joint = int(wanted) - 1
                    elif wanted in ARM_JOINT_NAMES:
                        current_joint = ARM_JOINT_NAMES.index(wanted)
                    else:
                        print("  关节名无效：" + wanted, flush=True)
                    log(event="select_joint", joint=ARM_JOINT_NAMES[current_joint])
                    print(f"  当前关节：{current_joint + 1} {ARM_JOINT_NAMES[current_joint]}", flush=True)
                elif parts[0].lower() in {"m", "mark"}:
                    if window is not None:
                        print("  正在采集上一个标记，请保持不动。", flush=True)
                    elif len(parts) != 2:
                        print("  用法：m <角度deg>", flush=True)
                    else:
                        try:
                            angle = float(parts[1])
                        except ValueError:
                            angle = float("nan")
                        if not math.isfinite(angle):
                            print("  角度必须是有限数值。", flush=True)
                        else:
                            window = dict(joint=ARM_JOINT_NAMES[current_joint], angle_deg=angle,
                                          samples=[raw[current_joint]])
                            log(event="mark_start", joint=window["joint"], angle_deg=angle,
                                raw=raw[current_joint])
                            print(f"  保持不动，采集 {mark_samples} 个样本…", flush=True)
                else:
                    print("  未知命令。j <关节> / m <角度> / u / q", flush=True)
            tick += 1
    if marks:
        save(folder / "marks.json", marks)
    print(f"采集结束，共 {len(marks)} 个标记。", flush=True)
    return marks


def _load_marks(folder):
    path = Path(folder) / "marks.json"
    if not path.is_file():
        raise ValueError(f"找不到 {path}")
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, list):
        raise ValueError("marks.json 必须是列表")
    return data


def fit_joint(joint, marks, *, min_points=3, min_span_deg=30.0,
              max_rms_deg=0.3, max_abs_deg=0.6):
    """Least-squares affine fit angle_deg = slope * raw + intercept."""
    rows = []
    for item in marks:
        if item.get("joint") != joint:
            continue
        raw, angle = item.get("raw"), item.get("angle_deg")
        if type(raw) is not int or isinstance(angle, bool) or not isinstance(angle, (int, float)) or not math.isfinite(angle):
            raise ValueError(f"{joint}: 标记需要整数 raw 和有限 angle_deg")
        rows.append((raw, float(angle)))
    rows.sort()
    n = len(rows)
    result = dict(joint=joint, n=n, accepted=False, warnings=[], reasons=[])
    if n == 0:
        result["reasons"].append("无标记")
        return result
    raws = [r for r, _ in rows]
    angles = [a for _, a in rows]
    raw_span = max(raws) - min(raws)
    angle_span = max(angles) - min(angles)
    result.update(raw_span=raw_span, angle_span=round(angle_span, 4),
                  points=[dict(raw=r, angle_deg=a) for r, a in rows])
    if n < min_points:
        result["reasons"].append(f"点数 {n} < {min_points}")
    if raw_span < 5:
        result["reasons"].append("raw 跨度不足 5 格")
    if angle_span < min_span_deg:
        result["reasons"].append(f"角度跨度 {angle_span:.2f}° < {min_span_deg}°")
    if result["reasons"]:
        return result
    mean_raw = sum(raws) / n
    mean_angle = sum(angles) / n
    sxx = sum((r - mean_raw) ** 2 for r in raws)
    if sxx <= 0:
        result["reasons"].append("raw 方差为零")
        return result
    slope = sum((r - mean_raw) * (a - mean_angle) for r, a in rows) / sxx
    intercept = mean_angle - slope * mean_raw
    residuals = [a - (slope * r + intercept) for r, a in rows]
    rmse = math.sqrt(sum(e * e for e in residuals) / n)
    max_abs = max(abs(e) for e in residuals)
    sst = sum((a - mean_angle) ** 2 for a in angles)
    r2 = 1.0 - sum(e * e for e in residuals) / sst if sst > 0 else 1.0
    result.update(
        slope_deg_per_count=slope,
        intercept_deg=intercept,
        rmse_deg=rmse,
        max_abs_residual_deg=max_abs,
        r2=r2,
        residuals_deg=residuals,
    )
    if slope <= 0:
        result["reasons"].append("斜率为非正，核对角度正方向/测量基准")
    if rmse > max_rms_deg:
        result["reasons"].append(f"RMSE {rmse:.3f}° > {max_rms_deg}°")
    if max_abs > max_abs_deg:
        result["reasons"].append(f"最大残差 {max_abs:.3f}° > {max_abs_deg}°")
    if not 0.10 <= slope <= 0.50:
        result["warnings"].append(f"斜率 {slope:.5f} deg/count 不在常见范围 0.10..0.50")
    result["accepted"] = not result["reasons"]
    return result


def fit_capture(folder, calibration_path, *, min_points=3, min_span_deg=30.0,
                max_rms_deg=0.3, max_abs_deg=0.6, arm="B", output=None):
    folder = Path(folder)
    calibration = load(calibration_path)
    existing = {}
    zero_path = Path(calibration_path).with_suffix(".zero.json")
    if zero_path.is_file():
        existing = json.loads(zero_path.read_text(encoding="utf-8"))
    marks = _load_marks(folder)
    fits = {}
    for joint in ARM_JOINT_NAMES:
        result = fit_joint(joint, marks, min_points=min_points, min_span_deg=min_span_deg,
                           max_rms_deg=max_rms_deg, max_abs_deg=max_abs_deg)
        if result["accepted"]:
            cal = calibration[joint]
            low = result["slope_deg_per_count"] * cal.range_min + result["intercept_deg"]
            high = result["slope_deg_per_count"] * cal.range_max + result["intercept_deg"]
            result["angle_at_range_min_deg"] = low
            result["angle_at_range_max_deg"] = high
            limit = URDF_LIMITS[joint]
            if low < limit.lower_deg - 1e-6 or high > limit.upper_deg + 1e-6:
                result["warnings"].append(
                    f"标定区间映射角度 {low:.2f}..{high:.2f}° 超出 URDF 限位 "
                    f"{limit.lower_deg:.2f}..{limit.upper_deg:.2f}°"
                )
        fits[joint] = result

    accepted = {j: r for j, r in fits.items() if r["accepted"]}
    candidate = json.loads(json.dumps(existing)) if existing else {}
    candidate["schema_version"] = 2
    candidate.setdefault("zero_offset_deg", {})
    offsets = dict(candidate.get("zero_offset_deg", {}))
    affine = dict(candidate.get(RAW_TO_URDF_KEY, {}))
    for joint, result in accepted.items():
        affine[joint] = {
            "slope_deg_per_count": result["slope_deg_per_count"],
            "intercept_deg": result["intercept_deg"],
        }
        offsets.pop(joint, None)
    candidate["zero_offset_deg"] = offsets
    candidate[RAW_TO_URDF_KEY] = affine
    provenance = dict(candidate.get("provenance", {})) if isinstance(candidate.get("provenance"), dict) else {}
    provenance["raw_to_urdf_deg"] = {
        "method": "manual_torque_off_angle_marks_ols",
        "capture": _display_path(folder),
        "joints": {j: {k: r[k] for k in ("n", "rmse_deg", "max_abs_residual_deg", "angle_span")}
                   for j, r in accepted.items()},
    }
    candidate["provenance"] = provenance

    report = dict(
        schema_version=1,
        kind="arm_kinematics_fit",
        arm=arm,
        calibration=str(Path(calibration_path).resolve()),
        calibration_sha256=hashlib.sha256(Path(calibration_path).read_bytes()).hexdigest(),
        thresholds=dict(min_points=min_points, min_span_deg=min_span_deg,
                        max_rms_deg=max_rms_deg, max_abs_deg=max_abs_deg),
        fits=fits,
        accepted=list(accepted),
        candidate_sidecar=str(output.resolve()) if output else None,
    )
    save(folder / "fit.json", report)
    if output is not None and accepted:
        output = Path(output)
        output.parent.mkdir(parents=True, exist_ok=True)
        save(output, candidate)
    return report, candidate


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    cap = commands.add_parser("capture", help="零扭矩手动摆角度并记录详细 trace（默认 B 臂）")
    cap.add_argument("--arm", choices=["B", "A"], default="B")
    cap.add_argument("--calibration", type=Path, help="覆盖标定文件路径；默认用本机配置的现行标定")
    cap.add_argument("--out", type=Path, help="输出目录；默认 local_artifacts/experiments/arm-kinematics/<时间>/<臂>")
    cap.add_argument("--baseline-samples", type=int, default=100)
    cap.add_argument("--mark-samples", type=int, default=25)
    cap.add_argument("--max-spread", type=int, default=3, help="单个标记允许的 raw 峰峰值（默认 3）")
    fitp = commands.add_parser("fit", help="离线拟合采集目录中的 raw->URDF 角度，只写候选 sidecar")
    fitp.add_argument("capture", type=Path)
    fitp.add_argument("--arm", choices=["B", "A"], default=None, help="默认读取采集 meta 的臂标签")
    fitp.add_argument("--calibration", type=Path, help="覆盖标定文件路径")
    fitp.add_argument("--min-points", type=int, default=3)
    fitp.add_argument("--min-span-deg", type=float, default=30.0)
    fitp.add_argument("--max-rms-deg", type=float, default=0.3)
    fitp.add_argument("--max-abs-deg", type=float, default=0.6)
    fitp.add_argument("--output", type=Path, help="候选 sidecar 路径；默认写到采集目录的 sidecar.candidate.json")
    args = parser.parse_args()

    cfg = load_config()
    arms = cfg["arms"]
    if args.command == "capture":
        if not sys.stdin.isatty():
            parser.error("请从交互终端启动 capture")
        if args.baseline_samples < 1 or args.mark_samples < 2 or args.max_spread < 0:
            parser.error("采样参数无效")
        folder = args.out or BASE / datetime.now().strftime("%Y%m%d-%H%M%S-%f") / args.arm
        label = args.arm
        asset = ARMS[label]
        settings = dict(arms[asset])
        if args.calibration is not None:
            settings["calibration"] = str(args.calibration.resolve())
        with connect(settings) as bus:
            with line_commands() as read_command:
                capture(label, settings, folder, bus, read_command,
                        baseline_samples=args.baseline_samples, mark_samples=args.mark_samples,
                        max_spread=args.max_spread)
        return 0

    folder = args.capture.resolve()
    meta_path = folder / "meta.json"
    meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.is_file() else {}
    arm = args.arm or meta.get("arm") or "B"
    if arm not in ARMS:
        raise SystemExit(f"未知臂标签：{arm}")
    calibration_path = args.calibration or ROOT / arms[ARMS[arm]]["calibration"]
    if meta_path.is_file():
        digest = hashlib.sha256(Path(calibration_path).read_bytes()).hexdigest()
        if meta.get("original_sha256") and meta["original_sha256"] != digest:
            raise SystemExit("标定文件与采集时的 original_sha256 不一致，拒绝拟合；请核对路径或重新采集。")
    output = args.output or folder / "sidecar.candidate.json"
    report, _ = fit_capture(
        folder, calibration_path, min_points=args.min_points, min_span_deg=args.min_span_deg,
        max_rms_deg=args.max_rms_deg, max_abs_deg=args.max_abs_deg, arm=arm, output=output,
    )
    print("关节                 n   span°  斜率deg/count  截距°     RMSE°   最大残差°  结果")
    for joint in ARM_JOINT_NAMES:
        r = report["fits"][joint]
        slope = f"{r['slope_deg_per_count']:.6f}" if "slope_deg_per_count" in r else "-"
        intercept = f"{r['intercept_deg']:.3f}" if "intercept_deg" in r else "-"
        rmse = f"{r['rmse_deg']:.3f}" if "rmse_deg" in r else "-"
        max_abs = f"{r['max_abs_residual_deg']:.3f}" if "max_abs_residual_deg" in r else "-"
        verdict = "通过" if r["accepted"] else "拒绝：" + "；".join(r["reasons"])
        print(f"{joint:<16} {r['n']:>3} {r.get('angle_span', 0):>6.2f} {slope:>14} "
              f"{intercept:>8} {rmse:>7} {max_abs:>9}  {verdict}")
        for warning in r.get("warnings", []):
            print(f"    警告：{warning}")
    print(f"拟合报告：{folder / 'fit.json'}")
    if report["accepted"]:
        print(f"候选 sidecar：{output}（原标定和 sidecar 未修改）")
        return 0
    print("没有通过阈值的关节；未生成可用候选。")
    return 1


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\n已停止，保留已采数据。")
        raise SystemExit(130) from None
    except (OSError, RuntimeError, ValueError, EOFError) as exc:
        raise SystemExit(f"停止：{exc}") from None
