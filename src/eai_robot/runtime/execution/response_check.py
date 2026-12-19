"""Hardware-free command profiles and metrics for continuous-control checks.

Traces are JSONL with normalized calibrated joint commands and measured
positions ([-100, 100] for the five arm joints and [0, 100] for the gripper).
No device or hardware-owning module is imported here.
"""

from __future__ import annotations

from collections import defaultdict
import json
import math
from pathlib import Path
from typing import Any, Iterable, Mapping, Sequence

import numpy as np

from eai_robot.calibration.servo.results import JOINTS

JOINT_LABELS = ("肩转", "肩抬", "肘", "腕俯仰", "腕滚转", "夹爪")
DEFAULT_TRACK_AXES = ("shoulder_lift", "elbow_flex")


def _cal_field(calibration: Any, name: str, field: str) -> float:
    joint = calibration[name]
    value = joint[field] if isinstance(joint, Mapping) else getattr(joint, field)
    if isinstance(value, bool):
        if field != "drive_mode":
            raise ValueError(f"{name}.{field} 必须是数值")
        return float(value)
    if not isinstance(value, (int, float)):
        raise ValueError(f"{name}.{field} 必须是数值")
    return float(value)


def raw_to_points(raw: Sequence[float], calibration: Any) -> np.ndarray:
    """Convert raw SCS215 encoder counts to calibrated normalized points."""
    values = np.asarray(raw, dtype=float)
    if values.shape != (len(JOINTS),) or not np.isfinite(values).all():
        raise ValueError("raw must contain six finite encoder counts")
    result = np.empty(len(JOINTS), dtype=float)
    for index, name in enumerate(JOINTS):
        low = _cal_field(calibration, name, "range_min")
        high = _cal_field(calibration, name, "range_max")
        drive = _cal_field(calibration, name, "drive_mode")
        if high <= low:
            raise ValueError(f"{name}: invalid calibration range")
        if name == "gripper":
            normalized = (values[index] - low) / (high - low) * 100.0
            result[index] = 100.0 - normalized if drive else normalized
        else:
            normalized = (values[index] - low) / (high - low) * 200.0 - 100.0
            result[index] = -normalized if drive else normalized
    return result


def validate_command(command: Sequence[float], name: str = "command") -> np.ndarray:
    values = np.asarray(command, dtype=float)
    if values.shape != (len(JOINTS),) or not np.isfinite(values).all():
        raise ValueError(f"{name} 必须是六个有限数值")
    if np.any(values[:5] < -100) or np.any(values[:5] > 100):
        raise ValueError(f"{name} 前五轴超出 -100..100")
    if values[5] < 0 or values[5] > 100:
        raise ValueError(f"{name} 夹爪超出 0..100")
    return values


def _smootherstep(value: np.ndarray | float) -> np.ndarray | float:
    x = np.clip(value, 0.0, 1.0)
    return x * x * x * (x * (x * 6.0 - 15.0) + 10.0)


def _freq_name(frequency_hz: float) -> str:
    return f"{frequency_hz:g}Hz"


def generate_track(
    center: Sequence[float],
    *,
    hz: float = 15.0,
    amplitude: float = 3.0,
    frequencies: Sequence[float] = (0.1, 0.2, 0.3),
    cycles: float = 2.0,
    axes: Sequence[str] = DEFAULT_TRACK_AXES,
    phase_degrees: float = 90.0,
    ramp_s: float = 0.4,
    settle_s: float = 0.3,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """Generate tapered joint-space sinusoids with per-axis phase offsets."""
    base = validate_command(center, "center")
    if not math.isfinite(hz) or hz <= 0:
        raise ValueError("hz 必须为正有限数")
    if not math.isfinite(amplitude) or amplitude <= 0:
        raise ValueError("amplitude 必须为正有限数")
    if not math.isfinite(cycles) or cycles <= 0:
        raise ValueError("cycles 必须为正有限数")
    if not math.isfinite(phase_degrees):
        raise ValueError("phase_degrees 必须有限")
    if ramp_s < 0 or settle_s < 0 or not (math.isfinite(ramp_s) and math.isfinite(settle_s)):
        raise ValueError("ramp_s 和 settle_s 必须为非负有限数")
    if not frequencies:
        raise ValueError("至少需要一个频率")
    axes = tuple(axes)
    if not axes or len(set(axes)) != len(axes):
        raise ValueError("axes 必须是不重复的关节名")
    try:
        axis_indices = [JOINTS.index(axis) for axis in axes]
    except ValueError as exc:
        raise ValueError(f"未知关节名：{exc}") from exc

    samples: list[dict[str, Any]] = []
    trials: list[dict[str, Any]] = []
    elapsed = 0.0
    used_names: set[str] = set()
    for frequency in frequencies:
        if not math.isfinite(frequency) or frequency <= 0:
            raise ValueError("频率必须为正有限数")
        name = _freq_name(float(frequency))
        suffix = 2
        while name in used_names:
            name = f"{_freq_name(float(frequency))}-{suffix}"
            suffix += 1
        used_names.add(name)
        steady_s = cycles / frequency
        duration = ramp_s + steady_s + ramp_s + settle_s
        tick_count = int(math.ceil(duration * hz))
        for tick in range(tick_count + 1):
            if samples and tick == 0:
                # The previous trial's final settle sample is already center at this time.
                continue
            local_t = min(tick / hz, duration)
            if local_t < ramp_s:
                envelope = float(_smootherstep(local_t / ramp_s)) if ramp_s > 0 else 1.0
                stage = "ramp_in"
            elif local_t < ramp_s + steady_s:
                envelope = 1.0
                stage = "steady"
            elif local_t < 2 * ramp_s + steady_s:
                progress = (local_t - ramp_s - steady_s) / ramp_s if ramp_s > 0 else 1.0
                envelope = 1.0 - float(_smootherstep(progress))
                stage = "ramp_out"
            else:
                envelope = 0.0
                stage = "settle"
            command = base.copy()
            for order, axis_index in enumerate(axis_indices):
                angle = 2 * math.pi * frequency * local_t + math.radians(order * phase_degrees)
                command[axis_index] += amplitude * envelope * math.sin(angle)
            validate_command(command, f"{name} 命令")
            samples.append(
                {
                    "t": elapsed + local_t,
                    "stage": stage,
                    "trial": name,
                    "command": command.tolist(),
                }
            )
        trials.append(
            {
                "id": name,
                "frequency_hz": float(frequency),
                "cycles": float(cycles),
                "amplitude_points": float(amplitude),
                "axes": list(axes),
                "phase_degrees": float(phase_degrees),
                "ramp_s": float(ramp_s),
                "steady_start_s": elapsed + ramp_s,
                "steady_end_s": elapsed + ramp_s + steady_s,
                "duration_s": duration,
            }
        )
        elapsed += duration
    # The final sample belongs to the last settle segment at center.
    return samples, trials


def _transition_samples(
    start: np.ndarray,
    end: np.ndarray,
    *,
    start_t: float,
    duration_s: float,
    hz: float,
    stage: str,
    trial: str,
) -> tuple[list[dict[str, Any]], float]:
    steps = max(1, int(math.ceil(duration_s * hz)))
    samples = []
    for tick in range(steps + 1):
        local_t = duration_s * tick / steps
        fraction = float(_smootherstep(tick / steps))
        command = validate_command(start + (end - start) * fraction, f"{trial}/{stage}")
        samples.append(
            {
                "t": start_t + local_t,
                "stage": stage,
                "trial": trial,
                "command": command.tolist(),
            }
        )
    return samples, start_t + duration_s


def generate_load(
    center: Sequence[float],
    targets: Sequence[Mapping[str, Any]],
    *,
    hz: float = 15.0,
    move_s: float = 2.0,
    hold_s: float = 2.0,
    hold_settle_s: float = 0.5,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """Generate slow moves to target poses, holds and returns to center."""
    base = validate_command(center, "center")
    if not math.isfinite(hz) or hz <= 0:
        raise ValueError("hz 必须为正有限数")
    if not (math.isfinite(move_s) and move_s > 0):
        raise ValueError("move_s 必须为正有限数")
    if not (math.isfinite(hold_s) and hold_s > 0):
        raise ValueError("hold_s 必须为正有限数")
    if not (math.isfinite(hold_settle_s) and 0 <= hold_settle_s < hold_s):
        raise ValueError("hold_settle_s 必须满足 0 <= hold_settle_s < hold_s")
    if not targets:
        targets = [{"name": "ready", "target": base.tolist()}]

    samples: list[dict[str, Any]] = []
    metadata: list[dict[str, Any]] = []
    elapsed = 0.0
    names = set()
    for index, item in enumerate(targets):
        name = str(item.get("name") or f"pose{index + 1}")
        if not name or name in names:
            raise ValueError(f"测点名称无效或重复：{name}")
        names.add(name)
        target = validate_command(item["target"], f"{name} 目标")
        moved = not np.allclose(base, target, rtol=0, atol=1e-9)
        if moved:
            segment, elapsed = _transition_samples(
                base, target, start_t=elapsed, duration_s=move_s, hz=hz,
                stage="move_out", trial=name,
            )
            samples.extend(segment)
        hold_start = elapsed
        hold_steps = max(1, int(math.ceil(hold_s * hz)))
        for tick in range(hold_steps + 1):
            local_t = min(hold_s, tick / hz)
            stage = "hold_settle" if local_t < hold_settle_s else "hold"
            command = validate_command(target if stage != "hold_settle" or local_t >= hold_settle_s else target,
                                       f"{name}/{stage}")
            # The command is already at target during the settle window.
            samples.append(
                {
                    "t": hold_start + local_t,
                    "stage": stage,
                    "trial": name,
                    "command": command.tolist(),
                }
            )
        elapsed += hold_s
        if moved:
            segment, elapsed = _transition_samples(
                target, base, start_t=elapsed, duration_s=move_s, hz=hz,
                stage="move_back", trial=name,
            )
            samples.extend(segment)
        metadata.append(
            {
                "name": name,
                "target": target.tolist(),
                "moved": moved,
                "move_s": float(move_s),
                "hold_s": float(hold_s),
                "hold_settle_s": float(hold_settle_s),
                "start_s": hold_start,
            }
        )
    return samples, metadata


def read_trace(source: str | Path | Iterable[Mapping[str, Any]]) -> list[dict[str, Any]]:
    if isinstance(source, (str, Path)):
        rows: list[dict[str, Any]] = []
        with Path(source).open(encoding="utf-8") as stream:
            for number, line in enumerate(stream, 1):
                if not line.strip():
                    continue
                try:
                    row = json.loads(line)
                except json.JSONDecodeError as exc:
                    raise ValueError(f"trace 第 {number} 行不是有效 JSON") from exc
                if not isinstance(row, dict):
                    raise ValueError(f"trace 第 {number} 行不是对象")
                rows.append(row)
        return rows
    rows = []
    for row in source:
        if not isinstance(row, Mapping):
            raise ValueError("trace 行必须是对象")
        rows.append(dict(row))
    return rows


def _ordered_sent(sent: Any) -> np.ndarray | None:
    if sent is None:
        return None
    if isinstance(sent, Mapping):
        if not sent:
            return None
        values = []
        for name in JOINTS:
            key = name if name in sent else f"{name}.pos"
            if key not in sent:
                raise ValueError(f"sent 缺少关节 {name}")
            values.append(float(sent[key]))
        return np.asarray(values, dtype=float)
    array = np.asarray(sent, dtype=float)
    if array.shape != (len(JOINTS),):
        raise ValueError("sent 必须包含六个关节")
    return array


def _wrap_deg(angle: float) -> float:
    return float((angle + 180.0) % 360.0 - 180.0)


def _rms(values: np.ndarray) -> float:
    if values.size == 0:
        return 0.0
    return float(np.sqrt(np.mean(np.square(values))))


def _max_abs(values: np.ndarray) -> float:
    return float(np.max(np.abs(values))) if values.size else 0.0


def fit_sinusoid(t: Sequence[float], values: Sequence[float], frequency_hz: float) -> dict[str, float]:
    """Least-squares constant + drift + sinusoid fit at a known frequency."""
    times = np.asarray(t, dtype=float)
    data = np.asarray(values, dtype=float)
    if times.shape != data.shape or times.ndim != 1 or len(times) < 5:
        raise ValueError("正弦拟合至少需要 5 个样本")
    if not np.isfinite(times).all() or not np.isfinite(data).all():
        raise ValueError("正弦拟合输入包含非有限值")
    if not math.isfinite(frequency_hz) or frequency_hz <= 0:
        raise ValueError("frequency_hz 必须为正有限数")
    if np.ptp(times) <= 0:
        raise ValueError("正弦拟合时间跨度为零")
    centered = times - times.mean()
    omega = 2 * math.pi * frequency_hz
    basis = np.column_stack(
        (
            np.ones(len(times)),
            centered,
            np.sin(omega * times),
            np.cos(omega * times),
        )
    )
    coefficients, *_ = np.linalg.lstsq(basis, data, rcond=None)
    fitted = basis @ coefficients
    sin_coef, cos_coef = float(coefficients[2]), float(coefficients[3])
    amplitude = float(math.hypot(sin_coef, cos_coef))
    phase_deg = math.degrees(math.atan2(cos_coef, sin_coef))
    residual = data - fitted
    return {
        "amplitude": amplitude,
        "phase_deg": phase_deg,
        "offset": float(coefficients[0]),
        "drift_per_s": float(coefficients[1]),
        "residual_rms": _rms(residual),
        "residual_max": _max_abs(residual),
    }


def _sample_rows(
    rows: Iterable[Mapping[str, Any]],
    *,
    trial: str | None = None,
    stages: set[str] | None = None,
) -> list[dict[str, Any]]:
    selected = []
    for row in rows:
        if row.get("event") != "sample":
            continue
        if trial is not None and row.get("trial") != trial:
            continue
        if stages is not None and row.get("stage") not in stages:
            continue
        if "command" not in row or "measured" not in row or "t" not in row:
            raise ValueError("sample 行缺少 command/measured/t")
        selected.append(dict(row))
    return selected


def _supply_stats(rows: Iterable[Mapping[str, Any]]) -> dict[str, Any]:
    voltages: list[float] = []
    loads: list[float] = []
    for row in rows:
        supply = row.get("supply")
        if not isinstance(supply, Mapping):
            continue
        for item in supply.values():
            if not isinstance(item, Mapping):
                continue
            if "voltage" in item and item["voltage"] is not None:
                voltages.append(float(item["voltage"]) / 10.0)
            if "load" in item and item["load"] is not None:
                loads.append(float(item["load"]))
    return {
        "min_voltage_v": min(voltages) if voltages else None,
        "max_abs_load": max((abs(value) for value in loads), default=None),
    }


def analyze_track(
    rows_or_path: str | Path | Iterable[Mapping[str, Any]],
    trials: Sequence[Mapping[str, Any]],
    *,
    hz: float,
) -> dict[str, Any]:
    rows = read_trace(rows_or_path)
    track_rows = [
        row for row in rows
        if row.get("event") == "sample" and "command" in row and "measured" in row and "t" in row
    ]
    if not track_rows:
        raise ValueError("trace 中没有动态跟踪样本")
    all_times = np.asarray([float(row["t"]) for row in track_rows], dtype=float)
    differences = np.diff(all_times)
    actual_hz = float(1.0 / np.median(differences)) if len(differences) and np.median(differences) > 0 else None
    scheduled = [row.get("t_sched") for row in track_rows if row.get("t_sched") is not None]
    lateness_ms = [
        1000.0 * (float(row["t"]) - float(row["t_sched"]))
        for row in track_rows if row.get("t_sched") is not None
    ]
    write_ms = [float(row["write_ms"]) for row in track_rows if row.get("write_ms") is not None]
    timing = {
        "nominal_hz": float(hz),
        "achieved_hz_median": actual_hz,
        "sample_interval_std_ms": float(np.std(differences) * 1000.0) if len(differences) else None,
        "sample_interval_max_ms": float(np.max(differences) * 1000.0) if len(differences) else None,
        "max_lateness_ms": max(lateness_ms) if lateness_ms else None,
        "write_ms_median": float(np.median(write_ms)) if write_ms else None,
        "write_ms_max": max(write_ms) if write_ms else None,
    }

    trial_reports: list[dict[str, Any]] = []
    for trial in trials:
        trial_id = str(trial["id"])
        frequency = float(trial["frequency_hz"])
        axes = [str(axis) for axis in trial["axes"]]
        amplitude = float(trial["amplitude_points"])
        steady = _sample_rows(rows, trial=trial_id, stages={"steady"})
        if len(steady) < 8:
            raise ValueError(f"{trial_id}: steady 样本不足，无法拟合")
        times = np.asarray([float(row["t"]) for row in steady], dtype=float)
        commands = np.asarray([row["command"] for row in steady], dtype=float)
        measured = np.asarray([row["measured"] for row in steady], dtype=float)
        if commands.shape != (len(steady), len(JOINTS)) or measured.shape != commands.shape:
            raise ValueError(f"{trial_id}: command/measured 必须是六轴数组")
        axis_reports: dict[str, Any] = {}
        overall_error = measured - commands
        for axis in axes:
            index = JOINTS.index(axis)
            command_fit = fit_sinusoid(times, commands[:, index], frequency)
            measured_fit = fit_sinusoid(times, measured[:, index], frequency)
            command_amp = command_fit["amplitude"]
            measured_amp = measured_fit["amplitude"]
            ratio = measured_amp / command_amp if command_amp > 1e-9 else None
            phase_lag = _wrap_deg(command_fit["phase_deg"] - measured_fit["phase_deg"])
            residual = measured[:, index] - (
                measured_fit["offset"]
                + measured_fit["drift_per_s"] * (times - times.mean())
                + measured_fit["amplitude"] * np.sin(
                    2 * math.pi * frequency * times
                    + math.radians(measured_fit["phase_deg"])
                )
            )
            second_diff = np.diff(measured[:, index], n=2)
            error = overall_error[:, index]
            velocity = np.diff(commands[:, index])
            reversals: list[int] = []
            for k in range(1, len(velocity)):
                if velocity[k - 1] == 0 or velocity[k] == 0:
                    continue
                if np.sign(velocity[k - 1]) != np.sign(velocity[k]):
                    reversals.append(k)
            reversal_errors = []
            for index_k in reversals:
                for neighbour in (index_k - 1, index_k, index_k + 1):
                    if 0 <= neighbour < len(error):
                        reversal_errors.append(error[neighbour])
            reversal_array = np.asarray(reversal_errors, dtype=float)
            axis_reports[axis] = {
                "command_amplitude_points": command_amp,
                "measured_amplitude_points": measured_amp,
                "amplitude_ratio": ratio,
                "phase_lag_deg": phase_lag,
                "command_phase_deg": command_fit["phase_deg"],
                "measured_phase_deg": measured_fit["phase_deg"],
                "tracking_error_rms_points": _rms(error),
                "tracking_error_max_points": _max_abs(error),
                "fit_residual_rms_points": measured_fit["residual_rms"],
                "fit_residual_max_points": measured_fit["residual_max"],
                "residual_second_diff_rms_points": _rms(second_diff),
                "drift_per_s_points": measured_fit["drift_per_s"],
                "reversal_error_rms_points": _rms(reversal_array),
                "reversal_error_max_points": _max_abs(reversal_array),
            }
        report: dict[str, Any] = {
            "id": trial_id,
            "frequency_hz": frequency,
            "amplitude_points": amplitude,
            "axes": axes,
            "steady_sample_count": len(steady),
            "axes_metrics": axis_reports,
            "all_axis_tracking_error_rms_points": _rms(overall_error),
            "all_axis_tracking_error_max_points": _max_abs(overall_error),
        }
        if len(axes) == 2 and amplitude > 0:
            first, second = (JOINTS.index(axis) for axis in axes)
            first_mean = float(np.mean(measured[:, first]))
            second_mean = float(np.mean(measured[:, second]))
            radius = np.sqrt(
                ((measured[:, first] - first_mean) / amplitude) ** 2
                + ((measured[:, second] - second_mean) / amplitude) ** 2
            )
            first_fit = fit_sinusoid(times, measured[:, first], frequency)
            second_fit = fit_sinusoid(times, measured[:, second], frequency)
            report["circle"] = {
                "radius_mean_ratio": float(np.mean(radius)),
                "radius_min_ratio": float(np.min(radius)),
                "radius_max_ratio": float(np.max(radius)),
                "roundness_min_over_max": float(np.min(radius) / np.max(radius)) if np.max(radius) > 1e-9 else None,
                "measured_phase_difference_deg": _wrap_deg(second_fit["phase_deg"] - first_fit["phase_deg"]),
                "expected_phase_difference_deg": float(trial.get("phase_degrees", 90.0)),
                "quadrature_error_deg": _wrap_deg(
                    (second_fit["phase_deg"] - first_fit["phase_deg"])
                    - float(trial.get("phase_degrees", 90.0))
                ),
            }
        trial_reports.append(report)

    command_steps = []
    for trial in trials:
        trial_rows = _sample_rows(rows, trial=str(trial["id"]))
        commands = np.asarray([row["command"] for row in trial_rows], dtype=float)
        if len(commands) > 1:
            command_steps.extend(np.abs(np.diff(commands, axis=0)).ravel().tolist())
    return {
        "timing": timing,
        "command_step_max_points": max(command_steps) if command_steps else None,
        "supply": _supply_stats(track_rows),
        "trials": trial_reports,
    }


def analyze_load(
    rows_or_path: str | Path | Iterable[Mapping[str, Any]],
    targets: Sequence[Mapping[str, Any]],
    *,
    hz: float,
) -> dict[str, Any]:
    rows = read_trace(rows_or_path)
    all_samples = [
        row for row in rows
        if row.get("event") == "sample" and "command" in row and "measured" in row and "t" in row
    ]
    if not all_samples:
        raise ValueError("trace 中没有负载样本")
    all_times = np.asarray([float(row["t"]) for row in all_samples], dtype=float)
    differences = np.diff(all_times)
    timing = {
        "nominal_hz": float(hz),
        "achieved_hz_median": float(1.0 / np.median(differences)) if len(differences) and np.median(differences) > 0 else None,
    }
    trial_reports = []
    for target_info in targets:
        name = str(target_info["name"])
        target = validate_command(target_info["target"], f"{name} target")
        hold_rows = _sample_rows(rows, trial=name, stages={"hold"})
        if len(hold_rows) < 5:
            raise ValueError(f"{name}: hold 样本不足")
        times = np.asarray([float(row["t"]) for row in hold_rows], dtype=float)
        measured = np.asarray([row["measured"] for row in hold_rows], dtype=float)
        error = measured - target
        sag_mean = np.mean(error, axis=0)
        if np.ptp(times) > 0:
            drift = np.polyfit(times - times.mean(), error, 1)[0]
        else:
            drift = np.zeros(len(JOINTS))
        ptp = np.ptp(error, axis=0)
        move_rows = _sample_rows(rows, trial=name, stages={"move_out", "move_back"})
        move_errors = []
        if move_rows:
            move_measured = np.asarray([row["measured"] for row in move_rows], dtype=float)
            move_commands = np.asarray([row["command"] for row in move_rows], dtype=float)
            move_errors = (move_measured - move_commands).ravel().tolist()
        trial_report: dict[str, Any] = {
            "name": name,
            "target_points": target.tolist(),
            "hold_sample_count": len(hold_rows),
            "sag_mean_points": sag_mean.tolist(),
            "sag_max_abs_points": _max_abs(sag_mean),
            "sag_per_axis": {
                JOINT_LABELS[i]: float(sag_mean[i]) for i in range(len(JOINTS))
            },
            "drift_per_s_points": drift.tolist(),
            "drift_max_abs_points_per_s": _max_abs(drift),
            "oscillation_ptp_points": ptp.tolist(),
            "oscillation_max_ptp_points": float(np.max(ptp)),
            "hold_tracking_rms_points": _rms(error),
            "hold_tracking_max_points": _max_abs(error),
            "move_sample_count": len(move_rows),
            "move_tracking_rms_points": _rms(np.asarray(move_errors)),
            "move_tracking_max_points": _max_abs(np.asarray(move_errors)),
            "supply": _supply_stats(_sample_rows(rows, trial=name)),
        }
        trial_reports.append(trial_report)
    overall = {
        "max_sag_abs_points": max((item["sag_max_abs_points"] for item in trial_reports), default=0.0),
        "max_drift_abs_points_per_s": max((item["drift_max_abs_points_per_s"] for item in trial_reports), default=0.0),
        "max_oscillation_ptp_points": max((item["oscillation_max_ptp_points"] for item in trial_reports), default=0.0),
        "max_move_tracking_error_points": max((item["move_tracking_max_points"] for item in trial_reports), default=0.0),
        "supply": _supply_stats(all_samples),
    }
    return {"timing": timing, "trials": trial_reports, "overall": overall}


def analyze_reset(
    rows_or_path: str | Path | Iterable[Mapping[str, Any]],
    *,
    calibration: Any,
    target_points: Sequence[float],
) -> dict[str, Any]:
    rows = read_trace(rows_or_path)
    target = validate_command(target_points, "target_points")
    samples: list[dict[str, Any]] = []
    events: dict[str, int] = defaultdict(int)
    retry_events = 0
    settled_raw = None
    supply_voltages: list[float] = []
    supply_loads: list[float] = []
    for row in rows:
        event_name = row.get("event")
        if isinstance(event_name, str):
            events[event_name] += 1
        if "retry_band" in row:
            retry_events += 1
        if "settled" in row and row["settled"] is not None:
            settled_raw = np.asarray(row["settled"], dtype=float)
        supply = row.get("supply")
        if isinstance(supply, Mapping):
            for item in supply.values():
                if isinstance(item, Mapping):
                    if "voltage" in item and item["voltage"] is not None:
                        supply_voltages.append(float(item["voltage"]) / 10.0)
                    if "load" in item and item["load"] is not None:
                        supply_loads.append(abs(float(item["load"])))
        if "raw" not in row:
            continue
        measured = raw_to_points(row["raw"], calibration)
        sent = _ordered_sent(row.get("sent"))
        samples.append(
            {
                "t": float(row.get("t", 0.0)),
                "attempt": int(row.get("attempt", 1)),
                "index": row.get("index"),
                "measured": measured,
                "sent": sent,
                "supply": supply if isinstance(supply, Mapping) else None,
            }
        )
    if not samples:
        raise ValueError("reset trace 中没有采样行")

    tracking_errors: list[np.ndarray] = []
    command_steps: list[float] = []
    last_commands: dict[int, np.ndarray] = {}
    for sample in samples:
        attempt = sample["attempt"]
        command = sample["sent"]
        if command is not None:
            last_commands[attempt] = command
        else:
            command = last_commands.get(attempt)
        if command is None:
            continue
        tracking_errors.append(sample["measured"] - command)
        if sample["sent"] is not None:
            # Step errors are collected from consecutive accepted commands below.
            pass
    previous_by_attempt: dict[int, np.ndarray] = {}
    for sample in samples:
        if sample["sent"] is None:
            continue
        attempt = sample["attempt"]
        previous = previous_by_attempt.get(attempt)
        if previous is not None:
            command_steps.extend(np.abs(sample["sent"] - previous).tolist())
        previous_by_attempt[attempt] = sample["sent"]

    measured_stack = np.stack([sample["measured"] for sample in samples])
    if settled_raw is not None:
        final_points = raw_to_points(settled_raw, calibration)
    else:
        final_points = measured_stack[-1]
    endpoint_error = final_points - target
    attempts = max(sample["attempt"] for sample in samples)
    start_points = measured_stack[0]
    direction = np.sign(target - start_points)
    overshoot = (measured_stack - target) * direction
    overshoot_per_axis = np.maximum(0.0, np.max(overshoot, axis=0))
    tracking_array = np.stack(tracking_errors) if tracking_errors else np.empty((0, len(JOINTS)))
    return {
        "sample_count": len(samples),
        "attempts": attempts,
        "retry_bands": retry_events,
        "duration_s": float(samples[-1]["t"] - samples[0]["t"]),
        "endpoint": {
            "measured_points": final_points.tolist(),
            "target_points": target.tolist(),
            "error_points": endpoint_error.tolist(),
            "max_abs_error_points": _max_abs(endpoint_error),
        },
        "tracking": {
            "max_abs_points": _max_abs(tracking_array) if tracking_array.size else None,
            "rms_points": _rms(tracking_array) if tracking_array.size else None,
            "per_axis_max_points": (
                np.max(np.abs(tracking_array), axis=0).tolist() if tracking_array.size else None
            ),
        },
        "command": {
            "max_step_points": max(command_steps) if command_steps else None,
            "sample_count": len(samples),
        },
        "overshoot": {
            "max_points": float(np.max(overshoot_per_axis)),
            "per_axis_points": overshoot_per_axis.tolist(),
        },
        "supply": {
            "min_voltage_v": min(supply_voltages) if supply_voltages else None,
            "max_abs_load": max(supply_loads) if supply_loads else None,
            "dip_events": events.get("supply_dip", 0),
            "recovered_events": events.get("supply_recovered", 0),
            "bad_events": events.get("supply_bad", 0),
        },
        "errors": {
            "incomplete": events.get("incomplete", 0),
            "precision_miss": events.get("precision_miss", 0),
            "error_events": events.get("error", 0),
        },
    }


def format_summary(mode: str, metrics: Mapping[str, Any]) -> str:
    """Short terminal summary for a control-check report."""
    if mode == "reset":
        endpoint = metrics["endpoint"]
        tracking = metrics["tracking"]
        supply = metrics["supply"]
        tracking_max = tracking["max_abs_points"]
        tracking_text = f"{tracking_max:.2f}" if tracking_max is not None else "无"
        step = metrics["command"]["max_step_points"]
        return (
            f"回位样本 {metrics['sample_count']} 帧，尝试 {metrics['attempts']} 次，"
            f"耗时 {metrics['duration_s']:.2f} s；终点最大误差 "
            f"{endpoint['max_abs_error_points']:.2f} 点，跟踪最大 {tracking_text} 点，"
            f"最大单步 {step} 点，超调 {metrics['overshoot']['max_points']:.2f} 点，"
            f"最低电压 {supply['min_voltage_v']} V，最大负载 {supply['max_abs_load']}"
        )
    if mode == "track":
        timing = metrics["timing"]
        lines = [
            f"跟踪样本节奏中位 {timing['achieved_hz_median']} Hz（目标 {timing['nominal_hz']}），"
            f"最大迟到 {timing['max_lateness_ms']} ms，最大指令步长 {metrics['command_step_max_points']} 点"
        ]
        for trial in metrics["trials"]:
            axis_text = []
            for axis, values in trial["axes_metrics"].items():
                axis_text.append(
                    f"{axis}: 幅值比 {values['amplitude_ratio']}, 相位滞后 {values['phase_lag_deg']:.1f}°, "
                    f"误差RMS {values['tracking_error_rms_points']:.2f}, 最大 {values['tracking_error_max_points']:.2f}, "
                    f"拟合残差RMS {values['fit_residual_rms_points']:.2f}"
                )
            circle = trial.get("circle")
            if circle:
                axis_text.append(
                    f"圆度 {circle['roundness_min_over_max']:.3f}, 半径比 "
                    f"{circle['radius_min_ratio']:.3f}..{circle['radius_max_ratio']:.3f}"
                )
            lines.append(f"  {trial['id']}: " + "；".join(axis_text))
        return "\n".join(lines)
    if mode == "load":
        lines = []
        for trial in metrics["trials"]:
            lines.append(
                f"  {trial['name']}: 稳态下垂 {trial['sag_max_abs_points']:.2f} 点，"
                f"漂移 {trial['drift_max_abs_points_per_s']:.3f} 点/s，"
                f"振荡峰峰值 {trial['oscillation_max_ptp_points']:.2f} 点，"
                f"移动最大误差 {trial['move_tracking_max_points']:.2f} 点"
            )
        return "\n".join(lines)
    return json.dumps(metrics, ensure_ascii=False, indent=2)
