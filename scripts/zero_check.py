"""Read-only B-arm zero-pose check: raw counts, diagnostics and URDF geometry.

Never writes torque, goals, EEPROM or calibration files. Requires all joints
torque-off and status clear before sampling. Captures one held pose, saves it
under local_artifacts/experiments/arm-zero/<timestamp>/<label>.json, and prints
the model angles/geometry so the physical pose can be compared with the model.
"""
from __future__ import annotations

import argparse
from datetime import datetime
import json
from pathlib import Path
import time

import numpy as np

from eai_robot.config import ROOT, load_config
from eai_robot.control.kinematics.joint_mapping import (
    ARM_JOINT_NAMES,
    SO101JointMapper,
    load_sidecar,
)
from eai_robot.control.kinematics.urdf_fk import (
    URDFFK,
    _axis_angle_transform,
    _origin_transform,
)
from eai_robot.hardware.robots.so101 import make_robot

URDF = ROOT / "src/eai_robot/control/kinematics/so101_new_calib.urdf"


def chain_positions(solver: URDFFK, joint_degrees: np.ndarray):
    positions = dict(zip(ARM_JOINT_NAMES, joint_degrees, strict=True))
    transform = np.eye(4)
    out = []
    for joint in solver.chain:
        transform = transform @ _origin_transform(joint.xyz, joint.rpy)
        origin = transform[:3, 3].copy()
        if joint.joint_type in {"revolute", "continuous"}:
            transform = transform @ _axis_angle_transform(
                joint.axis, np.deg2rad(positions[joint.name])
            )
        out.append((joint.name, origin))
    return out


def angle_between(vec, ref) -> float:
    cosine = float(np.dot(vec, ref) / (np.linalg.norm(vec) * np.linalg.norm(ref)))
    return float(np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0))))


def main() -> int:
    cfg = load_config()
    arm = cfg["arms"]["arm_02"]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--label", default="pose", help="本次姿态标签，如 vertical / pose1")
    parser.add_argument("--port", default=arm["port"], help="默认取本机 arm_02 串口")
    parser.add_argument("--calibration", type=Path, default=None,
                        help="默认取本机 arm_02 现行标定文件")
    parser.add_argument("--samples", type=int, default=10)
    parser.add_argument("--interval", type=float, default=0.1)
    parser.add_argument("--output-dir", type=Path, default=None)
    args = parser.parse_args()
    if args.samples < 1 or args.interval < 0:
        parser.error("samples 必须 >= 1，interval 必须 >= 0")

    calibration_path = (
        args.calibration.resolve()
        if args.calibration is not None
        else (ROOT / arm["calibration"]).resolve()
    )
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    out_dir = args.output_dir or (ROOT / "local_artifacts/experiments/arm-zero" / stamp)
    out = out_dir / f"{args.label}.json"
    if out.exists():
        raise SystemExit(f"输出已存在，拒绝覆盖：{out}")

    robot = make_robot(args.port, "scs215_so101", calibration_path=calibration_path)
    robot.bus.connect(handshake=False)
    try:
        torque = {
            name: int(robot.bus.read("Torque_Enable", name, normalize=False, num_retry=3))
            for name in ARM_JOINT_NAMES
        }
        if any(torque.values()):
            raise RuntimeError(
                f"检测到带扭矩关节 {[n for n, v in torque.items() if v]}；零位检查要求全部零扭矩"
            )
        status = {
            name: int(robot.bus.read("Status", name, normalize=False, num_retry=3))
            for name in ARM_JOINT_NAMES
        }
        bad = {n: v for n, v in status.items() if v}
        if bad:
            raise RuntimeError(f"舵机状态报警，未采样：{bad}")

        diagnostics = {}
        for name in ARM_JOINT_NAMES:
            diagnostics[name] = {
                "voltage_v": robot.bus.read("Present_Voltage", name, normalize=False, num_retry=3) / 10,
                "temperature_c": robot.bus.read("Present_Temperature", name, normalize=False, num_retry=3),
                "load": robot.bus.read("Present_Load", name, normalize=False, num_retry=3),
            }

        samples = {name: [] for name in ARM_JOINT_NAMES}
        for index in range(args.samples):
            for name in ARM_JOINT_NAMES:
                value = int(robot.bus.read("Present_Position", name, normalize=False, num_retry=3))
                samples[name].append(value)
            if index + 1 < args.samples:
                time.sleep(args.interval)
        raw = {name: int(round(float(np.median(values)))) for name, values in samples.items()}
    finally:
        if robot.bus.is_connected:
            robot.bus.disconnect(disable_torque=False)

    mapper = SO101JointMapper(robot.calibration, **load_sidecar(calibration_path))
    degrees = np.array(
        [mapper.raw_to_urdf_degrees(name, raw[name], clip=False) for name in ARM_JOINT_NAMES]
    )
    solver = URDFFK(URDF, "gripper_frame_link", ARM_JOINT_NAMES)
    transform = solver.forward_kinematics(degrees)
    tcp_mm = transform[:3, 3] * 1000.0
    positions = dict(chain_positions(solver, degrees))

    print(f"B 零位只读检查  label={args.label}")
    print(f"calibration: {calibration_path}")
    print(f"torque: {torque}")
    print(f"status: {status}")
    print(f"voltage: {min(d['voltage_v'] for d in diagnostics.values()):.1f}–"
          f"{max(d['voltage_v'] for d in diagnostics.values()):.1f} V")
    print()
    print(f"{'joint':<16}{'raw':>6}{'spread':>8}{'urdf deg':>11}")
    for name, value in zip(ARM_JOINT_NAMES, degrees, strict=True):
        vals = samples[name]
        print(f"{name:<16}{raw[name]:>6}{max(vals) - min(vals):>8}{value:>11.2f}")
        if max(vals) - min(vals) > 3:
            print(f"  警告：{name} 采样波动 {max(vals) - min(vals)} 格，建议保持静止后重测")

    upper = positions["elbow_flex"] - positions["shoulder_lift"]
    forearm = positions["wrist_flex"] - positions["elbow_flex"]
    tcp_vec = positions["gripper_frame_joint"] - positions["wrist_flex"]
    print()
    print(f"大臂 shoulder_lift→elbow_flex: {np.linalg.norm(upper) * 1000:.1f} mm  "
          f"与竖直 +Z 夹角 {angle_between(upper, np.array([0, 0, 1.0])):.2f}°")
    print(f"小臂 elbow_flex→wrist_flex:    {np.linalg.norm(forearm) * 1000:.1f} mm  "
          f"相对水平 {float(np.degrees(np.arcsin(forearm[2] / np.linalg.norm(forearm)))):+.2f}°  "
          f"与竖直 -Z 夹角 {angle_between(forearm, np.array([0, 0, -1.0])):.2f}°")
    print(f"腕→TCP: {np.linalg.norm(tcp_vec) * 1000:.1f} mm  "
          f"与小臂夹角 {angle_between(tcp_vec, forearm):.2f}°")
    print(f"TCP (mm): ({tcp_mm[0]:.2f}, {tcp_mm[1]:.2f}, {tcp_mm[2]:.2f})")
    print(f"elbow height: {positions['elbow_flex'][2] * 1000:.2f} mm  "
          f"wrist height: {positions['wrist_flex'][2] * 1000:.2f} mm")

    payload = {
        "label": args.label,
        "captured_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        "port": args.port,
        "calibration": str(calibration_path),
        "torque": torque,
        "status": status,
        "diagnostics": diagnostics,
        "raw": raw,
        "raw_samples": samples,
        "urdf_degrees": degrees.tolist(),
        "sidecar": load_sidecar(calibration_path),
        "tcp_mm": tcp_mm.tolist(),
        "link_origins_mm": {name: [round(float(v) * 1000, 3) for v in xyz]
                            for name, xyz in positions.items()},
        "upper_angle_from_vertical_deg": angle_between(upper, np.array([0, 0, 1.0])),
        "forearm_angle_from_horizontal_deg": float(np.degrees(np.arcsin(forearm[2] / np.linalg.norm(forearm)))),
        "forearm_angle_from_down_deg": angle_between(forearm, np.array([0, 0, -1.0])),
        "tool_forearm_angle_deg": angle_between(tcp_vec, forearm),
    }
    out_dir.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"saved: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
