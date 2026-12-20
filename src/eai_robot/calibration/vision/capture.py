"""Zero-torque read-only capture for wrist camera intrinsics and hand-eye calibration.

Connects read-only to the running Arm Broker + Camera Broker
(``./robot serve --arm arm_02 --cameras``), never acquires a motion lease, never
enables torque, and never commands motion.  Frames are un-rotated back to raw
camera optical orientation before saving to
``local_artifacts/experiments/wrist-hand-eye/<timestamp>/``.
"""

from __future__ import annotations

import argparse
from datetime import datetime
import json
from pathlib import Path
import time
from typing import Any, Callable, Sequence

import numpy as np

from eai_robot.calibration.vision.hand_eye import (
    build_arm_fk,
    check_excitation,
    gripper_pose_from_raw,
)
from eai_robot.calibration.vision.intrinsics import (
    CharucoSpec,
    DEFAULT_CHARUCO,
    detect_charuco_corners,
)
from eai_robot.config import ROOT
from eai_robot.geometry.joint_mapping import ARM_JOINT_NAMES

DEFAULT_OUTPUT_ROOT = ROOT / "local_artifacts/experiments/wrist-hand-eye"


def unrotate_frame(image: np.ndarray, rotation_deg: int) -> np.ndarray:
    """Undo display rotation applied by Camera Broker to recover the raw sensor frame."""
    import cv2

    angle = int(rotation_deg) % 360
    if angle == 0:
        return image
    if angle == 90:
        return cv2.rotate(image, cv2.ROTATE_90_COUNTERCLOCKWISE)
    if angle == 180:
        return cv2.rotate(image, cv2.ROTATE_180)
    if angle == 270:
        return cv2.rotate(image, cv2.ROTATE_90_CLOCKWISE)
    raise ValueError(f"Unsupported frame rotation: {rotation_deg}")


def decode_raw_observation(observation) -> tuple[np.ndarray, dict[str, Any]]:
    """Decode JPEG bytes from a ``CameraObservation`` and restore raw sensor orientation."""
    import cv2

    buf = np.frombuffer(observation.jpeg, dtype=np.uint8)
    decoded = cv2.imdecode(buf, cv2.IMREAD_COLOR)
    if decoded is None:
        raise ValueError("Failed to decode JPEG from wrist camera observation")
    raw = unrotate_frame(decoded, observation.rotation_deg)
    height, width = raw.shape[:2]
    meta = {
        "role": observation.role,
        "run": observation.run,
        "sequence": int(observation.sequence),
        "monotonic": float(observation.captured_at),
        "broker_rotation_deg": int(observation.rotation_deg),
        "raw_width": int(width),
        "raw_height": int(height),
    }
    return raw, meta


def _pose_delta(a: np.ndarray, b: np.ndarray) -> tuple[float, float]:
    """Return ``(rotation_deg, translation_mm)`` between two 4x4 poses."""
    r_rel = a[:3, :3].T @ b[:3, :3]
    cos_theta = float(np.clip((np.trace(r_rel) - 1.0) * 0.5, -1.0, 1.0))
    rot_deg = float(np.rad2deg(np.arccos(cos_theta)))
    trans_mm = float(np.linalg.norm(a[:3, 3] - b[:3, 3]) * 1000.0)
    return rot_deg, trans_mm


def _extract_arm_raw(state, *, require_zero_torque: bool = True) -> dict[str, int]:
    if not state.connected:
        raise RuntimeError("Arm broker is not connected to the robot")
    if state.error:
        raise RuntimeError(f"Arm broker reports error: {state.error}")
    by_name = {j.name: j for j in state.joints}
    missing = [name for name in ARM_JOINT_NAMES if name not in by_name]
    if missing:
        raise RuntimeError(f"Missing arm joints in state: {', '.join(missing)}")
    if require_zero_torque:
        energized = [j.name for j in state.joints if j.torque]
        if energized:
            raise RuntimeError(
                f"检测到扭矩未释放（{', '.join(energized)}）；标定采集要求全轴零扭矩只读"
            )
    faulted = [f"{j.name}(status={j.status})" for j in state.joints if j.status != 0]
    if faulted:
        raise RuntimeError(f"舵机状态异常: {', '.join(faulted)}")
    return {name: int(by_name[name].present_raw) for name in ARM_JOINT_NAMES}


class WristCaptureSession:
    """Manage zero-torque paired capture and atomic manifest persistence."""

    def __init__(
        self,
        *,
        robot,
        output_dir: Path,
        spec: CharucoSpec = DEFAULT_CHARUCO,
        joints_calibration_path: Path | None = None,
        min_corners: int = 12,
        require_zero_torque: bool = True,
        camera_role: str = "wrist",
    ) -> None:
        self.robot = robot
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.spec = spec
        self.min_corners = int(min_corners)
        self.require_zero_torque = bool(require_zero_torque)
        self.camera_role = camera_role

        cal_path = joints_calibration_path
        if cal_path is None:
            station = getattr(robot, "workstation", None)
            if station is not None and station.robot is not None and station.robot.joints_calibration:
                cal_path = station.robot.joints_calibration
            else:
                cal_path = ROOT / "local/arm-calibration/arm_02.json"
        self.joints_calibration_path = Path(cal_path)
        self.mapper, self.fk = build_arm_fk(self.joints_calibration_path)

        self.samples: list[dict[str, Any]] = []
        self.image_size: tuple[int, int] | None = None
        self._next_seq = 1
        self._save_manifest()

    def _save_manifest(self) -> None:
        rel_cal: str
        try:
            rel_cal = str(self.joints_calibration_path.resolve().relative_to(ROOT.resolve()))
        except ValueError:
            rel_cal = str(self.joints_calibration_path)
        payload = {
            "schema_version": 1,
            "kind": "wrist_hand_eye_capture",
            "created_at": datetime.now().isoformat(timespec="seconds"),
            "camera_role": self.camera_role,
            "device": "GENERAL WEBCAM",
            "frame": "cam_wrist",
            "image_size": {
                "width": self.image_size[0] if self.image_size else 640,
                "height": self.image_size[1] if self.image_size else 480,
            },
            "board": self.spec.to_pattern_dict(),
            "joints_calibration": rel_cal,
            "samples": self.samples,
        }
        tmp = self.output_dir / "manifest.json.tmp"
        tmp.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        tmp.replace(self.output_dir / "manifest.json")

    def capture_one(self, *, kind: str = "hand_eye") -> dict[str, Any]:
        """Capture one raw wrist frame (+ paired arm pose when ``kind == 'hand_eye'``)."""
        import cv2

        if kind not in ("hand_eye", "intrinsics"):
            raise ValueError(f"Unsupported sample kind: {kind}")

        raw_counts: dict[str, int] | None = None
        urdf_deg: dict[str, float] | None = None
        base_T_gripper: np.ndarray | None = None

        if kind == "hand_eye":
            state_before = self.robot.state()
            raw_before = _extract_arm_raw(
                state_before, require_zero_torque=self.require_zero_torque
            )
            obs = self.robot.look(self.camera_role, max_age_ms=300, timeout=2.0)
            state_after = self.robot.state()
            raw_after = _extract_arm_raw(
                state_after, require_zero_torque=self.require_zero_torque
            )
            max_drift = max(abs(raw_after[j] - raw_before[j]) for j in ARM_JOINT_NAMES)
            if max_drift > 3:
                raise ValueError(
                    f"抓拍瞬间机械臂有晃动（编码器漂移 {max_drift} counts > 3），请稳住后再按回车"
                )
            raw_counts = {
                j: int(round(0.5 * (raw_before[j] + raw_after[j]))) for j in ARM_JOINT_NAMES
            }
            urdf_deg, base_T_gripper = gripper_pose_from_raw(raw_counts, self.mapper, self.fk)
        else:
            obs = self.robot.look(self.camera_role, max_age_ms=300, timeout=2.0)

        frame, cam_meta = decode_raw_observation(obs)
        h, w = frame.shape[:2]
        if self.image_size is None:
            self.image_size = (w, h)
        elif self.image_size != (w, h):
            raise ValueError(f"Resolution changed mid-session: {(w, h)} != {self.image_size}")

        obj, img_pts, _ = detect_charuco_corners(frame, self.spec)
        corner_count = int(len(obj))
        if corner_count < self.min_corners:
            raise ValueError(
                f"仅检测到 {corner_count}/{self.spec.max_corners} 个 ChArUco 角点"
                f"（需 >= {self.min_corners}），请调整距离、角度或光照后重拍"
            )

        nearest_rot_deg: float | None = None
        nearest_trans_mm: float | None = None
        if base_T_gripper is not None:
            prev_poses = [
                np.asarray(s["base_T_gripper"], dtype=float)
                for s in self.samples
                if s["kind"] == "hand_eye"
            ]
            if prev_poses:
                deltas = [_pose_delta(base_T_gripper, p) for p in prev_poses]
                nearest_rot_deg = min(d[0] for d in deltas)
                nearest_trans_mm = min(d[1] for d in deltas)

        sample_id = f"{'pose' if kind == 'hand_eye' else 'intr'}_{self._next_seq:03d}"
        self._next_seq += 1
        filename = f"{sample_id}.png"
        if not cv2.imwrite(str(self.output_dir / filename), frame):
            raise OSError(f"Failed to write {filename}")

        entry: dict[str, Any] = {
            "id": sample_id,
            "kind": kind,
            "image": filename,
            "captured_at": time.time(),
            "corners": corner_count,
            "camera": cam_meta,
            "corner_bbox_px": [
                float(np.min(img_pts[:, 0])),
                float(np.min(img_pts[:, 1])),
                float(np.max(img_pts[:, 0])),
                float(np.max(img_pts[:, 1])),
            ],
        }
        if raw_counts is not None and urdf_deg is not None and base_T_gripper is not None:
            entry["raw_counts"] = raw_counts
            entry["urdf_deg"] = {k: round(v, 3) for k, v in urdf_deg.items()}
            entry["base_T_gripper"] = [[float(x) for x in row] for row in base_T_gripper]
            entry["nearest_delta"] = (
                {
                    "rot_deg": round(nearest_rot_deg, 2),
                    "trans_mm": round(nearest_trans_mm, 1),
                }
                if nearest_rot_deg is not None and nearest_trans_mm is not None
                else None
            )

        self.samples.append(entry)
        self._save_manifest()
        return entry

    def undo_last(self) -> dict[str, Any] | None:
        if not self.samples:
            return None
        removed = self.samples.pop()
        img_path = self.output_dir / removed["image"]
        if img_path.exists():
            img_path.unlink()
        self._save_manifest()
        return removed

    def excitation_status(self) -> str:
        poses = [
            np.asarray(s["base_T_gripper"], dtype=float)
            for s in self.samples
            if s["kind"] == "hand_eye"
        ]
        n_he = len(poses)
        n_intr = sum(1 for s in self.samples if s["kind"] == "intrinsics")
        prefix = f"当前已采: hand_eye={n_he} 组, intrinsics补充={n_intr} 张"
        if n_he < 6:
            return f"{prefix}（至少需要 6 组才能检查激励，建议 16–20 组）"
        try:
            exc = check_excitation(poses)
            return (
                f"{prefix} | 激励合格: 最大转角={exc.max_rotation_deg:.1f}°, "
                f"轴比={exc.rotation_axis_ratio:.2f}, 平移跨度={exc.translation_span_m*1000:.0f}mm"
            )
        except ValueError as exc:
            return f"{prefix} | 激励不足: {exc}"


def run_interactive(
    session: WristCaptureSession,
    *,
    input_fn: Callable[[str], str] = input,
    print_fn: Callable[[str], None] = print,
) -> Path:
    """Interactive terminal loop for manual zero-torque pose capture."""
    print_fn(f"腕部相机零扭矩采集目录: {session.output_dir}")
    print_fn(
        f"标定板: {session.spec.squares_x}x{session.spec.squares_y} ChArUco "
        f"({session.spec.square_length_m*1000:.0f}/{session.spec.marker_length_m*1000:.0f} mm, "
        f"{session.spec.dictionary})，最少角点数: {session.min_corners}/{session.spec.max_corners}"
    )
    print_fn("操作说明:")
    print_fn("  [回车]  抓拍手眼配对帧（标定板必须固定不动，稳住 B 臂后按回车）")
    print_fn("  i       抓拍内参补充帧（可自由移动标定板覆盖画面四角与大倾角）")
    print_fn("  s       查看当前样本数与旋转/平移激励是否合格")
    print_fn("  u       撤销上一张")
    print_fn("  q       结束采集并输出求解命令")

    while True:
        try:
            cmd = input_fn("\n[Enter=手眼 | i=内参 | s=状态 | u=撤销 | q=结束] > ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            print_fn("\n采集结束。")
            break

        if cmd == "q":
            break
        if cmd == "s":
            print_fn(session.excitation_status())
            continue
        if cmd == "u":
            removed = session.undo_last()
            if removed:
                print_fn(f"已撤销: {removed['id']}")
            else:
                print_fn("当前没有可撤销的样本。")
            continue
        if cmd not in ("", "i"):
            print_fn("无效输入，请直接按回车或输入 i / s / u / q。")
            continue

        kind = "hand_eye" if cmd == "" else "intrinsics"
        try:
            entry = session.capture_one(kind=kind)
        except Exception as exc:
            print_fn(f"[未保存] {exc}")
            continue

        if kind == "hand_eye":
            raw = entry["raw_counts"]
            delta = entry.get("nearest_delta")
            delta_str = (
                f"  距最近姿态 Δrot={delta['rot_deg']:.1f}° Δpos={delta['trans_mm']:.0f}mm"
                if delta
                else ""
            )
            print_fn(
                f"[已保存 {entry['id']}] corners={entry['corners']}/{session.spec.max_corners}"
                f"  raw={[raw[j] for j in ARM_JOINT_NAMES]}{delta_str}"
            )
        else:
            print_fn(
                f"[已保存 {entry['id']} (内参)] corners={entry['corners']}/{session.spec.max_corners}"
            )

    print_fn(session.excitation_status())
    print_fn(
        f"\n下一步离线求解命令:\n"
        f"  uv run --locked python -m eai_robot.calibration.vision.hand_eye {session.output_dir}"
    )
    return session.output_dir


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Zero-torque read-only wrist camera capture for intrinsics and hand-eye calibration."
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=None,
        help="Output directory (default: local_artifacts/experiments/wrist-hand-eye/<timestamp>)",
    )
    parser.add_argument("--squares-x", type=int, default=7)
    parser.add_argument("--squares-y", type=int, default=5)
    parser.add_argument("--square-mm", type=float, default=36.0)
    parser.add_argument("--marker-mm", type=float, default=26.0)
    parser.add_argument("--dictionary", default="DICT_4X4_50")
    parser.add_argument("--min-corners", type=int, default=12)
    args = parser.parse_args(argv)

    from eai_robot.robot import Robot

    timestamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    out_dir = args.output_dir or (DEFAULT_OUTPUT_ROOT / timestamp)
    spec = CharucoSpec(
        squares_x=args.squares_x,
        squares_y=args.squares_y,
        square_length_m=args.square_mm / 1000.0,
        marker_length_m=args.marker_mm / 1000.0,
        dictionary=args.dictionary,
    )
    with Robot.from_config() as robot:
        session = WristCaptureSession(
            robot=robot,
            output_dir=out_dir,
            spec=spec,
            min_corners=args.min_corners,
            require_zero_torque=True,
        )
        run_interactive(session)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
