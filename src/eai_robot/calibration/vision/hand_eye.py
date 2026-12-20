"""Offline-testable eye-in-hand calibration, residuals, and degeneracy checks.

Transform convention matches the workstation contract:
- ``destination_T_source`` (4x4 rigid transform, metres)
- Hand-eye output is ``gripper_frame_link <- cam_wrist`` (``T_gripper_cam``)
- For a stationary board: ``T_base_board = T_base_gripper @ T_gripper_cam @ T_cam_board``
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from datetime import datetime
import hashlib
import json
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np

from eai_robot.calibration.servo.results import load as load_servo_calibration
from eai_robot.calibration.vision.intrinsics import (
    CharucoSpec,
    DEFAULT_CHARUCO,
    calibrate_intrinsics,
    detect_charuco_corners,
    load_intrinsics,
    reprojection_rms_px,
)
from eai_robot.calibration.workstation.transforms import validate_transform
from eai_robot.config import ROOT
from eai_robot.geometry import SO101_URDF
from eai_robot.geometry.joint_mapping import ARM_JOINT_NAMES, SO101JointMapper, load_sidecar
from eai_robot.geometry.urdf_fk import URDFFK

DEFAULT_METHODS = ("park", "tsai", "daniilidis")


@dataclass(frozen=True)
class HandEyeSample:
    """One paired robot-and-board observation for eye-in-hand calibration."""

    sample_id: str
    base_T_gripper: np.ndarray
    cam_T_board: np.ndarray
    reprojection_rms_px: float | None = None
    corner_count: int | None = None


@dataclass(frozen=True)
class ExcitationMetrics:
    """Motion excitation metrics used to reject degenerate hand-eye pose sets."""

    pose_count: int
    max_rotation_deg: float
    rotation_axis_ratio: float
    translation_span_m: float


@dataclass(frozen=True)
class ConsistencyMetrics:
    """Stationary-board consistency errors in the robot base frame."""

    sample_count: int
    origin_rmse_xyz_mm: tuple[float, float, float]
    origin_rmse_mm: float
    origin_max_mm: float
    rotation_rmse_deg: float
    rotation_max_deg: float
    per_sample_origin_mm: tuple[float, ...]
    per_sample_rotation_deg: tuple[float, ...]
    mean_base_T_board: np.ndarray


@dataclass(frozen=True)
class HandEyeMethodResult:
    """Result of one OpenCV hand-eye solver plus train/holdout consistency."""

    method: str
    gripper_T_cam: np.ndarray
    train: ConsistencyMetrics
    holdout: ConsistencyMetrics | None

    @property
    def selection_rmse_mm(self) -> float:
        if self.holdout is not None:
            return self.holdout.origin_rmse_mm
        return self.train.origin_rmse_mm


@dataclass(frozen=True)
class HandEyeComparison:
    """Multi-method hand-eye solve with excitation diagnostics and best selection."""

    best: HandEyeMethodResult
    methods: Mapping[str, HandEyeMethodResult]
    excitation: ExcitationMetrics
    train_indices: tuple[int, ...]
    holdout_indices: tuple[int, ...]

    def to_artifact_dict(
        self,
        *,
        asset_id: str = "b_wrist_v1_hand_eye",
        status: str = "candidate",
        destination_frame: str = "gripper_frame_link",
        source_frame: str = "cam_wrist",
        intrinsics_asset: str = "wrist_general_01",
        provenance: Mapping[str, Any] | None = None,
        note: str | None = None,
    ) -> dict[str, Any]:
        best = self.best
        quality: dict[str, Any] = {
            "method": best.method,
            "sample_count": len(self.train_indices),
            "board_origin_rmse_xyz_mm": [float(v) for v in best.train.origin_rmse_xyz_mm],
            "board_origin_rmse_mm": float(best.train.origin_rmse_mm),
            "board_origin_max_mm": float(best.train.origin_max_mm),
            "board_rotation_rmse_deg": float(best.train.rotation_rmse_deg),
            "board_rotation_max_deg": float(best.train.rotation_max_deg),
            "excitation": {
                "max_rotation_deg": float(self.excitation.max_rotation_deg),
                "rotation_axis_ratio": float(self.excitation.rotation_axis_ratio),
                "translation_span_m": float(self.excitation.translation_span_m),
            },
            "method_comparison_rmse_mm": {
                name: float(res.selection_rmse_mm) for name, res in self.methods.items()
            },
        }
        if best.holdout is not None:
            quality.update(
                {
                    "holdout_count": best.holdout.sample_count,
                    "holdout_origin_rmse_xyz_mm": [
                        float(v) for v in best.holdout.origin_rmse_xyz_mm
                    ],
                    "holdout_origin_rmse_mm": float(best.holdout.origin_rmse_mm),
                    "holdout_origin_max_mm": float(best.holdout.origin_max_mm),
                    "holdout_rotation_rmse_deg": float(best.holdout.rotation_rmse_deg),
                    "holdout_rotation_max_deg": float(best.holdout.rotation_max_deg),
                }
            )
        if note is not None:
            quality["note"] = note

        prov: dict[str, Any] = {"intrinsics_asset": intrinsics_asset}
        if provenance:
            prov.update(provenance)

        return {
            "schema_version": 1,
            "kind": "camera_hand_eye",
            "asset_id": asset_id,
            "status": status,
            "units": "m",
            "transform_convention": "destination_T_source",
            "destination_frame": destination_frame,
            "source_frame": source_frame,
            "transform": [[float(x) for x in row] for row in best.gripper_T_cam],
            "quality": quality,
            "provenance": prov,
        }


def _rotation_angle_and_axis(rotation: np.ndarray) -> tuple[float, np.ndarray]:
    """Return geodesic rotation angle (radians) and unit axis from an SO(3) matrix."""
    trace = float(np.trace(rotation))
    cos_theta = float(np.clip((trace - 1.0) * 0.5, -1.0, 1.0))
    angle = float(np.arccos(cos_theta))
    if angle < 1e-9:
        return 0.0, np.zeros(3, dtype=float)
    skew = np.array(
        [
            rotation[2, 1] - rotation[1, 2],
            rotation[0, 2] - rotation[2, 0],
            rotation[1, 0] - rotation[0, 1],
        ],
        dtype=float,
    )
    norm = float(np.linalg.norm(skew))
    if norm < 1e-12:
        # Near pi: pick largest eigenvector of (R + I)
        eigvals, eigvecs = np.linalg.eigh(rotation + np.eye(3))
        axis = eigvecs[:, int(np.argmax(eigvals))]
        return angle, axis / float(np.linalg.norm(axis))
    return angle, skew / norm


def _average_rotations(rotations: Sequence[np.ndarray]) -> np.ndarray:
    """Compute chordal L2 mean rotation in SO(3) via SVD."""
    mean_mat = np.mean(np.stack(rotations, axis=0), axis=0)
    u, _, vt = np.linalg.svd(mean_mat)
    rot = u @ vt
    if np.linalg.det(rot) < 0:
        u[:, -1] *= -1.0
        rot = u @ vt
    return rot


def check_excitation(
    base_T_grippers: Sequence[np.ndarray],
    *,
    min_poses: int = 6,
    min_rotation_deg: float = 20.0,
    min_axis_ratio: float = 0.15,
    min_translation_m: float = 0.03,
) -> ExcitationMetrics:
    """Check that gripper poses provide non-degenerate 3D rotational & translational excitation."""
    if len(base_T_grippers) < min_poses:
        raise ValueError(f"Need at least {min_poses} hand-eye poses, got {len(base_T_grippers)}")

    transforms = [validate_transform(t) for t in base_T_grippers]
    positions = np.array([t[:3, 3] for t in transforms], dtype=float)
    centroid = np.mean(positions, axis=0)
    translation_span_m = float(np.max(np.linalg.norm(positions - centroid, axis=1)) * 2.0)

    axes: list[np.ndarray] = []
    max_angle_rad = 0.0
    n = len(transforms)
    for i in range(n):
        r_i = transforms[i][:3, :3]
        for j in range(i + 1, n):
            r_rel = r_i.T @ transforms[j][:3, :3]
            angle, axis = _rotation_angle_and_axis(r_rel)
            if angle > max_angle_rad:
                max_angle_rad = angle
            if angle >= np.deg2rad(5.0):
                axes.append(axis * angle)

    max_rotation_deg = float(np.rad2deg(max_angle_rad))
    if max_rotation_deg < min_rotation_deg:
        raise ValueError(
            f"Insufficient gripper rotation excitation: max {max_rotation_deg:.1f} deg "
            f"< {min_rotation_deg:.1f} deg"
        )
    if len(axes) < 2:
        raise ValueError("Insufficient distinct gripper rotations (>= 5 deg) for hand-eye")

    singular_values = np.linalg.svd(np.stack(axes, axis=0), compute_uv=False)
    axis_ratio = float(singular_values[1] / singular_values[0]) if singular_values[0] > 0 else 0.0
    if axis_ratio < min_axis_ratio:
        raise ValueError(
            f"Degenerate rotation axes (second/first singular value ratio {axis_ratio:.3f} "
            f"< {min_axis_ratio:.3f}); vary both pitch and wrist_roll"
        )
    if translation_span_m < min_translation_m:
        raise ValueError(
            f"Insufficient gripper translation span: {translation_span_m*1000:.1f} mm "
            f"< {min_translation_m*1000:.1f} mm"
        )

    return ExcitationMetrics(
        pose_count=n,
        max_rotation_deg=max_rotation_deg,
        rotation_axis_ratio=axis_ratio,
        translation_span_m=translation_span_m,
    )


def evaluate_consistency(
    samples: Sequence[HandEyeSample],
    gripper_T_cam: np.ndarray,
    *,
    reference_base_T_board: np.ndarray | None = None,
) -> ConsistencyMetrics:
    """Measure stationary-board consistency in the robot base frame."""
    if not samples:
        raise ValueError("Cannot evaluate consistency on an empty sample set")
    x = validate_transform(gripper_T_cam)
    board_poses = [
        validate_transform(s.base_T_gripper) @ x @ validate_transform(s.cam_T_board)
        for s in samples
    ]

    if reference_base_T_board is None:
        mean_t = np.mean([t[:3, 3] for t in board_poses], axis=0)
        mean_r = _average_rotations([t[:3, :3] for t in board_poses])
        ref = np.eye(4, dtype=float)
        ref[:3, :3] = mean_r
        ref[:3, 3] = mean_t
    else:
        ref = validate_transform(reference_base_T_board)
        mean_r = ref[:3, :3]
        mean_t = ref[:3, 3]

    deltas_mm = np.array([(t[:3, 3] - mean_t) * 1000.0 for t in board_poses], dtype=float)
    per_sample_origin = tuple(float(np.linalg.norm(d)) for d in deltas_mm)
    rmse_xyz = tuple(float(np.sqrt(np.mean(deltas_mm[:, k] ** 2))) for k in range(3))
    origin_rmse = float(np.sqrt(np.mean(np.square(per_sample_origin))))
    origin_max = float(np.max(per_sample_origin))

    rot_errs_deg = tuple(
        float(np.rad2deg(_rotation_angle_and_axis(mean_r.T @ t[:3, :3])[0]))
        for t in board_poses
    )
    rot_rmse = float(np.sqrt(np.mean(np.square(rot_errs_deg))))
    rot_max = float(np.max(rot_errs_deg))

    return ConsistencyMetrics(
        sample_count=len(samples),
        origin_rmse_xyz_mm=(rmse_xyz[0], rmse_xyz[1], rmse_xyz[2]),
        origin_rmse_mm=origin_rmse,
        origin_max_mm=origin_max,
        rotation_rmse_deg=rot_rmse,
        rotation_max_deg=rot_max,
        per_sample_origin_mm=per_sample_origin,
        per_sample_rotation_deg=rot_errs_deg,
        mean_base_T_board=ref,
    )


def _opencv_hand_eye_method(name: str) -> int:
    import cv2

    mapping = {
        "tsai": cv2.CALIB_HAND_EYE_TSAI,
        "park": cv2.CALIB_HAND_EYE_PARK,
        "horaud": cv2.CALIB_HAND_EYE_HORAUD,
        "andreff": cv2.CALIB_HAND_EYE_ANDREFF,
        "daniilidis": cv2.CALIB_HAND_EYE_DANIILIDIS,
    }
    key = name.strip().lower()
    if key not in mapping:
        raise ValueError(f"Unsupported hand-eye method: {name!r} (choose from {sorted(mapping)})")
    return mapping[key]


def solve_hand_eye(
    samples: Sequence[HandEyeSample],
    *,
    methods: Sequence[str] = DEFAULT_METHODS,
    holdout_indices: Sequence[int] | None = None,
    min_poses: int = 6,
    min_rotation_deg: float = 20.0,
    min_axis_ratio: float = 0.15,
    min_translation_m: float = 0.03,
) -> HandEyeComparison:
    """Solve ``gripper_frame_link_T_cam_wrist`` across OpenCV methods with validation."""
    import cv2

    if not methods:
        raise ValueError("At least one hand-eye method must be specified")
    total = len(samples)
    holdout_set = set(holdout_indices or ())
    if any(i < 0 or i >= total for i in holdout_set):
        raise ValueError("holdout_indices out of range")

    train_idx = tuple(i for i in range(total) if i not in holdout_set)
    holdout_idx = tuple(sorted(holdout_set))
    train_samples = [samples[i] for i in train_idx]
    holdout_samples = [samples[i] for i in holdout_idx]

    excitation = check_excitation(
        [s.base_T_gripper for s in train_samples],
        min_poses=min_poses,
        min_rotation_deg=min_rotation_deg,
        min_axis_ratio=min_axis_ratio,
        min_translation_m=min_translation_m,
    )

    r_g2b = [validate_transform(s.base_T_gripper)[:3, :3] for s in train_samples]
    t_g2b = [validate_transform(s.base_T_gripper)[:3, 3].reshape(3, 1) for s in train_samples]
    r_t2c = [validate_transform(s.cam_T_board)[:3, :3] for s in train_samples]
    t_t2c = [validate_transform(s.cam_T_board)[:3, 3].reshape(3, 1) for s in train_samples]

    results: dict[str, HandEyeMethodResult] = {}
    for method_name in methods:
        key = method_name.strip().lower()
        method_flag = _opencv_hand_eye_method(key)
        r_c2g, t_c2g = cv2.calibrateHandEye(r_g2b, t_g2b, r_t2c, t_t2c, method=method_flag)
        transform = np.eye(4, dtype=float)
        transform[:3, :3] = np.asarray(r_c2g, dtype=float)
        transform[:3, 3] = np.asarray(t_c2g, dtype=float).ravel()
        transform = validate_transform(transform)

        train_metrics = evaluate_consistency(train_samples, transform)
        holdout_metrics = (
            evaluate_consistency(
                holdout_samples,
                transform,
                reference_base_T_board=train_metrics.mean_base_T_board,
            )
            if holdout_samples
            else None
        )
        results[key] = HandEyeMethodResult(
            method=key,
            gripper_T_cam=transform,
            train=train_metrics,
            holdout=holdout_metrics,
        )

    best = min(results.values(), key=lambda item: item.selection_rmse_mm)
    return HandEyeComparison(
        best=best,
        methods=results,
        excitation=excitation,
        train_indices=train_idx,
        holdout_indices=holdout_idx,
    )


def build_arm_fk(
    joints_calibration_path: str | Path,
    urdf_path: str | Path = SO101_URDF,
    target_frame: str = "gripper_frame_link",
) -> tuple[SO101JointMapper, URDFFK]:
    """Load the calibrated SCS215-to-URDF affine mapper and URDF FK chain."""
    cal_path = Path(joints_calibration_path)
    calibration = load_servo_calibration(cal_path)
    sidecar = load_sidecar(cal_path)
    mapper = SO101JointMapper(
        calibration,
        zero_offset_deg=sidecar["zero_offset_deg"],
        raw_to_urdf_deg=sidecar["raw_to_urdf_deg"],
    )
    fk = URDFFK(urdf_path, target_frame, ARM_JOINT_NAMES)
    return mapper, fk


def gripper_pose_from_raw(
    raw_counts: Mapping[str, float],
    mapper: SO101JointMapper,
    fk: URDFFK,
) -> tuple[dict[str, float], np.ndarray]:
    """Convert raw 5-axis encoder readings to URDF degrees and ``base_T_gripper`` (metres)."""
    urdf_deg = {
        joint: float(mapper.raw_to_urdf_degrees(joint, float(raw_counts[joint]), clip=False))
        for joint in ARM_JOINT_NAMES
    }
    base_T_gripper = validate_transform(fk.forward_kinematics(urdf_deg))
    return urdf_deg, base_T_gripper


def estimate_board_pose(
    object_points_m: np.ndarray,
    image_points_px: np.ndarray,
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
) -> tuple[np.ndarray, float]:
    """Solve ``cam_T_board`` via PnP and return ``(4x4 transform, reprojection_rms_px)``."""
    import cv2

    obj = np.asarray(object_points_m, dtype=np.float64).reshape(-1, 3)
    img = np.asarray(image_points_px, dtype=np.float64).reshape(-1, 2)
    ok, rvec, tvec = cv2.solvePnP(obj, img, camera_matrix, distortion)
    if not ok or float(tvec[2, 0]) <= 0:
        raise ValueError("solvePnP failed or placed board behind camera")
    rot, _ = cv2.Rodrigues(rvec)
    cam_T_board = np.eye(4, dtype=float)
    cam_T_board[:3, :3] = rot
    cam_T_board[:3, 3] = tvec.ravel()
    rms = reprojection_rms_px(obj, img, rvec, tvec, camera_matrix, distortion)
    return validate_transform(cam_T_board), rms


def _select_stratified_holdout(count: int, fraction: float) -> list[int]:
    if fraction <= 0.0 or count < 8:
        return []
    k = max(2, int(round(count * fraction)))
    k = min(k, count - 6)
    if k <= 0:
        return []
    step = count / float(k)
    return sorted({int(round((i + 0.5) * step)) for i in range(k) if int(round((i + 0.5) * step)) < count})


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def solve_session(
    session_dir: str | Path,
    *,
    intrinsics_path: str | Path | None = None,
    recalibrate_intrinsics: bool = True,
    fix_k3: bool = True,
    holdout_fraction: float = 0.2,
    min_corners: int = 10,
    max_reproj_px: float = 2.0,
    methods: Sequence[str] = DEFAULT_METHODS,
    joints_calibration_path: str | Path | None = None,
    promote: bool = False,
    promote_status: str = "candidate",
) -> dict[str, Any]:
    """Solve intrinsics (optional) and hand-eye from a captured session directory."""
    import cv2

    folder = Path(session_dir).resolve()
    manifest_path = folder / "manifest.json"
    if not manifest_path.is_file():
        raise ValueError(f"Missing manifest.json in {folder}")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    spec = CharucoSpec.from_dict(manifest.get("board", {}))
    image_size = (
        int(manifest["image_size"]["width"]),
        int(manifest["image_size"]["height"]),
    )

    cal_path = Path(
        joints_calibration_path
        or manifest.get("joints_calibration")
        or (ROOT / "local/arm-calibration/arm_02.json")
    )
    if not cal_path.is_absolute():
        cal_path = ROOT / cal_path
    mapper, fk = build_arm_fk(cal_path)

    # Detect ChArUco corners across all frames in manifest.
    intrinsics_views: list[tuple[np.ndarray, np.ndarray]] = []
    hand_eye_records: list[dict[str, Any]] = []
    skipped: list[dict[str, Any]] = []

    for entry in manifest.get("samples", []):
        img_path = folder / entry["image"]
        image = cv2.imread(str(img_path))
        if image is None:
            skipped.append({"id": entry.get("id"), "reason": "unreadable_image"})
            continue
        if (image.shape[1], image.shape[0]) != image_size:
            skipped.append({"id": entry.get("id"), "reason": "size_mismatch"})
            continue
        obj, img_pts, _ = detect_charuco_corners(image, spec)
        if len(obj) < min_corners:
            skipped.append({"id": entry.get("id"), "reason": f"corners={len(obj)}<{min_corners}"})
            continue
        intrinsics_views.append((obj, img_pts))
        if entry.get("kind", "hand_eye") == "hand_eye":
            raw_counts = entry["raw_counts"]
            _, base_T_gripper = gripper_pose_from_raw(raw_counts, mapper, fk)
            hand_eye_records.append(
                {
                    "id": str(entry["id"]),
                    "obj": obj,
                    "img": img_pts,
                    "base_T_gripper": base_T_gripper,
                    "corner_count": int(len(obj)),
                }
            )

    intrinsics_result = None
    if recalibrate_intrinsics:
        intr_holdout = _select_stratified_holdout(len(intrinsics_views), 0.15)
        intrinsics_result = calibrate_intrinsics(
            intrinsics_views,
            image_size,
            fix_k3=fix_k3,
            holdout_indices=intr_holdout,
        )
        camera_matrix = intrinsics_result.camera_matrix
        distortion = intrinsics_result.distortion
    else:
        intr_file = Path(
            intrinsics_path or (ROOT / "calibration/vision/cameras/wrist_general_01/intrinsics.json")
        )
        loaded_size, camera_matrix, distortion = load_intrinsics(intr_file)
        if tuple(loaded_size) != image_size:
            raise ValueError(f"Intrinsics size {loaded_size} != session size {image_size}")

    samples: list[HandEyeSample] = []
    for rec in hand_eye_records:
        try:
            cam_T_board, reproj = estimate_board_pose(
                rec["obj"], rec["img"], camera_matrix, distortion
            )
        except ValueError as exc:
            skipped.append({"id": rec["id"], "reason": str(exc)})
            continue
        if reproj > max_reproj_px:
            skipped.append({"id": rec["id"], "reason": f"reproj={reproj:.2f}px>{max_reproj_px}"})
            continue
        samples.append(
            HandEyeSample(
                sample_id=rec["id"],
                base_T_gripper=rec["base_T_gripper"],
                cam_T_board=cam_T_board,
                reprojection_rms_px=reproj,
                corner_count=rec["corner_count"],
            )
        )

    holdout_idx = _select_stratified_holdout(len(samples), holdout_fraction)
    comparison = solve_hand_eye(samples, methods=methods, holdout_indices=holdout_idx)

    manifest_sha = _sha256_file(manifest_path)
    today = datetime.now().strftime("%Y-%m-%d")
    intrinsics_artifact = None
    if intrinsics_result is not None:
        intrinsics_artifact = intrinsics_result.to_artifact_dict(
            asset_id="wrist_general_01",
            status=promote_status,
            frame="cam_wrist",
            pattern=spec.to_pattern_dict(),
            provenance={
                "source": f"{len(intrinsics_result.train_indices)}-view ChArUco wrist capture ({today})",
                "manifest_sha256": manifest_sha,
                "rotation_note": "Raw 640x480 camera optical frame; broker display rotation is un-rotated before fitting.",
            },
            validity={
                "resolution": f"{image_size[0]}x{image_size[1]}",
                "device_label": manifest.get("device", "GENERAL WEBCAM"),
                "recalibrate_if": "focus, resolution, lens, or wrist camera mounting changes",
            },
        )
        (folder / "candidate_intrinsics.json").write_text(
            json.dumps(intrinsics_artifact, indent=2) + "\n", encoding="utf-8"
        )

    hand_eye_artifact = comparison.to_artifact_dict(
        asset_id="b_wrist_v1_hand_eye",
        status=promote_status,
        destination_frame="gripper_frame_link",
        source_frame="cam_wrist",
        intrinsics_asset="wrist_general_01",
        provenance={
            "date": today,
            "manifest_sha256": manifest_sha,
            "board": spec.to_pattern_dict(),
            "fk_mapping": "arm_02.zero.json affine raw_to_urdf_deg + so101_new_calib.urdf",
        },
        note=(
            f"Calibrated on {today} with {len(comparison.train_indices)} train + "
            f"{len(comparison.holdout_indices)} holdout poses ({comparison.best.method})."
        ),
    )
    (folder / "candidate_hand_eye.json").write_text(
        json.dumps(hand_eye_artifact, indent=2) + "\n", encoding="utf-8"
    )

    per_sample_report = []
    for pos, idx in enumerate(comparison.train_indices):
        s = samples[idx]
        per_sample_report.append(
            {
                "id": s.sample_id,
                "split": "train",
                "corners": s.corner_count,
                "reproj_px": round(s.reprojection_rms_px or 0.0, 3),
                "origin_err_mm": round(comparison.best.train.per_sample_origin_mm[pos], 2),
                "rot_err_deg": round(comparison.best.train.per_sample_rotation_deg[pos], 2),
            }
        )
    if comparison.best.holdout is not None:
        for pos, idx in enumerate(comparison.holdout_indices):
            s = samples[idx]
            per_sample_report.append(
                {
                    "id": s.sample_id,
                    "split": "holdout",
                    "corners": s.corner_count,
                    "reproj_px": round(s.reprojection_rms_px or 0.0, 3),
                    "origin_err_mm": round(comparison.best.holdout.per_sample_origin_mm[pos], 2),
                    "rot_err_deg": round(comparison.best.holdout.per_sample_rotation_deg[pos], 2),
                }
            )

    report = {
        "session": str(folder.name),
        "accepted_hand_eye": len(samples),
        "skipped": skipped,
        "intrinsics_recalibrated": intrinsics_result is not None,
        "intrinsics_rms_px": intrinsics_result.rms_px if intrinsics_result else None,
        "intrinsics_holdout_rms_px": intrinsics_result.holdout_rms_px if intrinsics_result else None,
        "best_method": comparison.best.method,
        "train_origin_rmse_mm": comparison.best.train.origin_rmse_mm,
        "train_origin_rmse_xyz_mm": list(comparison.best.train.origin_rmse_xyz_mm),
        "train_rotation_rmse_deg": comparison.best.train.rotation_rmse_deg,
        "holdout_origin_rmse_mm": (
            comparison.best.holdout.origin_rmse_mm if comparison.best.holdout else None
        ),
        "holdout_origin_rmse_xyz_mm": (
            list(comparison.best.holdout.origin_rmse_xyz_mm) if comparison.best.holdout else None
        ),
        "holdout_rotation_rmse_deg": (
            comparison.best.holdout.rotation_rmse_deg if comparison.best.holdout else None
        ),
        "methods": {
            name: {
                "train_rmse_mm": res.train.origin_rmse_mm,
                "train_rot_deg": res.train.rotation_rmse_deg,
                "holdout_rmse_mm": res.holdout.origin_rmse_mm if res.holdout else None,
                "holdout_rot_deg": res.holdout.rotation_rmse_deg if res.holdout else None,
                "t_mm": [round(float(v) * 1000.0, 2) for v in res.gripper_T_cam[:3, 3]],
            }
            for name, res in comparison.methods.items()
        },
        "per_sample": per_sample_report,
    }
    (folder / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    if promote:
        if intrinsics_artifact is not None:
            target_intr = ROOT / "calibration/vision/cameras/wrist_general_01/intrinsics.json"
            target_intr.write_text(
                json.dumps(intrinsics_artifact, indent=2) + "\n", encoding="utf-8"
            )
        target_he = ROOT / "calibration/vision/rigs/b_wrist_v1/hand_eye.json"
        target_he.write_text(json.dumps(hand_eye_artifact, indent=2) + "\n", encoding="utf-8")

    return report


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Solve wrist camera intrinsics and eye-in-hand calibration from a captured session."
    )
    parser.add_argument("session_dir", type=Path, help="Session directory containing manifest.json")
    parser.add_argument(
        "--keep-intrinsics",
        action="store_true",
        help="Reuse existing intrinsics JSON instead of refitting from session images",
    )
    parser.add_argument(
        "--intrinsics",
        type=Path,
        default=None,
        help="Path to intrinsics JSON (only used with --keep-intrinsics)",
    )
    parser.add_argument(
        "--free-k3",
        action="store_true",
        help="Allow k3 to vary during intrinsics fit (default fixes k3=0 to avoid edge blow-up)",
    )
    parser.add_argument(
        "--holdout-fraction",
        type=float,
        default=0.2,
        help="Fraction of hand-eye poses held out for independent validation (default: 0.2)",
    )
    parser.add_argument(
        "--methods",
        nargs="+",
        default=list(DEFAULT_METHODS),
        help="OpenCV hand-eye methods to compare (default: park tsai daniilidis)",
    )
    parser.add_argument(
        "--promote",
        action="store_true",
        help="Promote solved candidate files into calibration/vision/ (default: candidate only in session dir)",
    )
    parser.add_argument(
        "--status",
        choices=("provisional", "candidate", "active"),
        default="candidate",
        help="Artifact status label written to candidate/promoted JSON (default: candidate)",
    )
    args = parser.parse_args(argv)

    report = solve_session(
        args.session_dir,
        intrinsics_path=args.intrinsics,
        recalibrate_intrinsics=not args.keep_intrinsics,
        fix_k3=not args.free_k3,
        holdout_fraction=args.holdout_fraction,
        methods=args.methods,
        promote=args.promote,
        promote_status=args.status,
    )
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
