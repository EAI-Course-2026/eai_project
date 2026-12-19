"""Offline tests for vision intrinsics, eye-in-hand solver, and zero-torque capture."""

from __future__ import annotations

import json
from pathlib import Path
import tempfile
import unittest

import cv2
import numpy as np

from eai_robot.calibration.vision.capture import (
    WristCaptureSession,
    unrotate_frame,
)
from eai_robot.calibration.vision.hand_eye import (
    HandEyeSample,
    check_excitation,
    evaluate_consistency,
    solve_hand_eye,
)
from eai_robot.calibration.vision.intrinsics import (
    CharucoSpec,
    calibrate_intrinsics,
    detect_charuco_corners,
    load_intrinsics,
)
from eai_robot.calibration.workstation.transforms import invert, make_transform
from eai_robot.geometry.joint_mapping import ALL_MOTOR_NAMES
from eai_robot.robot import CameraObservation, JointState, RobotState

ROOT = Path(__file__).resolve().parents[1]


def _synthetic_charuco_object_points(spec: CharucoSpec) -> np.ndarray:
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(getattr(aruco, spec.dictionary))
    board = aruco.CharucoBoard(
        (spec.squares_x, spec.squares_y),
        spec.square_length_m,
        spec.marker_length_m,
        dictionary,
    )
    return np.asarray(board.getChessboardCorners(), dtype=np.float32)


def _diverse_gripper_poses(count: int, seed: int = 7) -> list[np.ndarray]:
    rng = np.random.default_rng(seed)
    poses: list[np.ndarray] = []
    for i in range(count):
        roll = np.deg2rad(-45.0 + 90.0 * (i % 5) / 4.0 + rng.uniform(-5.0, 5.0))
        pitch = np.deg2rad(-35.0 + 70.0 * ((i // 5) % 4) / 3.0 + rng.uniform(-5.0, 5.0))
        yaw = np.deg2rad(-40.0 + 80.0 * (i / max(1, count - 1)) + rng.uniform(-5.0, 5.0))
        tx = 0.16 + 0.08 * np.cos(i * 0.7) + rng.uniform(-0.01, 0.01)
        ty = -0.05 + 0.10 * np.sin(i * 0.9) + rng.uniform(-0.01, 0.01)
        tz = 0.18 + 0.07 * ((i % 3) - 1) * 0.5 + rng.uniform(-0.01, 0.01)
        poses.append(make_transform([tx, ty, tz], rpy_rad=[roll, pitch, yaw]))
    return poses


class VisionIntrinsicsTests(unittest.TestCase):
    def test_synthetic_intrinsics_recovery_and_roundtrip(self):
        spec = CharucoSpec()
        obj_pts = _synthetic_charuco_object_points(spec)
        size = (640, 480)
        k_true = np.array([[780.0, 0.0, 325.0], [0.0, 782.0, 238.0], [0.0, 0.0, 1.0]])
        dist_true = np.array([-0.08, 0.12, 0.001, -0.002, 0.0])

        rng = np.random.default_rng(42)
        views = []
        for i in range(16):
            rx = np.deg2rad(-28.0 + 56.0 * (i % 4) / 3.0)
            ry = np.deg2rad(-28.0 + 56.0 * (i // 4) / 3.0)
            rz = np.deg2rad(-20.0 + 40.0 * (i / 15.0))
            rot = make_transform([0.0, 0.0, 0.0], rpy_rad=[rx, ry, rz])[:3, :3]
            rvec, _ = cv2.Rodrigues(rot)
            tvec = np.array(
                [
                    [-0.10 + rng.uniform(-0.03, 0.03)],
                    [-0.07 + rng.uniform(-0.03, 0.03)],
                    [0.32 + 0.06 * (i % 3)],
                ],
                dtype=np.float64,
            )
            proj, _ = cv2.projectPoints(obj_pts.astype(np.float64), rvec, tvec, k_true, dist_true)
            img_pts = proj.reshape(-1, 2) + rng.normal(0.0, 0.15, size=(len(obj_pts), 2))
            views.append((obj_pts, img_pts.astype(np.float32)))

        result = calibrate_intrinsics(views, size, fix_k3=True, holdout_indices=[2, 7, 13])
        self.assertEqual(len(result.train_indices), 13)
        self.assertEqual(len(result.holdout_indices), 3)
        self.assertAlmostEqual(float(result.distortion[4]), 0.0, places=9)
        self.assertLess(result.rms_px, 0.5)
        self.assertIsNotNone(result.holdout_rms_px)
        self.assertLess(result.holdout_rms_px, 0.6)
        self.assertLess(abs(result.camera_matrix[0, 0] - k_true[0, 0]), 8.0)

        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "intrinsics.json"
            payload = result.to_artifact_dict(asset_id="wrist_general_01", status="candidate")
            path.write_text(json.dumps(payload), encoding="utf-8")
            loaded_size, loaded_k, loaded_dist = load_intrinsics(path)
            self.assertEqual(loaded_size, size)
            np.testing.assert_allclose(loaded_k, result.camera_matrix, atol=1e-9)
            np.testing.assert_allclose(loaded_dist, result.distortion, atol=1e-9)

    def test_flat_untilt_views_rejected(self):
        spec = CharucoSpec()
        obj_pts = _synthetic_charuco_object_points(spec)
        size = (640, 480)
        k_true = np.array([[780.0, 0.0, 320.0], [0.0, 780.0, 240.0], [0.0, 0.0, 1.0]])
        dist_true = np.zeros(5)
        views = []
        for i in range(12):
            rvec = np.zeros((3, 1), dtype=np.float64)
            tvec = np.array([[-0.10 + 0.005 * i], [-0.07], [0.35 + 0.01 * i]], dtype=np.float64)
            proj, _ = cv2.projectPoints(obj_pts.astype(np.float64), rvec, tvec, k_true, dist_true)
            views.append((obj_pts, proj.reshape(-1, 2).astype(np.float32)))
        with self.assertRaises(ValueError):
            calibrate_intrinsics(views, size, min_tilt_span=0.25)


class VisionHandEyeTests(unittest.TestCase):
    def test_noiseless_hand_eye_convention_and_holdout(self):
        x_true = make_transform([0.022, 0.016, -0.058], rpy_rad=[0.42, -0.12, -0.25])
        base_T_board_true = make_transform([0.24, 0.02, -0.015], rpy_rad=[0.05, -0.04, 1.52])
        gripper_poses = _diverse_gripper_poses(16, seed=11)

        samples = []
        for idx, base_T_gripper in enumerate(gripper_poses):
            cam_T_board = invert(x_true) @ invert(base_T_gripper) @ base_T_board_true
            samples.append(
                HandEyeSample(
                    sample_id=f"pose_{idx+1:03d}",
                    base_T_gripper=base_T_gripper,
                    cam_T_board=cam_T_board,
                )
            )

        comparison = solve_hand_eye(
            samples,
            methods=("park", "tsai", "daniilidis"),
            holdout_indices=[2, 7, 12],
        )
        self.assertEqual(len(comparison.train_indices), 13)
        self.assertEqual(len(comparison.holdout_indices), 3)
        for name, res in comparison.methods.items():
            with self.subTest(method=name):
                np.testing.assert_allclose(res.gripper_T_cam, x_true, atol=1e-5)
                self.assertLess(res.train.origin_rmse_mm, 1e-3)
                self.assertLess(res.train.rotation_rmse_deg, 1e-3)
                self.assertIsNotNone(res.holdout)
                self.assertLess(res.holdout.origin_rmse_mm, 1e-3)

        artifact = comparison.to_artifact_dict(status="candidate")
        self.assertEqual(artifact["transform_convention"], "destination_T_source")
        self.assertEqual(artifact["destination_frame"], "gripper_frame_link")
        self.assertEqual(artifact["source_frame"], "cam_wrist")
        self.assertEqual(artifact["units"], "m")
        self.assertIn("holdout_origin_rmse_mm", artifact["quality"])

    def test_noisy_hand_eye_accuracy_and_consistency(self):
        rng = np.random.default_rng(123)
        x_true = make_transform([0.021, 0.018, -0.060], rpy_rad=[0.50, 0.08, -0.22])
        base_T_board_true = make_transform([0.22, -0.01, -0.015], rpy_rad=[0.0, 0.0, 1.57])
        gripper_poses = _diverse_gripper_poses(18, seed=21)

        samples = []
        for idx, base_T_gripper in enumerate(gripper_poses):
            clean = invert(x_true) @ invert(base_T_gripper) @ base_T_board_true
            noise = make_transform(
                rng.normal(0.0, 0.0006, size=3),
                rpy_rad=rng.normal(0.0, np.deg2rad(0.15), size=3),
            )
            samples.append(
                HandEyeSample(
                    sample_id=f"pose_{idx+1:03d}",
                    base_T_gripper=base_T_gripper,
                    cam_T_board=clean @ noise,
                )
            )

        comparison = solve_hand_eye(samples, holdout_indices=[3, 8, 14])
        pos_err_mm = float(np.linalg.norm(comparison.best.gripper_T_cam[:3, 3] - x_true[:3, 3]) * 1000.0)
        self.assertLess(pos_err_mm, 3.0)
        self.assertLess(comparison.best.train.origin_rmse_mm, 3.0)
        self.assertIsNotNone(comparison.best.holdout)
        self.assertLess(comparison.best.holdout.origin_rmse_mm, 3.5)

    def test_degeneracy_rejects_pure_translation_and_single_axis_rotation(self):
        # Pure translation: zero rotation excitation.
        pure_trans = [make_transform([0.1 + 0.02 * i, 0.0, 0.2]) for i in range(8)]
        with self.assertRaises(ValueError):
            check_excitation(pure_trans)

        # Single-axis Z rotation only: axis ratio collapses to ~0.
        single_axis = [
            make_transform([0.15 + 0.015 * i, 0.01 * i, 0.2], rpy_rad=[0.0, 0.0, np.deg2rad(12.0 * i)])
            for i in range(8)
        ]
        with self.assertRaises(ValueError):
            check_excitation(single_axis)

        # Too few poses.
        with self.assertRaises(ValueError):
            check_excitation(_diverse_gripper_poses(4))

    def test_evaluate_consistency_uses_external_reference(self):
        x = make_transform([0.02, 0.01, -0.05])
        ref = make_transform([0.20, 0.0, 0.0])
        shifted = make_transform([0.205, 0.0, 0.0])  # 5 mm offset
        g = make_transform([0.1, 0.0, 0.2])
        sample = HandEyeSample("p1", g, invert(x) @ invert(g) @ shifted)
        metrics = evaluate_consistency([sample], x, reference_base_T_board=ref)
        self.assertAlmostEqual(metrics.origin_rmse_mm, 5.0, places=5)


class _FakeRobot:
    def __init__(self, *, jpeg: bytes, rotation_deg: int = 180, torque: bool = False, drift: int = 0):
        self._jpeg = jpeg
        self._rotation_deg = rotation_deg
        self._torque = torque
        self._drift = drift
        self._state_calls = 0

    def state(self) -> RobotState:
        self._state_calls += 1
        delta = self._drift if self._state_calls % 2 == 0 else 0
        raw_map = {
            "shoulder_pan": 512 + delta,
            "shoulder_lift": 545,
            "elbow_flex": 617,
            "wrist_flex": 762,
            "wrist_roll": 236,
            "gripper": 465,
        }
        joints = tuple(
            JointState(
                name=name,
                present_raw=raw_map[name],
                ratio=0.5,
                voltage=5.1,
                torque=self._torque,
                status=0,
                temperature=30.0,
            )
            for name in ALL_MOTOR_NAMES
        )
        return RobotState("arm_02", "test-run", True, "idle", joints, 5.0, None)

    def look(self, role: str, *, max_age_ms: int = 200, timeout: float = 1.0) -> CameraObservation:
        return CameraObservation(self._jpeg, 1.0, 640, 480, self._rotation_deg, role, "test-run", 1)


def _render_charuco_jpeg(spec: CharucoSpec, *, rotate_180: bool = True) -> bytes:
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(getattr(aruco, spec.dictionary))
    board = aruco.CharucoBoard(
        (spec.squares_x, spec.squares_y),
        spec.square_length_m,
        spec.marker_length_m,
        dictionary,
    )
    board_img = board.generateImage((520, 380), marginSize=20)
    canvas = np.full((480, 640, 3), 255, dtype=np.uint8)
    canvas[50:430, 60:580] = cv2.cvtColor(board_img, cv2.COLOR_GRAY2BGR)
    if rotate_180:
        canvas = cv2.rotate(canvas, cv2.ROTATE_180)
    ok, encoded = cv2.imencode(".jpg", canvas)
    assert ok
    return encoded.tobytes()


class WristCaptureTests(unittest.TestCase):
    def test_unrotate_roundtrip(self):
        img = np.arange(4 * 6 * 3, dtype=np.uint8).reshape(4, 6, 3)
        np.testing.assert_array_equal(unrotate_frame(img, 0), img)
        np.testing.assert_array_equal(unrotate_frame(cv2.rotate(img, cv2.ROTATE_180), 180), img)
        np.testing.assert_array_equal(
            unrotate_frame(cv2.rotate(img, cv2.ROTATE_90_CLOCKWISE), 90), img
        )
        np.testing.assert_array_equal(
            unrotate_frame(cv2.rotate(img, cv2.ROTATE_90_COUNTERCLOCKWISE), 270), img
        )

    def test_zero_torque_capture_and_safety_guards(self):
        spec = CharucoSpec()
        jpeg = _render_charuco_jpeg(spec, rotate_180=True)
        cal_path = ROOT / "calibration/scs215_so101.json"

        with tempfile.TemporaryDirectory() as tmp:
            # 1. Rejects energized torque.
            energized_session = WristCaptureSession(
                robot=_FakeRobot(jpeg=jpeg, torque=True),
                output_dir=Path(tmp) / "energized",
                spec=spec,
                joints_calibration_path=cal_path,
            )
            with self.assertRaises(RuntimeError):
                energized_session.capture_one(kind="hand_eye")

            # 2. Rejects motion drift during capture.
            drift_session = WristCaptureSession(
                robot=_FakeRobot(jpeg=jpeg, drift=8),
                output_dir=Path(tmp) / "drift",
                spec=spec,
                joints_calibration_path=cal_path,
            )
            with self.assertRaises(ValueError):
                drift_session.capture_one(kind="hand_eye")

            # 3. Accepts stationary zero-torque frame, un-rotates it, and supports undo.
            good_dir = Path(tmp) / "good"
            session = WristCaptureSession(
                robot=_FakeRobot(jpeg=jpeg, rotation_deg=180, torque=False, drift=0),
                output_dir=good_dir,
                spec=spec,
                joints_calibration_path=cal_path,
            )
            entry = session.capture_one(kind="hand_eye")
            self.assertEqual(entry["kind"], "hand_eye")
            self.assertGreaterEqual(entry["corners"], 12)
            self.assertTrue((good_dir / entry["image"]).is_file())
            saved = cv2.imread(str(good_dir / entry["image"]))
            obj, _, _ = detect_charuco_corners(saved, spec)
            self.assertEqual(len(obj), entry["corners"])

            manifest = json.loads((good_dir / "manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(len(manifest["samples"]), 1)

            removed = session.undo_last()
            self.assertEqual(removed["id"], entry["id"])
            self.assertFalse((good_dir / entry["image"]).exists())


if __name__ == "__main__":
    unittest.main()
