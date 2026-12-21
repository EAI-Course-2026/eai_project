"""Offline tests for the read-only workstation profile and planar geometry."""

import json
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from eai_robot.calibration.workstation import (
    compose,
    invert,
    load_workstation,
    make_transform,
    validate_transform,
)
from eai_robot.calibration.workstation.transforms import rpy_rotation


def _write_json(path: Path, data: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2), encoding="utf-8")


def _camera_transform() -> np.ndarray:
    """Camera 0.5 m above mat origin looking down, image x = mat x."""
    transform = np.eye(4)
    transform[:3, :3] = [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]
    transform[:3, 3] = [0.0, 0.0, 0.5]
    return transform


def _write_station(
    root: Path,
    *,
    distortion=(0.0, 0.0, 0.0, 0.0, 0.0),
    include_mat_registration: bool = True,
    with_wrist: bool = False,
    intrinsics_sha256: str | None = None,
    bad_workspace_transform: bool = False,
) -> Path:
    pair_transform = make_transform([0.0, 0.0, 0.019])  # 17 mm board + 2 mm d_b
    table_T_mat = make_transform([0.20, 0.0, 0.0005])
    base_b_T_mat = invert(pair_transform) @ table_T_mat
    transforms = []
    if include_mat_registration:
        transforms.append({
            "destination": "base_B",
            "source": "mat",
            "transform": base_b_T_mat.tolist(),
        })
    if bad_workspace_transform:
        scaled = np.eye(4)
        scaled[0, 0] = 2.0
        transforms.append({
            "destination": "base_B",
            "source": "base_A",
            "transform": scaled.tolist(),
        })
    workspace = {
        "schema_version": 1,
        "kind": "workspace",
        "asset_id": "workspace_test",
        "status": "test",
        "units": "m",
        "transform_convention": "destination_T_source",
        "frame_descriptions": {
            "table": "tabletop, z up",
            "mat": "mat top, z up",
            "base_A_bottom": "A bottom",
            "base_A": "A base_link",
            "base_B_bottom": "B bottom on 17 mm board",
            "base_B": "B base_link",
            "gripper_frame_link": "gripper",
            "cam_top": "top camera optical",
            "cam_wrist": "wrist camera optical",
        },
        "surfaces": {
            "table": {"frame": "table"},
            "mat": {"frame": "mat"},
        },
        "mounts": {
            "arm_A": {
                "base_bottom_frame": "base_A_bottom",
                "base_link_frame": "base_A",
                "base_bottom_above_table_m": 0.0,
            },
            "arm_B": {
                "base_bottom_frame": "base_B_bottom",
                "base_link_frame": "base_B",
                "base_bottom_above_table_m": 0.017,
                "base_bottom_to_base_link_m": [0.0, 0.0, 0.002],
            },
        },
        "transforms": transforms,
    }
    _write_json(root / "calibration/workstation/workspace_test.json", workspace)
    intrinsics = {
        "schema_version": 1,
        "model": "opencv_pinhole",
        "distortion_model": "opencv_pinhole",
        "image_size": {"width": 640, "height": 480},
        "camera_matrix": [[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]],
        "distortion": list(distortion),
    }
    _write_json(root / "calibration/vision/cameras/top_test/intrinsics.json", intrinsics)
    _write_json(
        root / "calibration/vision/rigs/top_test/extrinsics.json",
        {
            "schema_version": 1,
            "kind": "camera_extrinsics",
            "status": "test",
            "units": "m",
            "transform_convention": "destination_T_source",
            "destination_frame": "mat",
            "source_frame": "cam_top",
            "transform": _camera_transform().tolist(),
        },
    )
    top_lines = [
        "[cameras.top]",
        'frame = "cam_top"',
        'intrinsics = "calibration/vision/cameras/top_test/intrinsics.json"',
        'extrinsics = "calibration/vision/rigs/top_test/extrinsics.json"',
    ]
    if intrinsics_sha256 is not None:
        top_lines.append(f'intrinsics_sha256 = "{intrinsics_sha256}"')
    profile_lines = [
        "schema_version = 1",
        'workstation_id = "test"',
        'workspace = "calibration/workstation/workspace_test.json"',
        "",
        *top_lines,
    ]
    if with_wrist:
        _write_json(
            root / "calibration/vision/cameras/wrist_test/intrinsics.json",
            intrinsics,
        )
        _write_json(
            root / "calibration/vision/rigs/wrist_test/hand_eye.json",
            {
                "schema_version": 1,
                "kind": "hand_eye",
                "status": "test",
                "units": "m",
                "transform_convention": "destination_T_source",
                "destination_frame": "gripper_frame_link",
                "source_frame": "cam_wrist",
                "transform": np.eye(4).tolist(),
            },
        )
        profile_lines += [
            "",
            "[cameras.wrist]",
            'frame = "cam_wrist"',
            'intrinsics = "calibration/vision/cameras/wrist_test/intrinsics.json"',
            'hand_eye = "calibration/vision/rigs/wrist_test/hand_eye.json"',
        ]
    profile = root / "configs/workstation.example.toml"
    profile.parent.mkdir(parents=True, exist_ok=True)
    profile.write_text("\n".join(profile_lines) + "\n", encoding="utf-8")
    return profile


class WorkstationTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def test_rigid_transform_validation(self):
        yaw = rpy_rotation([0.0, 0.0, np.pi / 2])
        np.testing.assert_allclose(yaw @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], atol=1e-12)
        transform = make_transform([1.0, 2.0, 3.0], rpy_rad=[0.0, 0.0, 0.3])
        np.testing.assert_allclose(compose(transform, invert(transform)), np.eye(4), atol=1e-12)
        with self.assertRaisesRegex(ValueError, "正交"):
            validate_transform(np.diag([2.0, 1.0, 1.0, 1.0]))
        mirrored = np.eye(4)
        mirrored[0, 0] = -1.0
        with self.assertRaisesRegex(ValueError, "det=\\+1"):
            validate_transform(mirrored)
        with self.assertRaisesRegex(ValueError, "最后一行"):
            validate_transform(np.ones((4, 4)))

    def test_mount_height_puts_b_17mm_above_table(self):
        profile = _write_station(self.root)
        station = load_workstation(profile, root=self.root)
        self.assertEqual(station.status, "test")
        np.testing.assert_allclose(
            station.frame_transform("table", "base_B")[:3, 3],
            [0.0, 0.0, 0.019],
            atol=1e-12,
        )
        np.testing.assert_allclose(
            station.frame_transform("table", "base_A")[:3, 3],
            [0.0, 0.0, 0.0],
            atol=1e-12,
        )
        np.testing.assert_allclose(
            station.frame_transform("table", "mat")[:3, 3],
            [0.20, 0.0, 0.0005],
            atol=1e-12,
        )
        # Table plane in base_B frame is below the URDF origin by 17 mm + d_b.
        np.testing.assert_allclose(
            station.frame_transform("base_B", "table")[:3, 3],
            [0.0, 0.0, -0.019],
            atol=1e-12,
        )

    def test_planar_unprojection_and_projection_round_trip(self):
        station = load_workstation(_write_station(self.root), root=self.root)
        np.testing.assert_allclose(
            station.to_surface((320.0, 240.0), "top", "mat", height_m=0.0),
            [0.0, 0.0, 0.0],
            atol=1e-12,
        )
        np.testing.assert_allclose(
            station.to_surface((420.0, 240.0), "top", "mat", height_m=0.02),
            [0.096, 0.0, 0.02],
            atol=1e-12,
        )
        np.testing.assert_allclose(
            station.to_world((420.0, 240.0), "top", "mat", height_m=0.0),
            [0.30, 0.0, 0.0005],
            atol=1e-12,
        )
        np.testing.assert_allclose(
            station.to_world((320.0, 240.0), "top", "mat", height_m=0.02),
            [0.20, 0.0, 0.0205],
            atol=1e-12,
        )
        mat_point = np.array([0.096, 0.0, 0.02])
        np.testing.assert_allclose(
            station.to_pixel(mat_point, "top", frame="mat"),
            [420.0, 240.0],
            atol=1e-9,
        )
        world_point = np.array([0.296, 0.0, 0.0205])
        np.testing.assert_allclose(
            station.to_pixel(world_point, "top"),
            [420.0, 240.0],
            atol=1e-9,
        )

    def test_distortion_round_trip(self):
        station = load_workstation(
            _write_station(self.root, distortion=(0.08, -0.04, 0.002, -0.0015, 0.01)),
            root=self.root,
        )
        pixel = np.array([410.0, 265.0])
        point = station.to_surface(pixel, "top", "mat", height_m=0.015)
        recovered = station.to_pixel(point, "top", frame="mat")
        np.testing.assert_allclose(recovered, pixel, atol=1e-6)

    def test_rejects_missing_inputs_and_unusable_geometry(self):
        station = load_workstation(_write_station(self.root), root=self.root)
        with self.assertRaises(TypeError):
            station.to_surface((320.0, 240.0), "top", "mat")  # type: ignore[call-arg]
        with self.assertRaisesRegex(ValueError, "不能小于"):
            station.to_surface((320.0, 240.0), "top", "mat", height_m=-0.001)
        with self.assertRaisesRegex(ValueError, "未知表面"):
            station.to_surface((320.0, 240.0), "top", "floor", height_m=0.0)
        with self.assertRaisesRegex(ValueError, "超出图像范围"):
            station.to_surface((640.0, 240.0), "top", "mat", height_m=0.0)
        with self.assertRaisesRegex(ValueError, "未知坐标系"):
            station.frame_transform("table", "missing")
        with self.assertRaisesRegex(ValueError, "点在相机后方"):
            station.to_pixel([0.0, 0.0, 2.0], "top", frame="mat")

        incomplete = load_workstation(
            _write_station(self.root, include_mat_registration=False),
            root=self.root,
        )
        self.assertIsInstance(
            incomplete.to_surface((320.0, 240.0), "top", "mat", height_m=0.0),
            np.ndarray,
        )
        with self.assertRaisesRegex(ValueError, "缺少坐标变换"):
            incomplete.to_world((320.0, 240.0), "top", "mat", height_m=0.0)

    def test_rejects_non_rigid_workspace_transform(self):
        with self.assertRaisesRegex(ValueError, "正交"):
            load_workstation(
                _write_station(self.root, bad_workspace_transform=True),
                root=self.root,
            )

    def test_hash_mismatch_rejected(self):
        with self.assertRaisesRegex(ValueError, "摘要不匹配"):
            load_workstation(
                _write_station(self.root, intrinsics_sha256="0" * 64),
                root=self.root,
            )

    def test_wrist_hand_eye_has_no_static_world_path(self):
        station = load_workstation(
            _write_station(self.root, with_wrist=True),
            root=self.root,
        )
        self.assertEqual(station.camera("wrist").mount_kind, "gripper")
        np.testing.assert_allclose(
            station.frame_transform("gripper_frame_link", "cam_wrist"),
            np.eye(4),
            atol=1e-12,
        )
        with self.assertRaisesRegex(ValueError, "缺少坐标变换"):
            station.to_surface((320.0, 240.0), "wrist", "mat", height_m=0.0)

    def test_default_loader_merges_local_profile(self):
        _write_station(self.root)
        local = self.root / "configs/workstation.local.toml"
        local.write_text(
            'schema_version = 1\nworkstation_id = "local_override"\n',
            encoding="utf-8",
        )
        station = load_workstation(root=self.root)
        self.assertEqual(station.workstation_id, "local_override")
        self.assertEqual(station.profile_path, local.resolve())
        self.assertIn("top", station.cameras)

    def test_shared_provisional_profile_loads_without_hardware(self):
        station = load_workstation(
            ROOT / "configs/workstation.example.toml", root=ROOT
        )
        self.assertEqual(station.workspace_id, "workspace_main")
        self.assertEqual(station.status, "provisional")
        self.assertEqual(station.mounts["arm_A"]["base_bottom_above_table_m"], 0.0)
        self.assertEqual(station.mounts["arm_B"]["base_bottom_above_table_m"], 0.017)
        np.testing.assert_allclose(
            station.frame_transform("table", "base_B")[:3, 3],
            [0.0, 0.0, 0.017],
            atol=1e-12,
        )
        point = station.to_surface((310.0, 226.0), "top", "mat", height_m=0.02)
        self.assertEqual(point.shape, (3,))
        self.assertTrue(np.all(np.isfinite(point)))
        origin_pixel = station.to_pixel([0.0, 0.0, 0.0], "top", frame="mat")
        world = station.to_world(origin_pixel, "top", "mat", height_m=0.0)
        self.assertEqual(world.shape, (3,))
        self.assertTrue(np.all(np.isfinite(world)))
        # Full-mat extrapolation is allowed by default without hard local-region blocking.
        world_extrap = station.to_world((310.0, 226.0), "top", "mat", height_m=0.0)
        self.assertEqual(world_extrap.shape, (3,))
        self.assertTrue(np.all(np.isfinite(world_extrap)))
        with self.assertRaisesRegex(ValueError, "超出已验证局部标定区域"):
            station.to_world((310.0, 226.0), "top", "mat", height_m=0.0,
                             allow_outside_valid_region=False)
        # Wrist camera is candidate hand-eye: observation/relative servoing only, no world measurement.
        wrist = station.camera("wrist")
        self.assertEqual(wrist.mount_kind, "gripper")
        self.assertEqual(wrist.status, "candidate")
        self.assertFalse(wrist.allow_world_measurement)
        with self.assertRaisesRegex(ValueError, "仅用于观察"):
            station.to_world((320.0, 240.0), "wrist", "mat", height_m=0.0)
        np.testing.assert_allclose(
            station.frame_transform("base_B", "mat")[:3, 3],
            [0.21878911523, -0.001573063675, -0.003249262932],
            atol=1e-9,
        )

    def test_robot_tcp_compensation_and_dependency_hashes(self):
        profile = _write_station(self.root)
        urdf = self.root / "model.urdf"
        urdf.write_text("<robot name='so101'/>", encoding="utf-8")
        joints = self.root / "joints.json"
        joints.write_text('{"shoulder_pan": {"id": 1}}', encoding="utf-8")
        import hashlib
        urdf_sha = hashlib.sha256(urdf.read_bytes()).hexdigest()
        joints_sha = hashlib.sha256(joints.read_bytes()).hexdigest()
        mapping = self.root / "mapping.json"
        mapping.write_text(json.dumps({
            "schema_version": 1,
            "fixed_finger_tip_mm": [1.0, 2.0, 3.0],
            "provenance": {"urdf_sha256": urdf_sha, "calibration_sha256": joints_sha},
        }), encoding="utf-8")
        tcp = self.root / "tcp.json"
        tcp.write_text(json.dumps({
            "schema_version": 1,
            "parent_frame": "gripper_frame_link",
            "offset_mm": [-8.0, 4.5, -0.1],
        }), encoding="utf-8")
        comp = self.root / "comp.json"
        comp.write_text(json.dumps({"xy": [[0, 0]], "z": [0]}), encoding="utf-8")
        hw = self.root / "hw.local.toml"
        hw.write_text("[arms]\n", encoding="utf-8")

        extra = """
[robot]
type = "so101"
backend = "scs215"
model = "model.urdf"
arm = "arm_02"

[robot.calibration]
joints = "joints.json"
mapping = "mapping.json"
tcp = "tcp.json"

[compensation]
file = "comp.json"
frame = "mat"
x_range_m = [-0.02, 0.02]
y_range_m = [-0.02, 0.02]
pose = "center"
"""
        profile.write_text('hardware = "hw.local.toml"\n' + profile.read_text(encoding="utf-8") + extra, encoding="utf-8")
        station = load_workstation(profile, root=self.root)
        self.assertEqual(station.hardware_path, hw.resolve())
        self.assertIsNotNone(station.robot)
        self.assertEqual(station.robot.tcp_offset_mm, (-8.0, 4.5, -0.1))
        self.assertIsNotNone(station.compensation)
        station.compensation.check_point([0.01, -0.01, 0.0])
        with self.assertRaisesRegex(ValueError, "超出已验证局部标定区域"):
            station.compensation.check_point([0.05, 0.0, 0.0])

        # Removing tcp falls back to legacy mapping sidecar fixed_finger_tip_mm.
        profile.write_text(profile.read_text(encoding="utf-8").replace('tcp = "tcp.json"\n', ""), encoding="utf-8")
        station_legacy = load_workstation(profile, root=self.root)
        self.assertEqual(station_legacy.robot.tcp_offset_mm, (1.0, 2.0, 3.0))

        # Tampering with URDF breaks mapping provenance dependency check.
        urdf.write_text("<robot name='changed'/>", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "urdf_sha256"):
            load_workstation(profile, root=self.root)


if __name__ == "__main__":
    unittest.main()
