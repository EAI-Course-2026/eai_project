import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from eai_robot.geometry import fk_validation as fv
from scripts import fk_check


def grid_mm(spacing=50.0, z=0.0):
    x, y = np.meshgrid([0.0, spacing, 2 * spacing], [0.0, spacing, 2 * spacing])
    return np.column_stack([x.ravel(), y.ravel(), np.full(x.size, z)])


def rotation(axis, degrees):
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    rad = np.deg2rad(degrees)
    x, y, z = axis
    c, s = np.cos(rad), np.sin(rad)
    return np.array(
        [
            [c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s],
            [y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s],
            [z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c)],
        ]
    )


class FKValidationTests(unittest.TestCase):
    def setUp(self):
        self.real = grid_mm()
        self.rotation = rotation([0.3, 1.0, 0.2], 18.0) @ rotation([0, 0, 1], 27.0)
        self.translation = np.array([135.0, -42.0, 18.0])
        self.model = (self.rotation.T @ (self.real - self.translation).T).T

    def test_fit_plane_and_kabsch_recover_rigid_pose(self):
        distances, normal = fv.fit_plane(self.model)
        self.assertLess(np.max(np.abs(distances)), 1e-10)
        self.assertAlmostEqual(float(np.linalg.norm(normal)), 1.0, places=12)

        recovered, translation, aligned = fv.kabsch_align(self.model, self.real)
        np.testing.assert_allclose(recovered, self.rotation, atol=1e-10)
        np.testing.assert_allclose(translation, self.translation, atol=1e-9)
        np.testing.assert_allclose(aligned, self.real, atol=1e-9)
        self.assertAlmostEqual(float(np.linalg.det(recovered)), 1.0, places=12)

    def test_units_and_report(self):
        fk_m = self.model / 1000.0
        cells = self.real[:, :2] / 5.0
        report = fv.analyse(
            fk_m,
            cells,
            fk_unit="m",
            mat_unit_mm=5.0,
            joints_deg=np.zeros((9, 6)),
            metadata={"arm": "arm_02"},
        )
        self.assertEqual(report["point_count"], 9)
        self.assertEqual(report["pairwise"]["count"], 36)
        self.assertAlmostEqual(report["pairwise"]["scale_ratio"], 1.0, places=9)
        self.assertLess(report["alignment"]["rms_3d_mm"], 1e-8)
        self.assertEqual(report["diagnosis"]["status"], "good")
        self.assertEqual(report["joints_deg"], [[0.0] * 6] * 9)
        self.assertEqual(report["metadata"], {"arm": "arm_02"})
        np.testing.assert_allclose(report["points"][0]["fk_mm"], self.model[0], atol=1e-9)
        np.testing.assert_allclose(
            np.asarray(report["alignment"]["board_from_base"])[:3, :3],
            self.rotation,
            atol=1e-9,
        )
        self.assertIn("SO101 FK 精度校验", fv.format_report(report))

    def test_scale_error_detected(self):
        report = fv.analyse(
            self.real * 1.3,
            self.real[:, :2],
            fk_unit="mm",
            mat_unit_mm=1.0,
        )
        self.assertAlmostEqual(report["pairwise"]["scale_ratio"], 1.3, places=9)
        self.assertEqual(report["diagnosis"]["status"], "check")
        self.assertTrue(any("尺度比例" in message for message in report["diagnosis"]["messages"]))

    def test_plane_error_detected(self):
        warped = self.model.copy()
        warped[4, 2] += 60.0
        report = fv.analyse(warped, self.real[:, :2], fk_unit="mm", mat_unit_mm=1.0)
        self.assertGreater(report["plane"]["max_abs_mm"], 8.0)
        self.assertEqual(report["diagnosis"]["status"], "check")
        self.assertTrue(any("共面性" in message for message in report["diagnosis"]["messages"]))

    def test_invalid_inputs(self):
        with self.assertRaises(ValueError):
            fv.analyse(self.model[:5], self.real[:, :2], fk_unit="mm", mat_unit_mm=1.0)
        with self.assertRaises(ValueError):
            fv.analyse(self.model, self.real[:, :2], fk_unit="cm", mat_unit_mm=1.0)
        with self.assertRaises(ValueError):
            fv.analyse(self.model, self.real[:, :2], fk_unit="mm", mat_unit_mm=0)
        with self.assertRaises(ValueError):
            fv.kabsch_align(np.zeros((4, 3)), np.zeros((4, 3)))
        with self.assertRaises(ValueError):
            fv.analyse(
                self.model,
                self.real[:, :2],
                fk_unit="mm",
                mat_unit_mm=1.0,
                joints_deg=np.zeros((9, 5)),
            )
        with self.assertRaises(ValueError):
            fv.analyse(np.full((3, 3), np.nan), np.zeros((3, 2)), fk_unit="mm", mat_unit_mm=1.0)

    def test_cli_reads_json_and_writes_report(self):
        payload = {
            "arm": "arm_02",
            "fk_unit": "m",
            "mat_unit_mm": 5.0,
            "fk_points": (self.model / 1000.0).tolist(),
            "mat_points": (self.real[:, :2] / 5.0).tolist(),
            "notes": "unit test",
        }
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "input.json"
            output = Path(directory) / "report.json"
            source.write_text(json.dumps(payload), encoding="utf-8")
            with contextlib.redirect_stdout(io.StringIO()):
                code = fk_check.main([str(source), "--output", str(output)])
            self.assertEqual(code, 0)
            saved = json.loads(output.read_text(encoding="utf-8"))
            self.assertEqual(saved["diagnosis"]["status"], "good")
            self.assertEqual(saved["metadata"]["notes"], "unit test")
            with contextlib.redirect_stdout(io.StringIO()):
                with self.assertRaises(SystemExit):
                    fk_check.main([str(source), "--output", str(output)])


if __name__ == "__main__":
    unittest.main()
