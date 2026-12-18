import json
from contextlib import redirect_stdout
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from lerobot.motors import MotorCalibration

from eai_robot.geometry.joint_mapping import (
    ALL_MOTOR_NAMES,
    ARM_JOINT_NAMES,
    SO101JointMapper,
    load_raw_to_urdf_deg,
    load_sidecar,
)
from scripts.calibration import calibrate_kinematics as kin


def make_calibration():
    ranges = {
        "shoulder_pan": (156, 878),
        "shoulder_lift": (151, 843),
        "elbow_flex": (189, 805),
        "wrist_flex": (248, 926),
        "wrist_roll": (4, 1021),
        "gripper": (340, 742),
    }
    return {
        name: MotorCalibration(index, 0, 0, *ranges[name])
        for index, name in enumerate(ALL_MOTOR_NAMES, start=1)
    }


class AffineMappingTests(unittest.TestCase):
    def setUp(self):
        self.calibration = make_calibration()
        self.mapper = SO101JointMapper(
            self.calibration,
            raw_to_urdf_deg={"shoulder_pan": {"slope_deg_per_count": 0.3, "intercept_deg": -10.0}},
        )

    def test_raw_and_degree_are_affine_round_trip(self):
        self.assertAlmostEqual(self.mapper.raw_to_urdf_degrees("shoulder_pan", 500), 140.0)
        self.assertEqual(self.mapper.urdf_degrees_to_raw("shoulder_pan", 140.0), 500)
        self.assertAlmostEqual(self.mapper.raw_to_urdf_degrees("shoulder_pan", 100, clip=True),
                               0.3 * 156 - 10.0)
        self.assertAlmostEqual(self.mapper.raw_to_urdf_degrees("shoulder_pan", 100, clip=False), 20.0)

    def test_normalized_endpoints_follow_affine_map(self):
        cal = self.calibration["shoulder_pan"]
        self.assertAlmostEqual(self.mapper.normalized_to_urdf_degrees("shoulder_pan", -100),
                               0.3 * cal.range_min - 10.0)
        self.assertAlmostEqual(self.mapper.normalized_to_urdf_degrees("shoulder_pan", 100),
                               0.3 * cal.range_max - 10.0)
        self.assertAlmostEqual(self.mapper.urdf_degrees_to_normalized("shoulder_pan", 140.0),
                               200 * (500 - cal.range_min) / (cal.range_max - cal.range_min) - 100)

    def test_affine_overrides_zero_offset_only_for_that_joint(self):
        mapper = SO101JointMapper(
            self.calibration,
            zero_offset_deg={"shoulder_pan": 15.0, "shoulder_lift": -18.0},
            raw_to_urdf_deg={"shoulder_pan": {"slope_deg_per_count": 0.3, "intercept_deg": -10.0}},
        )
        self.assertAlmostEqual(mapper.raw_to_urdf_degrees("shoulder_pan", 500), 140.0)
        with_offset = mapper.raw_to_urdf_degrees("shoulder_lift", 151)
        self.assertAlmostEqual(with_offset, -118.0, places=3)

    def test_invalid_affine_sidecar_is_rejected(self):
        self.assertRaises(ValueError, SO101JointMapper, self.calibration,
                          raw_to_urdf_deg={"shoulder_pan": {"slope_deg_per_count": 0,
                                                             "intercept_deg": 0}})
        self.assertRaises(ValueError, SO101JointMapper, self.calibration,
                          raw_to_urdf_deg={"gripper": {"slope_deg_per_count": 0.3,
                                                       "intercept_deg": 0}})

    def test_sidecar_loader_reads_both_sections(self):
        with tempfile.TemporaryDirectory() as directory:
            cal = Path(directory) / "arm.json"
            cal.write_text(json.dumps({}))
            cal.with_suffix(".zero.json").write_text(json.dumps({
                "schema_version": 2,
                "zero_offset_deg": {"shoulder_lift": -18.0},
                "raw_to_urdf_deg": {"elbow_flex": {"slope_deg_per_count": 0.292,
                                                    "intercept_deg": -30.5}},
            }))
            self.assertEqual(load_raw_to_urdf_deg(cal), {"elbow_flex": (0.292, -30.5)})
            self.assertEqual(load_sidecar(cal)["zero_offset_deg"], {"shoulder_lift": -18.0})
            cal.with_suffix(".zero.json").write_text(json.dumps({
                "raw_to_urdf_deg": {"elbow_flex": {"slope_deg_per_count": -0.2,
                                                    "intercept_deg": 0}},
            }))
            with self.assertRaises(ValueError):
                load_raw_to_urdf_deg(cal)


class FitTests(unittest.TestCase):
    def test_exact_linear_marks_are_accepted(self):
        marks = [dict(joint="elbow_flex", raw=r, angle_deg=0.3 * r - 40.0) for r in (200, 400, 600, 800)]
        result = kin.fit_joint("elbow_flex", marks)
        self.assertTrue(result["accepted"])
        self.assertAlmostEqual(result["slope_deg_per_count"], 0.3)
        self.assertAlmostEqual(result["intercept_deg"], -40.0)
        self.assertAlmostEqual(result["rmse_deg"], 0.0)

    def test_bad_residual_and_negative_slope_are_rejected(self):
        noisy = [dict(joint="elbow_flex", raw=r, angle_deg=a)
                 for r, a in ((200, 10.0), (400, 65.0), (600, 125.0), (800, 200.0))]
        result = kin.fit_joint("elbow_flex", noisy)
        self.assertFalse(result["accepted"])
        self.assertTrue(any("残差" in reason or "RMSE" in reason for reason in result["reasons"]))
        negative = [dict(joint="elbow_flex", raw=r, angle_deg=-0.3 * r) for r in (200, 400, 600)]
        self.assertFalse(kin.fit_joint("elbow_flex", negative)["accepted"])

    def test_minimum_points_and_span_are_enforced(self):
        two = [dict(joint="elbow_flex", raw=r, angle_deg=0.3 * r) for r in (200, 800)]
        self.assertFalse(kin.fit_joint("elbow_flex", two)["accepted"])
        small = [dict(joint="elbow_flex", raw=r, angle_deg=0.3 * r) for r in (200, 230, 260)]
        result = kin.fit_joint("elbow_flex", small, min_span_deg=10.0)
        self.assertTrue(result["accepted"])

    def test_fit_capture_writes_candidate_without_touching_original(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            cal = root / "arm.json"
            calibration = make_calibration()
            cal.write_text(json.dumps({name: vars(item) for name, item in calibration.items()}))
            sidecar = cal.with_suffix(".zero.json")
            sidecar.write_text(json.dumps({
                "schema_version": 1,
                "zero_offset_deg": {"shoulder_lift": -18.0, "elbow_flex": 2.0},
                "provenance": {"arm": "arm_02"},
            }))
            capture = root / "capture"
            capture.mkdir()
            marks = []
            for name in ("shoulder_pan", "elbow_flex"):
                for raw in (300, 500, 700):
                    marks.append(dict(joint=name, raw=raw, angle_deg=0.3 * raw - 40.0))
            (capture / "marks.json").write_text(json.dumps(marks))
            output = root / "candidate.zero.json"
            report, candidate = kin.fit_capture(
                capture, cal, arm="B", output=output,
            )
            self.assertEqual(set(report["accepted"]), {"shoulder_pan", "elbow_flex"})
            self.assertTrue(output.is_file())
            self.assertEqual(json.loads(sidecar.read_text())["zero_offset_deg"]["elbow_flex"], 2.0)
            self.assertEqual(set(candidate["raw_to_urdf_deg"]), {"shoulder_pan", "elbow_flex"})
            self.assertNotIn("elbow_flex", candidate["zero_offset_deg"])
            self.assertEqual(candidate["zero_offset_deg"]["shoulder_lift"], -18.0)
            loaded = load_sidecar_output = json.loads(output.read_text())
            self.assertIn("raw_to_urdf_deg", loaded)
            self.assertIn("raw_to_urdf_deg", load_sidecar_output)


class CaptureTests(unittest.TestCase):
    class Bus:
        hardware_limits = {name: (0, 1023) for name in ("shoulder_pan", "shoulder_lift",
                                                        "elbow_flex", "wrist_flex", "wrist_roll", "gripper")}

        def __init__(self):
            self.pos = 500
            self.torque = 0

        def read(self, reg, name, *, normalize, num_retry):
            assert not normalize and num_retry == 0
            if reg == "Present_Position":
                return self.pos
            if reg == "Torque_Enable":
                return self.torque
            if reg == "Present_Voltage":
                return 49
            if reg == "Present_Temperature":
                return 20
            if reg == "Present_Load":
                return 0
            return 0

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.cal = self.root / "arm.json"
        calibration = make_calibration()
        self.cal.write_text(json.dumps({name: vars(item) for name, item in calibration.items()}))
        self.config = {"calibration": str(self.cal)}
        self.bus = self.Bus()
        self.enterContext(patch.object(kin.time, "sleep"))
        self.enterContext(redirect_stdout(io.StringIO()))

    def test_capture_logs_trace_and_mark(self):
        commands = iter(["j shoulder_lift", "m 12.5", "q"])
        marks = kin.capture("B", self.config, self.root / "cap", self.bus,
                            lambda _timeout: next(commands, None),
                            baseline_samples=2, mark_samples=3, max_spread=3)
        self.assertEqual(len(marks), 1)
        mark = marks[0]
        self.assertEqual((mark["joint"], mark["raw"], mark["angle_deg"]), ("shoulder_lift", 500, 12.5))
        saved = json.loads((self.root / "cap" / "marks.json").read_text())
        self.assertEqual(saved, marks)
        events = [json.loads(line)["event"]
                  for line in (self.root / "cap" / "trace.jsonl").read_text().splitlines()]
        self.assertIn("diagnostics", events)
        self.assertIn("mark_start", events)
        self.assertIn("mark", events)
        meta = json.loads((self.root / "cap" / "meta.json").read_text())
        self.assertEqual(meta["torque_writes"], 0)
        self.assertEqual(meta["arm"], "B")
        self.assertTrue((self.root / "cap" / "original.json").is_file())

    def test_capture_refuses_torque_and_large_spread(self):
        self.bus.torque = 1
        with self.assertRaisesRegex(RuntimeError, "带扭矩"):
            kin.capture("B", self.config, self.root / "bad", self.bus,
                        lambda _timeout: None, baseline_samples=1, mark_samples=2)
        self.bus.torque = 0
        commands = iter(["m 10", "q"])
        # A moving arm exceeds spread; no mark is saved.
        def read_command(_timeout):
            try:
                return next(commands)
            finally:
                if self.bus.pos == 500:
                    self.bus.pos = 503
        marks = kin.capture("B", self.config, self.root / "moving", self.bus, read_command,
                            baseline_samples=1, mark_samples=2, max_spread=1)
        self.assertEqual(marks, [])


if __name__ == "__main__":
    unittest.main()
