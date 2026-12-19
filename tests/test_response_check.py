from __future__ import annotations

import io
import json
import math
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace

import numpy as np

from eai_robot.calibration.servo.results import load as load_calibration
from eai_robot.runtime.execution import response_check as rc
from eai_robot.control.reset import pair_ready
from scripts import control_check as cc


def make_calibration():
    return {
        name: SimpleNamespace(
            id=index,
            range_min=0,
            range_max=1000,
            drive_mode=0,
        )
        for index, name in enumerate(rc.JOINTS, 1)
    }


def raw_from_points(points):
    values = []
    for index, value in enumerate(points):
        if index == 5:
            values.append(int(round(value / 100.0 * 1000)))
        else:
            values.append(int(round((value + 100.0) / 200.0 * 1000)))
    return values


class FakeBus:
    def __init__(self, raw):
        self.raw = list(raw)
        self.torque = [1] * 6
        self.voltage = 50
        self.load = 0

    def read(self, register, joint, normalize=False, num_retry=0, **kwargs):
        index = rc.JOINTS.index(joint)
        if register == "Torque_Enable":
            return self.torque[index]
        if register == "Status":
            return 0
        if register == "Present_Position":
            return int(self.raw[index])
        if register == "Present_Load":
            return self.load
        if register == "Present_Voltage":
            return self.voltage
        raise KeyError(register)


class FakeOwner:
    def __init__(self, center):
        self.robot = SimpleNamespace(
            calibration=make_calibration(),
            bus=FakeBus(raw_from_points(center)),
        )
        self.sent: list[list[float]] = []

    def _thread(self):
        return None

    def send(self, target, *, before_write=None):
        if before_write is not None:
            before_write()
        values = rc.validate_command(target, "sent target")
        self.robot.bus.raw = raw_from_points(values)
        self.sent.append(values.tolist())
        return {f"{name}.pos": float(values[i]) for i, name in enumerate(rc.JOINTS)}


class ResponseCheckTests(unittest.TestCase):
    def test_generate_track_and_load_profiles(self):
        center = [0, 0, 0, 0, 0, 50]
        samples, trials = rc.generate_track(
            center,
            hz=20.0,
            amplitude=2.0,
            frequencies=(0.2,),
            cycles=1.0,
            axes=("shoulder_lift", "elbow_flex"),
            ramp_s=0.2,
            settle_s=0.1,
        )
        self.assertEqual(len(trials), 1)
        self.assertEqual(trials[0]["id"], "0.2Hz")
        stages = {sample["stage"] for sample in samples}
        self.assertEqual(stages, {"ramp_in", "steady", "ramp_out", "settle"})
        np.testing.assert_allclose(samples[0]["command"], center, atol=1e-12)
        np.testing.assert_allclose(samples[-1]["command"], center, atol=1e-12)
        steady = [sample for sample in samples if sample["stage"] == "steady"]
        self.assertGreater(len(steady), 5)
        fit = rc.fit_sinusoid(
            [s["t"] for s in steady],
            [s["command"][1] for s in steady],
            0.2,
        )
        self.assertAlmostEqual(fit["amplitude"], 2.0, places=2)

        targets = [
            {"name": "ready", "target": center},
            {"name": "left", "target": [4, 0, 0, 0, 0, 50]},
        ]
        load_samples, metadata = rc.generate_load(
            center, targets, hz=20.0, move_s=0.4, hold_s=0.6, hold_settle_s=0.2
        )
        self.assertEqual([item["name"] for item in metadata], ["ready", "left"])
        self.assertFalse(metadata[0]["moved"])
        self.assertTrue(metadata[1]["moved"])
        self.assertIn("hold", {sample["stage"] for sample in load_samples})
        self.assertIn("move_out", {sample["stage"] for sample in load_samples})
        self.assertIn("move_back", {sample["stage"] for sample in load_samples})
        self.assertLess(
            max(
                abs(a - b)
                for first, second in zip(load_samples, load_samples[1:])
                for a, b in zip(first["command"], second["command"])
            ),
            2.0,
        )

    def test_analyze_track_phase_amplitude_roundness_and_cadence(self):
        hz = 50.0
        frequency = 0.5
        times = np.arange(0.0, 4.0 + 1e-9, 1.0 / hz)
        amplitude = 2.0
        phase_lag = math.radians(30.0)
        ratio = 0.8
        commands = np.tile(np.array([0.0, 0.0, 0.0, 0.0, 0.0, 50.0]), (len(times), 1))
        measured = commands.copy()
        commands[:, 1] = amplitude * np.sin(2 * math.pi * frequency * times)
        commands[:, 2] = amplitude * np.sin(2 * math.pi * frequency * times + math.pi / 2)
        measured[:, 1] = ratio * amplitude * np.sin(2 * math.pi * frequency * times - phase_lag)
        measured[:, 2] = ratio * amplitude * np.sin(
            2 * math.pi * frequency * times + math.pi / 2 - phase_lag
        )
        rows = [
            {
                "event": "sample",
                "t": float(t),
                "t_sched": float(t),
                "trial": "0.5Hz",
                "stage": "steady",
                "command": commands[i].tolist(),
                "measured": measured[i].tolist(),
                "supply": {"shoulder_lift": {"load": 10, "voltage": 50}},
            }
            for i, t in enumerate(times)
        ]
        trials = [
            {
                "id": "0.5Hz",
                "frequency_hz": frequency,
                "amplitude_points": amplitude,
                "axes": ["shoulder_lift", "elbow_flex"],
                "phase_degrees": 90.0,
            }
        ]
        report = rc.analyze_track(rows, trials, hz=hz)
        metrics = report["trials"][0]["axes_metrics"]["shoulder_lift"]
        self.assertAlmostEqual(metrics["amplitude_ratio"], ratio, places=2)
        self.assertAlmostEqual(metrics["phase_lag_deg"], 30.0, places=1)
        self.assertLess(metrics["fit_residual_rms_points"], 1e-4)
        circle = report["trials"][0]["circle"]
        self.assertAlmostEqual(circle["radius_mean_ratio"], ratio, places=2)
        self.assertGreater(circle["roundness_min_over_max"], 0.98)
        self.assertAlmostEqual(circle["quadrature_error_deg"], 0.0, places=1)
        self.assertAlmostEqual(report["timing"]["achieved_hz_median"], hz, places=1)

    def test_analyze_load_sag_drift_oscillation_and_supply(self):
        target = [0.0, 0.0, 0.0, 0.0, 0.0, 50.0]
        times = np.linspace(0.0, 2.0, 31)
        measured = []
        for t in times:
            row = np.asarray(target, dtype=float)
            row[1] += 0.8 + 0.1 * t
            row[2] += 0.05 * np.sin(4 * t)
            measured.append(row.tolist())
        rows = [
            {
                "event": "sample",
                "t": float(t),
                "trial": "hold",
                "stage": "hold",
                "command": target,
                "measured": measured[i],
                "supply": {"elbow_flex": {"load": 200, "voltage": 47}},
            }
            for i, t in enumerate(times)
        ]
        report = rc.analyze_load(
            rows,
            [{"name": "hold", "target": target}],
            hz=15.0,
        )
        trial = report["trials"][0]
        self.assertAlmostEqual(trial["sag_per_axis"]["肩抬"], 0.8 + 0.1, places=2)
        self.assertGreater(trial["drift_max_abs_points_per_s"], 0.05)
        self.assertGreater(trial["oscillation_max_ptp_points"], 0.05)
        self.assertEqual(trial["supply"]["min_voltage_v"], 4.7)
        self.assertEqual(trial["supply"]["max_abs_load"], 200.0)

    def test_analyze_reset_trace(self):
        calibration = make_calibration()
        target = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 50.0])
        target_raw = raw_from_points(target)
        rows = [
            {
                "t": 1.0,
                "attempt": 1,
                "index": 1,
                "raw": raw_from_points([0, -5, 0, 0, 0, 50]),
                "sent": {f"{name}.pos": value for name, value in zip(rc.JOINTS, [0, -4, 0, 0, 0, 50])},
                "supply": {"shoulder_lift": {"load": 50, "voltage": 50}},
            },
            {
                "t": 1.1,
                "attempt": 1,
                "index": 2,
                "raw": raw_from_points([0, 0.5, 0, 0, 0, 50]),
                "sent": {f"{name}.pos": value for name, value in zip(rc.JOINTS, [0, 0, 0, 0, 0, 50])},
                "supply": {"shoulder_lift": {"load": 100, "voltage": 44}},
            },
            {"t": 1.2, "attempt": 1, "event": "supply_dip", "supply": {"shoulder_lift": {"load": 100, "voltage": 44}}},
            {"t": 1.3, "attempt": 1, "settled": target_raw},
        ]
        report = rc.analyze_reset(rows, calibration=calibration, target_points=target)
        self.assertEqual(report["sample_count"], 2)
        self.assertEqual(report["attempts"], 1)
        self.assertAlmostEqual(report["endpoint"]["max_abs_error_points"], 0.0, places=6)
        self.assertGreater(report["tracking"]["max_abs_points"], 0.0)
        self.assertAlmostEqual(report["overshoot"]["max_points"], 0.4, places=3)
        self.assertEqual(report["supply"]["dip_events"], 1)
        self.assertEqual(report["supply"]["min_voltage_v"], 4.4)

    def test_parse_targets_and_plan_validation(self):
        calibration_path = Path(__file__).resolve().parents[1] / "calibration/scs215_so101.json"
        calibration = load_calibration(calibration_path)
        setup = {"calibration": calibration, "calibration_path": calibration_path}
        center = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 50.0])
        targets = cc.parse_targets(
            ["left=shoulder_pan:+4,shoulder_lift:-2", "ready"],
            center,
            setup=setup,
        )
        self.assertEqual(targets[0]["name"], "left")
        self.assertAlmostEqual(targets[0]["target"][0], 4.0)
        self.assertAlmostEqual(targets[0]["target"][1], -2.0)
        self.assertEqual(targets[1]["name"], "ready")
        with self.assertRaises(ValueError):
            cc.parse_targets(["bad=shoulder_pan:+99"], center, setup=setup)
        with self.assertRaises(ValueError):
            cc.parse_targets(["bad=unknown_joint:+4"], center, setup=setup)
        samples, _ = rc.generate_load(
            center,
            [{"name": "left", "target": targets[0]["target"]}],
            hz=15.0,
            move_s=1.0,
            hold_s=0.5,
            hold_settle_s=0.2,
        )
        cc.validate_plan(samples, setup=setup, max_command_step=2.0)
        with self.assertRaises(ValueError):
            cc.validate_plan(samples, setup=setup, max_command_step=0.001)

    def test_execute_trace_records_and_analyzes_load(self):
        center = [0.0, 0.0, 0.0, 0.0, 0.0, 50.0]
        owner = FakeOwner(center)
        samples, metadata = rc.generate_load(
            center,
            [{"name": "hold", "target": center}],
            hz=20.0,
            move_s=0.2,
            hold_s=0.4,
            hold_settle_s=0.1,
        )
        stream = io.StringIO()

        def read_key(timeout=0):
            return None

        sent = cc.execute_trace(
            owner,
            samples,
            mode="load",
            hz=20.0,
            trace_stream=stream,
            read_key=read_key,
            max_tracking_error=5.0,
            max_command_step=2.0,
        )
        self.assertEqual(sent, len(samples))
        self.assertGreater(len(owner.sent), 5)
        rows = [json.loads(line) for line in stream.getvalue().splitlines()]
        self.assertEqual(rows[-1]["event"], "control_complete")
        report = rc.analyze_load(rows, metadata, hz=20.0)
        self.assertLess(report["overall"]["max_sag_abs_points"], 1e-6)

    def test_execute_trace_aborts_on_key_without_dropping_torque(self):
        center = [0.0, 0.0, 0.0, 0.0, 0.0, 50.0]
        owner = FakeOwner(center)
        samples, _ = rc.generate_load(
            center,
            [{"name": "hold", "target": center}],
            hz=20.0,
            move_s=0.2,
            hold_s=0.4,
            hold_settle_s=0.1,
        )
        stream = io.StringIO()
        count = {"n": 0}

        def read_key(timeout=0):
            count["n"] += 1
            return "q" if count["n"] > 12 else None

        with self.assertRaises(pair_ready.ResetCancelled):
            cc.execute_trace(
                owner,
                samples,
                mode="load",
                hz=20.0,
                trace_stream=stream,
                read_key=read_key,
                max_tracking_error=5.0,
                max_command_step=2.0,
            )
        rows = [json.loads(line) for line in stream.getvalue().splitlines()]
        self.assertTrue(any(row.get("event") == "error" for row in rows))
        self.assertLess(len(owner.sent), len(samples))
        self.assertEqual(owner.robot.bus.torque, [1] * 6)


if __name__ == "__main__":
    unittest.main()
