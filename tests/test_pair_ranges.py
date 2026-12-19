from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from scripts.calibration import calibrate_pair as pair


class FakeBus:
    hardware_limits = dict.fromkeys(pair.JOINTS, (0, 1023))
    pos = 500
    torque = 0

    def read(self, reg, name, *, normalize, num_retry):
        assert not normalize and num_retry == 0
        return {"Present_Position": self.pos, "Torque_Enable": self.torque}.get(reg, 0)


class PairRanges(unittest.TestCase):
    def setUp(self):
        self.folder = Path(self.enterContext(tempfile.TemporaryDirectory())) / "B"
        self.config = {"calibration": "calibration/scs215_so101.json"}
        self.bus = FakeBus()
        self.enterContext(patch.object(pair.time, "sleep"))
        self.enterContext(redirect_stdout(io.StringIO()))

    def test_capture(self):
        def keys():
            for _ in range(100):
                yield None
            yield " "
            yield "u"
            for i in range(36):
                self.bus.pos = 300 if i%2 == 0 else 700
                yield None
                yield " "
                for _ in range(14):
                    yield None
        seq = keys()
        pair.capture("B", self.config, self.folder, self.bus, lambda _: next(seq), False)
        cal = pair.load(self.folder/"candidate.json")
        self.assertEqual(len(json.loads((self.folder/"marks.json").read_text())), 36)
        self.assertEqual((cal["elbow_flex"].range_min,cal["elbow_flex"].range_max),(300,700))
        self.assertEqual((self.folder/"original.json").read_bytes(),Path(self.config["calibration"]).read_bytes())

    def test_torque(self):
        self.bus.torque = 1
        with self.assertRaisesRegex(RuntimeError, "扭矩"):
            pair.capture("B", self.config, self.folder, self.bus, lambda _: None, True)

    def test_jump(self):
        old = pair.load(Path(self.config["calibration"]))
        jumps = {n: [] for n in pair.JOINTS}
        jumps["wrist_roll"].append([2,1022,4])
        marks = [{"median": x} for x in [300,700]*18]
        details, candidate = pair.report(old,self.bus.hardware_limits,marks,jumps)
        self.assertNotIn("wrist_roll",candidate)
        self.assertTrue(details["wrist_roll"]["warnings"])
