import json
import tempfile
import unittest
from contextlib import nullcontext
from pathlib import Path
from unittest.mock import Mock, patch
from scripts.calibration import gripper_gap as g


class Gap(unittest.TestCase):
    def test_parse(self):
        self.assertEqual(g.parse("22.5"),(22.5,None))
        self.assertEqual(g.parse("30，24"),(30,24))
        for line in ("-1","nan","20 25","10 inf","1 2 3"):
            with self.assertRaises(ValueError):
                g.parse(line)

    def test_session(self):
        bus=Mock()
        bus.read.return_value=400
        def sample(_):
            return dict(raw={"gripper":400+len(rows)*10},stats={"gripper":{"spread":1}},time="test")
        with tempfile.TemporaryDirectory() as tmp, patch.object(g.ph,"sample",side_effect=sample),patch("builtins.print"):
            folder=Path(tmp)
            rows=[]
            for keys,values in [(" su  q",["","12","16"]),(" "*10+"q",[str(n) for _,n in g.PLAN[2:]])]:
                stream=iter(keys)
                with patch.object(g,"single_keys",side_effect=lambda:nullcontext(lambda t:next(stream))),patch("builtins.input",side_effect=values):
                    g.capture(bus,folder,rows)
                rows=json.loads((folder/"marks.json").read_text())
            self.assertEqual(len(rows),12)
            lookup=json.loads((folder/"lookup.json").read_text())
            self.assertEqual(lookup["张开"]["interpolated_raw_at_station"]["26"],435)
            self.assertNotIn("36",lookup["合拢"]["interpolated_raw_at_station"])
            self.assertFalse(bus.write.called)

    def test_skip_and_nonmonotone(self):
        with tempfile.TemporaryDirectory() as tmp, patch("builtins.print"):
            rows=[dict(direction="张开",gap_mm=i,raw=r) for i,r in enumerate([500,510,505])]
            g.export(Path(tmp),rows+[dict(direction="合拢",skipped=True)])
            data=json.loads((Path(tmp)/"lookup.json").read_text())
            self.assertNotIn("interpolated_raw_at_station",data["张开"])
