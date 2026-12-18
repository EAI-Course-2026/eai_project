import unittest
from unittest.mock import patch
import numpy as np
from scripts.experiments import mat_scan as m
from scripts.experiments.grasp_preview import preview


class Scan(unittest.TestCase):
    def test_ruler(self):
        np.testing.assert_allclose(m.ruler("23.75；21.25"),[2.5,-17.5])
        r={"point":"E"}
        with patch("builtins.input",side_effect=["22 20","u","22 21",""]):
            m.enter(r)
        self.assertEqual(r["error"],0)

    def test_fit(self):
        rows=[dict(point=k,actual=(np.array(m.GRID[k])+[3,-2]).tolist(),fk=[0,0,1]) for k in "ABCDEFGHI"]
        model=m.fit(rows)
        np.testing.assert_allclose(m.corrected([5,10],model),[2,12])
        for yaw,tip in [(0,[-14,0]),(90,[0,-14]),(180,[14,0])]:
            p=preview(model,np.zeros(2),20,20,30,yaw,1)
            np.testing.assert_allclose(p["tip_xy_mm"],tip,atol=1e-8)
            self.assertAlmostEqual(p["grasp_z_mm"],5)
            self.assertAlmostEqual(p["approach_z_mm"],45)
        with self.assertRaises(ValueError):
            preview(model,np.zeros(2),20,20,23,0,1)
