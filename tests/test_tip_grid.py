import unittest
import numpy as np
from scripts.experiments import tip_grid as g


class TipGridTests(unittest.TestCase):
    def test_tip_and_grid(self):
        offset = np.array([12.,-10.,35.])
        poses = []
        for i,n in enumerate(g.PLAN):
            T = g.phone.FK.forward_kinematics([0,0,0,i*5,i*17])
            x,y = g.XY[n]
            T[:3,3] = (np.array([220+50*y,-50*x,10])-T[:3,:3]@offset)/1000
            poses.append(T)
        out = g.analyse(poses,50)
        np.testing.assert_allclose(out["fixed_corner"]["offset_mm"],offset,atol=1e-8)
        self.assertEqual(len(out["pairs"]),36)
        self.assertLess(out["distance_mm"]["rms"],1e-8)
        self.assertLess(out["plane_mm"]["rms"],1e-8)
        poses[-1][2,3] += .01
        changed = g.analyse(poses,50)
        self.assertAlmostEqual(changed["fixed_corner"]["validation_mm"]["max_abs"],10)
        self.assertGreater(changed["plane_mm"]["rms"],0)

    def test_degenerate(self):
        with self.assertRaises(ValueError):
            g.analyse([np.eye(4)]*10,50)
