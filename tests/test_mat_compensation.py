import unittest
import numpy as np
from scripts.experiments.mat_compensation import estimate


class MatFit(unittest.TestCase):
    def test_inverse(self):
        rows = [[x,y,x+4,y-2,5+x/10] for x in (-50,0,50) for y in (-50,0,50)]
        rows += rows[:3]*2
        fit = estimate(rows)
        np.testing.assert_allclose(np.array([1,24,8]) @ fit["coefficients"],[-4,2,7])
        self.assertLess(fit["loo_xy_rms_mm"],1e-8)
        rows[-1][2] += 4
        # Construct an independent repeat because the original list shares references.
        rows[-1] = [*rows[-1]]
        rows[-1][2] -= 4
        self.assertFalse(estimate(rows)["repeat_pass"])
        self.assertNotIn("coefficients",estimate(rows))

    def test_partial(self):
        self.assertNotIn("coefficients",estimate([[1,2,3,4,5]]*3))
