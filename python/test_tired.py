"""The model of tired muscles against its formulas. Needs only NumPy. Run: python -m unittest test_tired"""

import unittest

import numpy as np

from bench.tired import ANKLE, Fatigue


def hold(fatigue, asked, seconds, step=0.02):
    for _ in range(round(seconds / step)):
        does = fatigue.allow(np.array([asked]))
        fatigue.work(np.array([asked]), does, step)
    return fatigue.tired[0]


class Tired(unittest.TestCase):
    def test_all_out_gets_weaker_along_the_formula(self):
        # Everything that is not tired works, so d/dt tired = F (1 - tired) - R tired.
        tires, recovers = ANKLE
        for seconds in (30, 120, 600):
            true = tires / (tires + recovers) * (1 - np.exp(-(tires + recovers) * seconds))
            self.assertAlmostEqual(hold(Fatigue(["soleus_r"]), 1.0, seconds), true, delta=1e-3)

    def test_recovers_along_the_formula(self):
        left = hold(Fatigue(["soleus_r"], 0.6), 0.01, 60)
        # 15 times faster than while it works. The little that it still does tires it by less than 0.004.
        self.assertAlmostEqual(left, 0.6 * np.exp(-15 * ANKLE[1] * 60), delta=0.004)

    def test_does_what_it_should_until_nothing_rests(self):
        fatigue = Fatigue(["soleus_r", "soleus_l"], [0.3, 0.8])
        np.testing.assert_allclose(fatigue.allow(np.array([0.5, 0.5])), [0.5, 0.2])

    def test_holds_half_the_strength_about_as_long_as_the_formula_says(self):
        # Half of it works all the time: tired = F / R / 2 (1 - exp(-R t)) until half of the muscle is tired.
        tires, recovers = ANKLE
        true = -np.log(1 - recovers / tires) / recovers
        fatigue, seconds = Fatigue(["soleus_r"]), 0.0
        while fatigue.allow(np.array([0.5]))[0] >= 0.5:
            hold(fatigue, 0.5, 0.1)
            seconds += 0.1
        self.assertAlmostEqual(seconds, true, delta=1)

    def test_rejects_shares_that_cannot_be(self):
        for wrong in (-0.1, 1.1, np.nan):
            with self.assertRaises(ValueError):
                Fatigue(["soleus_r"], wrong)


if __name__ == "__main__":
    unittest.main()
