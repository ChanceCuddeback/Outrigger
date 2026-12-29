"""The simulated insole against MuJoCo's own force sensors. Run: python -m unittest test_bench, with MYOASSIST set."""

import unittest

import numpy as np

from bench.record import WALKERS
from bench.walker import SIDES, Device, Walker, column, readings


class Insole(unittest.TestCase):
    def test_reads_what_the_floor_does(self):
        walker = Walker(6, Device(), numbers=np.loadtxt(WALKERS / "level.txt"))
        for insole in walker.insoles.values():
            insole.gain[:] = 1
        log, fell = walker.walk()
        self.assertIsNone(fell)
        for side in SIDES:
            cells = readings(log, side)[2].sum(1)
            load = column(log, f"{side}_load")
            self.assertLess(cells.max(), 6000)
            # MuJoCo's sensors miss contacts at the rim of the foot, so they read a bit less. Cheap ones bend, and read less, too.
            on = load > 100
            self.assertGreater(np.corrcoef(cells[on], load[on])[0, 1], 0.7)
            self.assertLess(cells[load == 0].mean(), 60)
        # Both feet together carry the weight, here with the device.
        both = sum(readings(log, side)[2].sum(1) for side in SIDES)[1000:].mean()
        weight = 9.81 * walker.physics()[0].body_mass.sum()
        self.assertLess(abs(both / weight - 1), 0.15)


if __name__ == "__main__":
    unittest.main()
