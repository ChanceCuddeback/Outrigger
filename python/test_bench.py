"""The simulated insole and the estimate of the reactive controller against MuJoCo's own force sensors. Run: python -m unittest test_bench, with MYOASSIST set."""

import unittest

import numpy as np

from bench.exos import fitting, put_on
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


class Reactive(unittest.TestCase):
    def test_knows_the_torque_of_the_muscles(self):
        # The motors stay off, so the calf has to hold everything. Nothing of the controller was fitted to this walker's torque.
        numbers = np.loadtxt(WALKERS / "used_off.txt")
        walker = Walker(10, Device(), numbers=numbers)
        put_on(walker, fitting(np.loadtxt(WALKERS / "level.txt"), Device()), "reactive", 0.15)
        found, sure = {side: [] for side in SIDES}, []

        def watch(side, step):
            def watched(*senses):
                step(*senses)
                found[side].append(walker.devices[side].needs)
                sure.append(walker.devices[side].sure)
                return 0.0

            return watched

        walker.controllers = {side: watch(side, step) for side, step in walker.controllers.items()}
        log, fell = walker.walk()
        self.assertIsNone(fell)
        late = column(log, "time") > 2
        for side in SIDES:
            needs, calf = np.array(found[side], float)[late], -column(log, f"{side}_own")[late]
            self.assertGreater(np.corrcoef(needs, calf)[0, 1], 0.95)
            self.assertAlmostEqual(needs @ calf / (calf @ calf), 1, delta=0.2)
        self.assertTrue(all(sure[2000:]))


if __name__ == "__main__":
    unittest.main()
