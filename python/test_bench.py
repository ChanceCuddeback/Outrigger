"""The simulated sensors and the estimate of the reactive controller against MuJoCo itself. Run: python -m unittest test_bench, with MYOASSIST set."""

import unittest

import mujoco
import numpy as np

from bench.exos import fitting, put_on
from bench.record import WALKERS
from bench.walker import BEFORE, SIDES, Device, Walker, column, readings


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


class Imus(unittest.TestCase):
    def test_feels_how_the_speed_really_changes(self):
        # What it feels, without gravity, has to add up to the speed of the foot. The weak shin lets the ankle move fast.
        walker = Walker(5, Device(), numbers=np.loadtxt(WALKERS / "level.txt"), shin=0.1, weak_from=1.0)
        model, data = walker.physics()
        bone, sensor = model.body("calcn_r").id, walker.imus["r"][0]
        felt, speed = [], []

        def look(foot, shank, insole, seconds):
            turn, jacobian = data.xmat[bone].reshape(3, 3), np.zeros((3, model.nv))
            mujoco.mj_jac(model, data, jacobian, None, data.xpos[bone] + turn @ sensor.place, bone)
            felt.append((turn @ sensor.matrix.T @ foot[3:6] - [0, 0, 9.81]) * seconds)
            speed.append(jacobian @ data.qvel)
            return 0.0

        walker.controllers = {"r": look}
        walker.walk()
        felt, speed = np.cumsum(felt, 0), np.array(speed)
        # Over 0.4 s each, about as long as a swing.
        errors = (felt[200:] - felt[:-200]) - (speed[200:] - speed[:-200])
        self.assertLess(np.abs(errors[500:]).max(), 0.3)


class Motors(unittest.TestCase):
    def test_the_ankle_has_the_rotor_and_the_friction_of_the_motor(self):
        numbers, late = np.loadtxt(WALKERS / "level.txt"), {}
        for name, device in (("with", Device()), ("without", Device(rotor=0.0))):
            walker = Walker(0.1, device, numbers=numbers, sensors=False)
            model = walker.physics()[0]
            at = model.joint("ankle_angle_r").dofadr[0]
            walker.controllers = {side: lambda *_: 10.0 for side in SIDES}
            log, _ = walker.walk()
            late[name] = model.dof_armature[at], model.dof_frictionloss[at], column(log, "r_torque")
        (rotor, friction, torque), (none, still, at_once) = late["with"], late["without"]
        self.assertAlmostEqual(rotor - none, 1232.6e-7 * 64)
        self.assertAlmostEqual(friction, 0.75 + 0.088 * torque[-1])
        self.assertEqual(still, 0.75)
        # Both are 4 ms late, and the real one needs some ms more.
        self.assertEqual(abs(torque[:2]).max() + abs(at_once[:2]).max(), 0)
        self.assertEqual(at_once[2], 10)
        self.assertLess(torque[2], 5)
        self.assertAlmostEqual(torque[-1], 10, delta=0.1)


class Muscles(unittest.TestCase):
    def test_weak_and_tired_ones_pull_as_hard_as_they_should(self):
        numbers, most = np.loadtxt(WALKERS / "level.txt"), {}
        ways = {"strong": {}, "weak": {"strength": 0.6}, "tired": {"tired": 0.4}, "shin": {"strength": 0.6, "shin": 0.5}}
        for name, how in ways.items():
            walker = Walker(1, Device(), numbers=numbers, sensors=False, weak_from=0.0, **how)
            model, data = walker.physics()
            walker.walk()
            # All muscles get asked for everything, in the same pose and without moving. What they do without being active does not count.
            pulls = []
            for asked in (0.0, 1.0):
                data.qpos[:], data.qvel[:], data.act[:] = model.qpos0, 0, asked
                if walker.fatigue:
                    data.act[:] = walker.fatigue.allow(data.act)
                mujoco.mj_forward(model, data)
                pulls.append(data.actuator_force[: len(walker.names)].copy())
            most[name] = pulls[1] - pulls[0]
        shins = np.isin(walker.names, ["tibant_r", "edl_r"])
        np.testing.assert_allclose(most["weak"] / most["strong"], 0.6, rtol=1e-6)
        np.testing.assert_allclose(most["tired"] / most["strong"], 0.6, atol=0.01)
        np.testing.assert_allclose(most["shin"] / most["strong"], np.where(shins, 0.3, 0.6), rtol=1e-6)

    def test_tired_ones_never_do_more_than_what_is_left(self):
        walker = Walker(3, Device(), numbers=np.loadtxt(WALKERS / "level.txt"), sensors=False, weak_from=0.0, tired=0.5)
        data, highest = walker.physics()[1], []
        walker.controllers = {"r": lambda *_: highest.append(data.act.max()) or 0.0}
        walker.walk()
        # The first moments still have the activity from before.
        self.assertLess(max(highest[100:]), 0.51)
        self.assertGreater(max(highest[100:]), 0.45)


class Reactive(unittest.TestCase):
    def test_knows_the_torque_of_the_muscles(self):
        # The motors stay off, so the calf has to hold everything. Nothing of the controller was fitted to this walker's torque.
        numbers = np.loadtxt(WALKERS / "used_off.txt")
        walker = Walker(10, BEFORE, numbers=numbers)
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
