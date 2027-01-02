"""Tests of the walks over slopes, stairs and logs, and of the reactive controller on them. They need MuJoCo, but not MyoAssist."""

import unittest

import mujoco
import numpy as np

from checks.draws import RANGES, Draw, nominal, put_on, with_lidar
from course import drop, terrain
from course.exos import CLEARANCE, LOOK, NEED, SHARE, reactive, rolling_for, smooth_for
from course.fit import check
from course.insole import Sheet
from course.lidar import Eye, Lidar
from course.people import PEOPLE, fit, run
from course.person import GRAVITY, SIDES, Exo
from course.walk import STAND, Run, column


class Walks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.known = fit(0)
        cls.walk = run("logs", 0)
        cls.walk.controllers, cls.devices = reactive(cls.walk, cls.known)
        cls.log, cls.fell = cls.walk.go()

    def test_a_person_steps_over_logs(self):
        self.assertIsNone(self.fell)
        self.assertEqual(column(self.log, "hits").sum(), 0)
        self.assertGreater(column(self.log, "x")[-1], 4)

    def test_the_feet_carry_the_person(self):
        # Newton: over the whole walk, from rest to rest, the floor carries the weight.
        loads = sum(column(self.log, f"{side}_load") for side in SIDES)
        self.assertAlmostEqual(loads.mean() / (self.walk.weight * GRAVITY), 1, delta=0.03)

    def test_the_imus_feel_how_the_speed_really_changes(self):
        # What an IMU feels, without gravity, has to add up to the speed of its place.
        walk = run("level", 0)
        model, data = walk.model, walk.data
        for part in ("foot", "shank"):
            site, felt, speed = model.site(f"{part}_r").id, [], []

            def look(foot, shank, insole, encoder, seconds):
                axes, jacobian = data.site_xmat[site].reshape(3, 3), np.zeros((3, model.nv))
                mujoco.mj_jacSite(model, data, jacobian, None, site)
                felt.append((axes @ {"foot": foot, "shank": shank}[part][3:] - [0, 0, GRAVITY]) * seconds)
                speed.append(jacobian @ data.qvel)
                return 0.0

            walk.controllers = {"r": look}
            walk.go(STAND + 4)
            felt, speed = np.cumsum(felt, 0), np.array(speed)
            # Over 0.4 s each, about as long as a swing.
            errors = (felt[200:] - felt[:-200]) - (speed[200:] - speed[:-200])
            self.assertLess(np.abs(errors).max(), 0.1, part)

    def test_the_motor_gives_its_share(self):
        late = column(self.log, "time") > STAND + 1
        for side in SIDES:
            needs = np.maximum(column(self.log, f"{side}_calf") + column(self.log, f"{side}_cuff"), 0)[late]
            motor = column(self.log, f"{side}_motor")[late]
            self.assertAlmostEqual(motor @ needs / (needs @ needs), SHARE, delta=0.03)
            self.assertTrue(self.devices[side].sure)

    def test_imus_and_encoder_are_enough(self):
        walk = run("stairs up", 0)
        walk.controllers, devices = rolling_for(walk, self.known)
        log, fell = walk.go()
        self.assertIsNone(fell)
        late = column(log, "time") > STAND + 1
        for side in SIDES:
            needs = np.maximum(column(log, f"{side}_calf") + column(log, f"{side}_cuff"), 0)[late]
            motor = column(log, f"{side}_motor")[late]
            # The same shape as the torque of the ankle.
            self.assertGreater(motor @ needs / np.sqrt((motor @ motor) * (needs @ needs)), 0.9)
            self.assertTrue(devices[side].sure)
            # It began with a ball that was 20 % too far back.
            self.assertAlmostEqual(devices[side].ball, walk.body.ball, delta=0.015)

    def test_a_distance_sensor_keeps_the_motor_off_in_the_air(self):
        # Here the person stops and holds one foot in the air. An IMU alone takes it for one that stands.
        invented = {}
        for sees in (False, True):
            walk = run("stop and go", 0)
            walk.controllers, devices = rolling_for(walk, self.known, sees=sees)
            contacts, step = [], walk.controllers["r"]
            walk.controllers["r"] = lambda *senses: (step(*senses), contacts.append(devices["r"].contact != "air"))[0]
            log, fell = walk.go()
            self.assertIsNone(fell)
            air = (column(log, "r_load") <= 0) & (column(log, "time") > STAND + 1)
            invented[sees] = np.mean(np.array(contacts)[air])
        self.assertLess(invented[True], 0.6 * invented[False])

    def test_the_controller_without_states_follows_the_ankle_and_never_jumps(self):
        for course in ("level", "stairs up"):
            walk = run(course, 0)
            walk.controllers, _ = smooth_for(walk, self.known)
            log, fell = walk.go()
            self.assertIsNone(fell)
            walks = column(log, "time") > STAND + 1
            for side in "rl":
                motor, needs = column(log, f"{side}_motor")[walks], np.maximum(column(log, f"{side}_calf") + column(log, f"{side}_cuff"), 0)[walks]
                self.assertGreater(motor @ needs / np.sqrt((motor @ motor) * (needs @ needs)), 0.85)
                # In 10 ms, by no more than 5 N·m.
                self.assertLess(np.abs(motor[5:] - motor[:-5]).max(), 5)

    def test_a_person_with_drop_foot_climbs_stairs_with_the_lift(self):
        found = {}
        for lifts in (False, True):
            _, log, fell = drop.walk("stairs up", 0, True, True, lifts, self.known)
            found[lifts] = fell, log
        # Without it, the toes catch on a stair.
        self.assertIsNotNone(found[False][0])
        self.assertIsNone(found[True][0])
        log = found[True][1]
        # It only ever lifts while there is little load on the foot.
        self.assertGreater(-column(log, "r_motor").min(), 2)
        carries = column(log, "r_load") > 0.5 * self.walk.weight * GRAVITY
        self.assertLess(np.percentile(-column(log, "r_motor")[carries], 99), 2)

    def test_the_lift_leaves_the_push_off_of_a_healthy_person_alone(self):
        push = {}
        for lifts in (False, True):
            _, log, fell = drop.walk("level", 0, False, True, lifts, self.known)
            self.assertIsNone(fell)
            push[lifts] = np.percentile(column(log, "r_motor"), 99)
        self.assertAlmostEqual(push[True] / push[False], 1, delta=0.05)

    def test_a_distance_sensor_that_has_moved_finds_the_floor_again(self):
        for moved in (0.01, -0.01):
            walk = run("stairs up", 0)
            walk.controllers, devices = smooth_for(
                walk, self.known, harm=lambda side, time, foot, shank, encoder, far: (foot, shank, encoder, far and max(far + moved * (time > 2.5), 0.001))
            )
            log, fell = walk.go()
            self.assertIsNone(fell)
            for side in "rl":
                self.assertAlmostEqual(devices[side].shift, moved, delta=0.004)

    def test_a_long_walk_keeps_its_trust(self):
        # The short courses end before an average over many steps can go wrong.
        walk = Run(terrain.level(np.random.default_rng(700), 50), PEOPLE[0], seed=0)
        walk.controllers, devices = smooth_for(walk, self.known)
        least, inner = [1.0], walk.controllers["r"]

        def step(*senses):
            torque = inner(*senses)
            least[0] = min(least[0], devices["r"].trust) if len(walk.poses) > 2500 else 1.0
            return torque

        walk.controllers["r"] = step
        _, fell = walk.go(40)
        self.assertIsNone(fell)
        self.assertGreater(least[0], 0.95)

    def test_toes_that_came_too_low_go_higher_on_the_next_stairs(self):
        # Drop foot, with a foot that is heavier than the board believes, a loose cuff and more friction, each half way to its limit.
        errors = tuple({"foot": -0.5, "slack": 0.5, "drag": 0.5}.get(name, 0.0) for name in RANGES)
        # One walk says little, because a stair can always be hit by bad luck.
        falls = {True: 0, False: 0}
        for seed in range(95000, 95004):
            for clearance in (None, CLEARANCE):
                walk, devices = put_on(Draw("stairs up", 0, True, errors, seed), self.known, clearance=clearance)
                falls[clearance is None] += walk.go()[1] is not None
        self.assertEqual(falls[True], 4)
        self.assertLessEqual(falls[False], 1)
        self.assertGreater(devices["r"].raised, 0.02)

    def test_the_lift_leaves_a_healthy_shin_alone(self):
        needed = {}
        for weak in (False, True):
            walk, devices = put_on(nominal("level", 0, weak), self.known, need=NEED)
            _, fell = walk.go()
            self.assertIsNone(fell)
            needed[weak] = devices["r"].needed
        self.assertLess(needed[False], 0.1)
        self.assertGreater(needed[True], 0.9)

    def test_toes_that_reach_for_the_next_stair_get_no_lift_but_hanging_ones_do(self):
        needed = {}
        for weak in (False, True):
            walk, devices = put_on(nominal("stairs down", 0, weak), self.known, need=NEED)
            _, fell = walk.go()
            self.assertIsNone(fell)
            needed[weak] = devices["r"].needed
        self.assertLess(needed[False], 0.1)
        self.assertGreater(needed[True], 0.9)

    def test_a_lidar_sees_the_first_stair_in_time(self):
        # All of the three worst errors at their limits. Without a view ahead, the toes catch on the first stair.
        errors = tuple({"foot": -1.0, "slack": 1.0, "drag": 1.0}.get(name, 0.0) for name in RANGES)
        falls = {}
        for look in (None, LOOK):
            walk, _ = put_on(Draw("stairs up", 0, True, errors, 95000), self.known, clearance=CLEARANCE, look=look, lidar=Lidar() if look else None)
            falls[look is None] = walk.go()[1]
        self.assertLess(falls[True], 7)
        self.assertIsNone(falls[False])

    def test_a_lidar_sees_no_steps_on_level_ground(self):
        walk, devices = put_on(nominal("level", 0), self.known, clearance=CLEARANCE, look=LOOK, lidar=Lidar())
        rises, inner = [], walk.controllers["r"]
        walk.controllers["r"] = lambda *senses: (inner(*senses), rises.append(devices["r"].rise))[0]
        walk.go()
        self.assertLess(max(rises[1000:]), LOOK[1])

    def test_the_lidar_hits_what_is_there(self):
        # On paper: from a height of h, a ray that points down by an angle meets the floor after h / sin(angle).
        walk = run("level", 0)
        eye = Eye(walk, "r", Lidar(noise=0.0, error=0.0, misses=0.0))
        body = walk.data.body(eye.part)
        height = (body.xpos + body.xmat.reshape(3, 3) @ eye.place)[2]
        far, _ = eye.cast(walk.data)
        down = -(eye.ways @ body.xmat.reshape(3, 3).T)[:, 2]
        seen = (far > 0) & (down > 0.4)
        self.assertGreater(seen.sum(), 50)
        np.testing.assert_allclose(far[seen], height / down[seen], atol=1e-6)

    def test_with_the_lidar_alone_it_pushes_like_with_a_distance_sensor(self):
        # Going down stairs is the hardest: the floor below the foot was in view only for a moment.
        for course, least in (("level", 0.9), ("stairs up", 0.9), ("stairs down", 0.8)):
            walk, devices = put_on(nominal(course, 0), self.known, **with_lidar(False))
            log, fell = walk.go()
            self.assertIsNone(fell)
            walks = column(log, "time") > STAND + 1
            motor = np.maximum(column(log, "r_motor")[walks], 0)
            ankle = np.maximum(column(log, "r_calf") + column(log, "r_cuff"), 0)[walks]
            self.assertGreater(motor @ ankle / np.sqrt((motor @ motor) * (ankle @ ankle)), least)
            self.assertGreater(devices["r"].trust, 0.9)

    def test_with_the_lidar_alone_a_weak_shin_gets_up_the_stairs(self):
        # Foot, slack and friction at their limits. With a push only, this person falls on the first stair.
        errors = tuple({"foot": -1.0, "slack": 1.0, "drag": 1.0}.get(name, 0.0) for name in RANGES)
        draw = Draw("stairs up", 0, True, errors, 95000)
        walk, _ = put_on(draw, self.known, **with_lidar(True))
        log, fell = walk.go()
        self.assertIsNone(fell)
        # It pushes the toes down and lifts them.
        walks = column(log, "time") > STAND + 1
        self.assertGreater(column(log, "r_motor")[walks].max(), 5)
        self.assertLess(column(log, "r_motor")[walks].min(), -5)
        self.assertIsNotNone(put_on(draw, self.known, lifts=False)[0].go()[1])

    def test_the_motor_is_the_one_of_the_library(self):
        walk, holds = run("level", 0), []
        model, wanted = walk.model, {"r": 8.0, "l": 0.0}

        def steady(side):
            def torque(*_):
                holds.append((side, float(model.dof_frictionloss[walk.frame["rl".index(side)]])))
                return wanted[side]

            return torque

        walk.controllers = {side: steady(side) for side in "rl"}
        log, _ = walk.go(1.5)
        motor = column(log, "r_motor")
        # The delay of 4 ms, and then the current needs some ms more.
        self.assertEqual(abs(motor[:2]).max(), 0)
        self.assertLess(motor[2], 4)
        self.assertAlmostEqual(motor[100:].mean(), 8, delta=0.05)
        # With a load, the gears hold harder.
        self.assertAlmostEqual(max(hold for side, hold in holds if side == "r"), 0.75 + 0.088 * 8, delta=0.02)
        self.assertAlmostEqual(max(hold for side, hold in holds if side == "l"), 0.75, delta=0.01)
        self.assertAlmostEqual(model.dof_armature[walk.frame[0]], walk.motors["r"].inertia, delta=1e-4)
        self.assertGreater(walk.motors["r"].winding, walk.motors["l"].winding + 0.5)

    def test_a_hot_motor_pushes_less_but_not_for_somebody_who_depends_on_it(self):
        seen = {}
        for name, weak, hot in (("cool", False, None), ("healthy", False, (105.0, 92.0)), ("drop foot", True, (105.0, 92.0))):
            walk, devices = put_on(nominal("stairs up", 0, weak), self.known, **with_lidar(weak))
            walk.exo.air, walk.exo.hot = 40.0, hot
            log, fell = walk.go()
            self.assertIsNone(fell)
            seen[name] = devices["r"].shares, column(log, "r_motor")[column(log, "time") > STAND + 2].max()
            # It knows how warm the winding is.
            self.assertAlmostEqual(devices["r"].temperatures[0], walk.motors["r"].winding, delta=6)
        self.assertEqual(seen["cool"][0], [1.0, 1.0])
        self.assertLess(seen["healthy"][0][0], 0.6)
        self.assertLess(seen["healthy"][1], seen["cool"][1] - 1)
        # The housing is too warm, but the winding can still bear it.
        self.assertGreater(seen["drop foot"][0][0], seen["healthy"][0][0] + 0.2)
        self.assertEqual(seen["drop foot"][0][1], 1.0)

    def test_an_insole_knows_the_torque_better_than_the_geometry(self):
        def walk(ground, insole=None, scales=None):
            walk, devices = put_on(nominal(ground, 0), self.known, insole=insole, scales=scales, **with_lidar(False))
            said, step = [], walk.controllers["r"]

            def watched(*senses):
                torque = step(*senses)
                said.append(devices["r"].needs or 0.0)
                return torque

            walk.controllers["r"] = watched
            log, fell = walk.go()
            self.assertIsNone(fell)
            walks = column(log, "time") > STAND + 1
            off = np.array(said)[: len(log)] - column(log, "r_calf") - column(log, "r_cuff")
            return walk, np.sqrt(np.mean(off[walks] ** 2)) / walk.weight

        def insole():
            return [Sheet(number, PEOPLE[0].heel) for number in (0, 1)]

        learned, _ = walk("level", insole())
        scales = {side: learned.calves[side].scales for side in "rl"}
        _, without = walk("stairs up")
        _, felt = walk("stairs up", insole(), scales)
        self.assertGreater(without, 0.22)
        self.assertLess(felt, 0.16)

    def test_it_lets_go_when_the_insole_breaks(self):
        walk = run("logs", 0)

        def harm(side, time, foot, shank, cells, encoder):
            return foot, shank, [float("nan")] * len(cells) if side == "r" and time > 5 else cells, encoder

        walk.controllers, _ = reactive(walk, self.known, harm=harm)
        log, fell = walk.go(7)
        self.assertIsNone(fell)
        time = column(log, "time")
        self.assertGreater(column(log, "r_motor")[time < 5].max(), 5)
        self.assertLess(abs(column(log, "r_motor")[time > 5.1]).max(), 1e-6)


class Sits(unittest.TestCase):
    def test_finds_the_slack_of_the_cuff(self):
        for slack, stiffness, drag in ((1.5, 300, 0.75), (4, 120, 0.3)):
            found = check(Exo(slack=np.radians(slack), stiffness=stiffness, drag=drag))
            self.assertAlmostEqual(np.degrees(found[0]), 2 * slack, delta=0.4)
            self.assertAlmostEqual(found[1] / stiffness, 1, delta=0.1)
            self.assertAlmostEqual(found[2], drag, delta=0.2)


if __name__ == "__main__":
    unittest.main()
