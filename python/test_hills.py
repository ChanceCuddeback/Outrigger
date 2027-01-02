"""The device on the walker of MyoSuite, against MuJoCo itself. Run: python -m unittest test_hills. It needs MyoSuite, and no trained walker."""

import unittest

import gymnasium
import mujoco
import numpy as np

from course.person import SIDES
from hills.walker import AXES, GROUNDS, NOTHING, Device, Walker, column


def twitching(seed=0):
    """Moves all muscles by chance. That is no walking, but the body moves fast for some tenths of a second."""
    random = np.random.default_rng(seed)
    return lambda obs: random.uniform(0, 0.5, 80).astype(np.float32)


def steps(walker, count):
    for _ in range(count):
        walker.env.step(walker.policy(None))
    return np.array(walker.log)


class Person(unittest.TestCase):
    def test_without_a_device_it_moves_like_that_of_myosuite(self):
        for ground in ("hills", "rough", "stairs"):
            walker, policy = Walker(twitching(), ground, NOTHING, seed=3), twitching()
            # Reading the sensors must not change anything either.
            walker.controllers = {side: lambda *senses: 0.0 for side in SIDES}
            steps(walker, 40)
            env = gymnasium.make(GROUNDS[ground]).unwrapped
            env.reset(seed=3)
            for _ in range(40):
                env.step(policy(None))
            np.testing.assert_array_equal(walker.data.qpos, env.data.qpos)
            self.assertGreater(np.abs(env.data.qvel).max(), 1)

    def test_the_device_has_its_weight_in_the_right_place(self):
        bare, worn = Walker(None, "hills"), Walker(None, "hills", Device())
        self.assertAlmostEqual(worn.model.body_mass.sum() - bare.model.body_mass.sum(), 3.0)
        # Plate and rotor turn with the foot. The plate is a point 6 cm in front of the ankle and as far below it as the sole.
        plate = 0.5 * (0.06**2 + bare.sole**2)
        self.assertAlmostEqual(worn.foot()[3] - bare.foot()[3], plate + 1232.6e-7 * 64, places=6)


class Sensors(unittest.TestCase):
    def test_imus_feel_how_the_speed_really_changes(self):
        for part in (0, 1):
            walker = Walker(twitching(), "hills", Device())
            walker.offsets[:] = 0
            felt, speed = [], []

            def look(foot, shank, cells, encoder, seconds):
                model, data, body = walker.model, walker.data, walker.bones["l"][part]
                turn, jacobian = data.xmat[body].reshape(3, 3), np.zeros((3, model.nv))
                # The left device: the outside is to the left. In m, from `crates/ankle`, with 82 mm from the middle of the ankle to that of the actuator.
                place = [[0.06, 0.082 - 0.022, -0.06], [0.0, 0.082 - 0.032, 0.19]][part]
                mujoco.mj_jac(model, data, jacobian, None, data.joint("ankle_angle_l").xanchor + turn @ AXES @ place, body)
                felt.append((turn @ AXES @ (foot, shank)[part][3:] - [0, 0, 9.81]) * seconds)
                speed.append(jacobian @ data.qvel)
                return 0.0

            walker.controllers = {"l": look, "r": lambda *senses: 0.0}
            steps(walker, 30)
            felt, speed = np.cumsum(felt, 0), np.array(speed)
            self.assertGreater(np.ptp(speed, 0).max(), 1.0)
            self.assertLess(np.abs((felt[20:] - felt[20]) - (speed[20:] - speed[20])).max(), 0.1)

    def test_the_lidar_sees_the_ground_where_it_is(self):
        for ground in ("hills", "stairs"):
            walker = Walker(None, ground)
            model, data = walker.model, walker.data
            # With the feet over the slope or the stairs.
            data.qpos[1] -= 2.0
            data.qpos[2] += 0.5
            mujoco.mj_forward(model, data)
            for side, other in ("rl", "lr"):
                far, points = walker.cast(model, data, side)
                shank = data.body(f"tibia_{side}")
                forward, up = shank.xmat.reshape(3, 3)[:, 0], shank.xmat.reshape(3, 3)[:, 1]
                out = np.cross(forward, up) * (1 if side == "r" else -1)
                # Away from the other leg.
                self.assertGreater(out @ (shank.xpos - data.body(f"tibia_{other}").xpos), 0)
                places = data.joint(f"ankle_angle_{side}").xanchor + points @ np.stack([forward, out, up])
                off = np.array([z - walker.height(x, y) for x, y, z in places[far > 0]])
                # All but those that hit the own foot or the other leg.
                self.assertGreater(len(off), 100)
                self.assertGreater(np.mean(np.abs(off) < 1e-3), 0.8)


class Motors(unittest.TestCase):
    def test_push_the_toes_down_and_come_late(self):
        walkers = {}
        for torque in (0.0, 10.0):
            walker = walkers[torque] = Walker(twitching(), "hills", Device(rotor=False, drag=0.0))
            walker.data.qpos[2] += 1.0  # in the air
            walker.controllers = {side: lambda *senses, torque=torque: torque for side in SIDES}
            walker.data.time = 1.0  # when it pushes in full
            walker._physics(4)
        # 4 ms late, so until now nothing is different.
        off, on = walkers[0.0], walkers[10.0]
        np.testing.assert_array_equal(off.data.qpos, on.data.qpos)
        push, model = np.zeros(off.model.nv), off.model
        push[[off.at[side] for side in SIDES]] = -10.0
        # By Newton: what 1 ms of that torque changes, with the damping of the joints, which MuJoCo takes from the end of the step. This leaves out that the
        # kneecap is tied to the knee, which changes it by 6 %.
        inertia = np.zeros((model.nv, model.nv))
        mujoco.mj_fullM(model, off.data, inertia)
        expected = np.linalg.solve(inertia + 0.001 * np.diag(model.dof_damping), 0.001 * push)
        off._physics(1), on._physics(1)
        changed = on.data.qvel - off.data.qvel
        for side in SIDES:
            self.assertLess(expected[off.at[side]], -0.05)
            self.assertAlmostEqual(changed[off.at[side]] / expected[off.at[side]], 1, delta=0.1)


class Waking(unittest.TestCase):
    def test_the_devices_trust_themselves_when_the_walk_begins(self):
        for ground in ("hills", "rough"):
            walker = Walker(twitching(), ground, Device())
            walker.wear()
            log = steps(walker, 2)
            for side in SIDES:
                self.assertGreater(column(log, f"{side}_trust")[0], 0.8)
                self.assertEqual(column(log, f"{side}_torque")[0], 0)
        # The right foot is 36 cm up then, with the toes straight down, and the left one is near the floor.
        walker = Walker(twitching(), "level", Device())
        walker.wear()
        log = steps(walker, 1)
        for side in SIDES:
            self.assertAlmostEqual(column(log, f"{side}_seen")[0], column(log, f"{side}_gap")[0], delta={"r": 0.05, "l": 0.03}[side])


if __name__ == "__main__":
    unittest.main()
