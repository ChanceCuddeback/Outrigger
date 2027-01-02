"""The controllers on trial, on both legs.

`reactive` and `pjmc` are the same as in `course`, with the same limits and the same correction. That one was learned on other people there, and
nothing about them was fitted to this walker.
"""

import pathlib
import types

import mujoco
import numpy as np
import outrigger_python as outrigger

from bench.walker import ANKLE, PLACES, SIDES, SOLE, Walker, readings
from course import exos as course
from course.insole import calves
from course.learn import FILE
from course.lidar import MOUNTS, Lidar, ways

# Of the CubeMars AK80-8: 25 N·m at most, 10 N·m forever. The time to warm up is a guess, and so is the rate.
LIMITS = [25.0, 10.0, 20.0, 500.0]
KG = 78.0  # the simulated person
HEIGHT = 1.75  # m. A guess from the length of its legs
LIFT = 0.042  # m that the ankle is above the origin of the heel bone
STANDS = 1000  # moments of 2 ms that the person stands at first
HERE = pathlib.Path(__file__).parent
SHAPING = HERE / "shaping.txt"
INSOLE = HERE / "insole.txt"


def controller(kind, amount):
    """`amount` is N·m at the peak for a timed push, N·m/kg for PJMC, and a share of the ankle's own torque for the others."""
    if amount == 0:
        return "rest", []
    if kind == "timed":
        return "profile", [amount, 0.5, 0.85, 0.95]
    if kind == "shaping":
        return "shaping", [amount * KG, *np.loadtxt(SHAPING).ravel()]
    if kind == "insole":
        numbers = [float(number) for number in INSOLE.read_text(encoding="utf8").split()]
        return "amplified", [amount * KG, *numbers]
    raise ValueError(f"no controller {kind}")


def lift_for(walker, share=1.0, neutral=0.087, returns=0.15, most=12.0):
    """What holds up the toes, for the foot of this walker."""
    kg, ahead, above, turns = walker.foot()
    # Whoever turns the foot turns the rotor, too.
    return [share, kg, ahead, above, turns + walker.device.rotor, neutral, returns, most]


class Eye:
    """The small lidar of `course` on the shank of this walker. It only sees the floor, which is flat here, and not the own legs."""

    def __init__(self, seed, lidar=None):
        self.lidar, self.random = lidar or Lidar(), np.random.default_rng(9000 + seed)
        self.gain = 1 + self.random.uniform(-1, 1) * self.lidar.error
        self.place, self.ways = np.array(MOUNTS[self.lidar.mount][1:]), ways(self.lidar)
        self.waiting, self.count = [], 0

    def look(self, device, height, forward, up):
        """One moment. `height` is that of the ankle in m. `forward` and `up` say how much those axes of the shank point up in the room."""
        lidar, late = self.lidar, round(self.lidar.delay / 0.002)
        if self.count % round(lidar.every / 0.002) == 0:
            above, down = height + self.place @ [forward, up], -(self.ways[:, [0, 2]] @ [forward, up])
            far = above / np.maximum(down, 1e-6)
            good = (far > lidar.least) & (far < lidar.most) & (self.random.random(len(far)) > lidar.misses)
            far = self.gain * far[good] + self.random.normal(0, lidar.noise, good.sum())
            self.waiting.append((self.count + late, self.place + far[:, None] * self.ways[good][:, [0, 2]]))
        if self.waiting and self.waiting[0][0] <= self.count:
            device.see(self.waiting.pop(0)[1].tolist(), late)
        self.count += 1


def wear(walker, both):
    """Puts a lidar on each shank. Before `start_standing`."""
    eyes = {side: Eye(number) for number, side in enumerate(SIDES)}

    def watching(side, inner):
        def step(*senses):
            torque = inner(*senses)
            data = walker.shown
            axes = data.body(f"tibia_{side}").xmat.reshape(3, 3)
            eyes[side].look(walker.devices[side], data.joint(f"ankle_angle_{side}").xanchor[2], axes[2, 0], axes[2, 1])
            return torque

        return step

    return {side: watching(side, both[side]) for side in SIDES}


def way_in(model, start, first, speed, seconds):
    """The pose in which the simulation begins, reached smoothly from standing: angles, speeds and accelerations for each step of 2 ms."""
    for t in np.arange(0.002, seconds + 0.001, 0.002):
        s, a, b = t / seconds, first - start, speed * seconds
        # The one curve of fifth order that begins at rest and ends with this speed, without a push at both ends.
        c3, c4, c5 = 10 * a - 4 * b, -15 * a + 7 * b, 6 * a - 3 * b
        yield (
            start + c3 * s**3 + c4 * s**4 + c5 * s**5,
            (3 * c3 * s**2 + 4 * c4 * s**3 + 5 * c5 * s**4) / seconds,
            (6 * c3 * s + 12 * c4 * s**2 + 20 * c5 * s**3) / seconds**2,
        )


def softly(time):
    """How much of the torque reaches the motor in the first 1.7 s, from 0 to 1. The walkers in `walkers` were found with a push that begins like the trust
    of `Smooth` after somebody has stood. A full push in the first step throws them.
    """
    left = np.clip((1.0 - np.exp(-time / 4.0)) / 0.35, 0.0, 1.0)
    return float(left * left * (3.0 - 2.0 * left))


def start_standing(walker, both):
    """The person stands still for 2 s first, so that the devices know where 0 is. MyoAssist begins in the middle of a step. So the sensors then see one
    second in which the body moves smoothly from standing into that pose. The simulation itself only begins after that, as always.
    """
    model, data = walker.physics()
    shown = mujoco.MjData(model)
    shown.qpos[:] = model.qpos0
    mujoco.mj_forward(model, shown)
    # So that the feet stand on the floor.
    up = model.joint("pelvis_ty").qposadr[0]
    shown.qpos[up] += SOLE[3] - shown.joint("ankle_angle_r").xanchor[2]
    mujoco.mj_forward(model, shown)
    walker.shown = shown
    still = {side: walker.standing(side) for side in SIDES}
    walker.distances.update(dict.fromkeys(SIDES, 0.05))
    for _ in range(STANDS):
        for side in SIDES:
            both[side](*still[side], 0.002)

    def begin():
        random, start = np.random.default_rng(1), shown.qpos.copy()
        # It walks in from behind.
        start[model.joint("pelvis_tx").qposadr[0]] = data.qpos[model.joint("pelvis_tx").qposadr[0]] - 0.6
        for angles, speeds, changes in way_in(model, start, data.qpos.copy(), data.qvel.copy(), 1.0):
            shown.qpos[:], shown.qvel[:] = angles, speeds
            mujoco.mj_fwdPosition(model, shown)
            mujoco.mj_fwdVelocity(model, shown)
            shown.qacc[:] = changes
            mujoco.mj_rnePostConstraint(model, shown)
            for side in SIDES:
                imus = [imu.read(model, shown, model.body(f"{bone}_{side}").id, random) for imu, bone in zip(walker.imus[side], ("calcn", "tibia"))]
                walker.distances[side] = walker.sees(shown, side)
                both[side](*imus, still[side][2], float(shown.joint(f"ankle_angle_{side}").qpos[0]), 0.002)
        walker.shown = data

    def step(side, foot, shank, insole, seconds):
        if walker.shown is shown:
            begin()
        return softly(data.time) * both[side](foot, shank, insole, walker.encoders[side], seconds)

    walker.controllers = {side: lambda *readings, side=side: step(side, *readings) for side in SIDES}


def put_on(walker, fits, kind, amount, insole=None, scales=None):
    """`insole` are two `Sheet`s for the kind "lidar", for the right and the left leg, and `scales` what they found in an earlier walk."""
    if kind == "pjmc" and amount:
        both = course.pjmc(None, fits, amount * KG)
        walker.controllers = {side: lambda f, s, insole, seconds, side=side: both[side](f, s, insole, None, seconds) for side in SIDES}
        return
    if kind in ("reactive", "physics") and amount:
        person = types.SimpleNamespace(body=types.SimpleNamespace(ankle=walker.ankle_height()), weight=walker.weight(), places=PLACES)
        correction = np.loadtxt(FILE) if kind == "reactive" else [0.0] * 8
        both, walker.devices = course.reactive(person, fits, amount, correction)
        start_standing(walker, both)
        return
    if kind in ("rolling", "seeing") and amount:
        place = walker.imus["r"][0].place
        # The ball gets learned, from a wrong start.
        heel, ball, tip, height = SOLE
        sole = [heel, 0.8 * ball, tip - 0.2 * ball, height, place[0] - ANKLE, place[1] - LIFT, ball]
        both, walker.devices = course.rolling([walker.weight(), 0.53 * HEIGHT, amount, course.SNUG], sole, {side: fits[side][0] for side in SIDES}, distances=walker.distances if kind == "seeing" else None)
        start_standing(walker, both)
        return
    if kind == "lidar" and amount:
        heel, ball, _, height = SOLE
        settings, place = [walker.weight(), 0.53 * HEIGHT, amount, course.SNUG], walker.imus["r"][0].place
        hinges, need = {side: fits[side][0] for side in SIDES}, [*course.NEED[:2], float(walker.shin < 1)]
        sight = [place[0] - ANKLE, place[1] - LIFT, Lidar().begins]
        lift = lift_for(walker, neutral=course.NEUTRAL_WITH_LIDAR)
        both, walker.devices = course.smooth(settings, [heel, ball, height], hinges, walker.distances, lift=lift, need=need, look=course.LOOK, sight=sight, places=walker.imu_places())
        for device in walker.devices.values():
            device.spare(course.WEAK_PUSH)
        both = course.cool(both, walker.devices, lambda: getattr(walker, "motors", {}))
        if insole:

            def feel(side):
                # Only from the first step of the simulation on.
                return (walker.insoles[side].pushes, walker.pushed[side]) if walker.shown is walker.physics()[1] else None

            both, walker.calves, walker.felt = calves(both, walker.devices, settings[0], heel, feel, dict(zip(SIDES, insole)), scales)
        start_standing(walker, wear(walker, both))
        return
    if kind in ("smooth", "lifting", "clearing", "needing") and amount:
        heel, ball, _, height = SOLE
        settings = [walker.weight(), 0.53 * HEIGHT, amount, course.SNUG]
        both, walker.devices = course.smooth(settings, [heel, ball, height], {side: fits[side][0] for side in SIDES}, walker.distances, lift=None if kind == "smooth" else lift_for(walker), clearance=course.CLEARANCE if kind in ("clearing", "needing") else None, need=[*course.NEED[:2], float(walker.shin < 1)] if kind == "needing" else None)
        start_standing(walker, both)
        return

    def controller_for(side):
        hinge, scale, _ = fits[side]
        exo = outrigger.Exo(hinge, *controller(kind, amount), LIMITS, (PLACES.tolist(), scale))
        return lambda foot, shank, insole, seconds: exo.step(foot, shank, seconds, insole)

    walker.controllers = {side: controller_for(side) for side in SIDES}


def fitting(numbers, device, seconds=20):
    """Walks on level ground once without help, to find out how the IMUs of both legs sit, and how much the insoles read."""
    log, _ = Walker(seconds, device, numbers=numbers).walk()
    fits = {}
    for side in SIDES:
        fit = outrigger.Fitting()
        for foot, shank, insole in zip(*readings(log, side)):
            fit.add(foot.tolist(), shank.tolist())
            fit.add_insole(insole.tolist(), 0.002)
        # What the toes push in an average step, for PJMC.
        toes = np.mean([part.max() for part in np.array_split(readings(log, side)[2][1000:, -3:].sum(1), 8)])
        fits[side] = fit.hinge(), fit.scale(), toes
        if None in fits[side]:
            raise RuntimeError("the walker did not walk well enough to find out how the sensors sit")
    return fits
