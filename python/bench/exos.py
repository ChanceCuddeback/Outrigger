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
    return [share, *walker.foot(), neutral, returns, most]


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
    model, data = walker.physics()
    still = mujoco.MjData(model)
    still.qpos[:] = model.qpos0
    mujoco.mj_forward(model, still)
    eyes = {side: Eye(number) for number, side in enumerate(SIDES)}

    def watching(side, inner):
        def step(*senses):
            torque = inner(*senses)
            stands = eyes[side].count < STANDS
            now = still if stands else data
            axes = now.body(f"tibia_{side}").xmat.reshape(3, 3)
            height = SOLE[3] if stands else now.joint(f"ankle_angle_{side}").xanchor[2]
            eyes[side].look(walker.devices[side], height, axes[2, 0], axes[2, 1])
            return torque

        return step

    return {side: watching(side, both[side]) for side in SIDES}


def start_standing(walker, both):
    """The person stands still for 2 s first, so that the devices know where 0 is. Then the simulation begins in the middle of a step."""
    still = {side: walker.standing(side) for side in SIDES}
    walker.distances.update(dict.fromkeys(SIDES, 0.05))
    for _ in range(STANDS):
        for side in SIDES:
            both[side](*still[side], 0.002)
    first = dict.fromkeys(SIDES, True)

    def step(side, foot, shank, insole, seconds):
        # The jump from standing to walking is a gap in time.
        seconds, first[side] = (0.2 if first[side] else seconds), False
        return both[side](foot, shank, insole, walker.encoders[side], seconds)

    walker.controllers = {side: lambda *readings, side=side: step(side, *readings) for side in SIDES}


def put_on(walker, fits, kind, amount):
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
        sight = [place[0] - ANKLE, place[1] - LIFT, course.LOOK[4]]
        lift = lift_for(walker, neutral=course.NEUTRAL_WITH_LIDAR)
        both, walker.devices = course.smooth(settings, [heel, ball, height], hinges, walker.distances, lift=lift, need=need, look=course.LOOK, sight=sight)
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
