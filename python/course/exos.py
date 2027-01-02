"""The controllers for both ankles, and the fitting that comes before."""

import numpy as np
from outrigger_python import Exo as Timed
from outrigger_python import Fitting, Reactive, Rolling, Smooth

from course.person import BAR_IMU, CELLS, DEVICE, PLATE_IMU, SIDES
from course.walk import DT, PARTS, STAND, Run, column

# N·m, N·m, s, N·m/s: the first two are those of the CubeMars AK80-8. A slower motor comes too late: with 500 N·m/s, the push looks less like
# that of the ankle. How fast it may be on a person is not known yet.
LIMITS = [25.0, 10.0, 20.0, 1500.0]
CUTOFF = 40.0  # Hz, as in the reactive controller
# The temperature estimate in `Smooth` takes care of the heat (see `cool`), so its average is only a second line.
COOLED = [25.0, 18.0, 20.0, 1500.0]
SHARE = 0.15  # of the push, for the older controllers and those without a lidar
WEAK_PUSH = 0.2 / 1.16  # with the lidar, for somebody who needs all of the lift. With more, people with drop foot fall in the other simulators
PUSH = 0.3 / 1.16  # the same with the lidar: 0.3 N·m per kg, where people make up to about 1.16 with their own ankle
SNUG = 1.5  # N·m, twice the friction of the motor


def readings(log, side):
    """The readings of one leg, as a controller gets them: foot, shank, cells and encoder in one row."""
    return np.stack([column(log, f"{side}_{part}") for part in PARTS[: 12 + CELLS + 1]], 1)


def split(row):
    return row[:6].tolist(), row[6:12].tolist(), row[12 : 12 + CELLS].tolist(), float(row[-1])


def fitted(log):
    """How the sensors sit on each leg, from a walk on level ground without help."""
    found, walks = {}, column(log, "time") > STAND
    toes = {}
    for side in SIDES:
        fitting = Fitting()
        for row in readings(log[walks], side):
            foot, shank, cells, _ = split(row)
            fitting.add(foot, shank)
            fitting.add_insole(cells, DT)
        found[side] = (fitting.hinge(), fitting.scale())
        front = readings(log[walks], side)[:, 12 + CELLS - 3 : 12 + CELLS].sum(1)
        toes[side] = np.mean([part.max() for part in np.array_split(front, 5)])
    return {side: (*found[side], toes[side]) for side in SIDES}


def reactive(run, fit, share=SHARE, correction=(0.0,) * 8, wiggle=0.0, snug=SNUG, harm=None):
    """One device for each leg. They tell each other how hard the floor pushes. `harm` may change the readings, to break something."""
    body, devices = run.body, {}
    for side in SIDES:
        hinge, scale, _ = fit[side]
        settings = [run.weight, body.ankle, share, snug, wiggle]
        devices[side] = Reactive(hinge, run.places.tolist(), scale, settings, list(correction), LIMITS)

    def controller(side):
        device, other, count = devices[side], devices[SIDES[1 - SIDES.index(side)]], [0]

        def step(foot, shank, cells, encoder, seconds):
            count[0] += 1
            if harm:
                foot, shank, cells, encoder = harm(side, count[0] * seconds, foot, shank, cells, encoder)
            torque = device.step(foot, shank, cells, encoder, seconds, other.force if other.force is not None else 0.0)
            if count[0] == round(1.6 / seconds):
                device.stand()
            return torque

        return step

    return {side: controller(side) for side in SIDES}, devices


def rolling(settings, sole, hinges, harm=None, distances=None):
    """One device for each leg that only has IMUs and the encoder. They tell each other what touches the floor. See `Rolling`.

    `distances` has the last reading of the distance sensor of each side, if there are any.
    """
    devices = {side: Rolling(hinges[side], settings, sole, LIMITS) for side in SIDES}

    def controller(side):
        device, other, count = devices[side], devices[SIDES[1 - SIDES.index(side)]], [0]

        def step(foot, shank, cells, encoder, seconds):
            count[0] += 1
            if harm:
                foot, shank, cells, encoder = harm(side, count[0] * seconds, foot, shank, cells, encoder)
            torque = device.step(foot, shank, encoder, seconds, other.contact if count[0] > 1 else "flat", distances[side] if distances else None)
            if count[0] == round(1.6 / seconds):
                device.stand()
            return torque

        return step

    return {side: controller(side) for side in SIDES}, devices


def rolling_for(run, fit, share=SHARE, harm=None, sees=False):
    """The same for a person of `course`. The shape of the foot is known here, but where the ball is gets learned from a wrong start."""
    body = run.body
    sole = [body.heel, 0.8 * body.ball, 0.8 * body.ball, body.ankle, PLATE_IMU[0], PLATE_IMU[2], body.ball]
    settings = [run.weight, 0.53 * body.height, share, SNUG]
    return rolling(settings, sole, {side: fit[side][0] for side in SIDES}, harm, run.distances if sees else None)


# The least gap between ball and floor in m, the highest angle of the ankle in rad, and how long it keeps that in s. Chosen on the people that are not
# in the tests, on stairs. With 25 mm, they fell as rarely, and with 40 mm, the foot landed harder.
CLEARANCE = [0.03, 0.5, 5.0]
# The mean angle of the ankle in rad while the leg swings, from which on it takes all of the lift, and none: 12° and 4° down. Healthy people were at 0° or
# more, but for 11° down once on stairs down, and people with drop foot at 20 to 30° down.
# Nobody is thought to need it at first. For somebody with drop foot, take 1 as the last number.
NEED = DEVICE["need"]
# With a lidar on the shank: how much higher the toes go before a step up in rad, from which height on it counts and from which in full in m, how long it
# keeps that in s, and where it begins to look in m in front of the ankle. The 34° were chosen on the people that are not in the tests. With 20°, a
# weak lift did not get the toes over the first stair.
LOOK = DEVICE["look"]


def places_on_device():
    """Where the IMUs of each side are from the axis, along the axes of the device, in m. The right device is the mirror image of the left one."""
    return {side: [[x, out * (-1 if side == "r" else 1), up] for x, out, up in (PLATE_IMU, BAR_IMU)] for side in SIDES}


def smooth(settings, foot, hinges, distances, harm=None, lift=None, clearance=None, need=None, square=0.0, look=None, sight=None, tells=True, places=None):
    """One device without states for each leg. They tell each other how much their foot is on the floor. See `Smooth`.

    `distances` has the last reading of the distance sensor of each side. `harm` may change the readings, and gets the distance as the last one.
    `lift` holds up the toes, `clearance` lifts them higher if they came too low, `need` leaves healthy ones
    alone, and `look` lifts them before a step up that a lidar sees, see `Smooth`.
    `places` says where the IMUs of each side are from the axis of the ankle, to check the encoder with them, see `places_on_device`.
    `square` is what the encoder reads with a right angle at the ankle. With `None`, the pose at 1.6 s counts as that.
    """
    devices = {side: Smooth(hinges[side], settings, foot, COOLED, lift, clearance, need, look, sight, places and places[side]) for side in SIDES}

    def controller(side):
        device, other, count = devices[side], devices[SIDES[1 - SIDES.index(side)]], [0]

        def step(foot, shank, cells, encoder, seconds):
            count[0] += 1
            distance = distances[side]
            if harm:
                foot, shank, encoder, distance = harm(side, count[0] * seconds, foot, shank, encoder, distance)
            device.hear(other.rise if tells else 0.0)
            device.hear_need(other.needed if tells else 0.0)
            torque = device.step(foot, shank, encoder, seconds, other.hold if count[0] > 1 else 1.0, distance)
            if count[0] == round(1.6 / seconds):
                device.stand() if square is None else device.stand_square(square)
            return torque

        return step

    return {side: controller(side) for side in SIDES}, devices


def cool(controllers, devices, motors, seed=0):
    """Lets each device keep its motor cool, see `outrigger::warmth`. It reads the thermistor in the winding once per second, which is off by up to 3 K.

    `motors` gives the motors of both sides, or nothing before the walk has begun.
    """
    random = np.random.default_rng(7000 + seed)
    bias = {side: random.uniform(-2, 2) for side in SIDES}

    def watching(side):
        inner, left = controllers[side], [0.0]
        devices[side].cool()

        def step(*senses):
            left[0] -= senses[-1]
            if left[0] <= 0:
                left[0] = 1.0
                motor = motors().get(side)
                if motor:
                    devices[side].warm(motor.winding + bias[side] + random.uniform(-1, 1))
            return inner(*senses)

        return step

    return {side: watching(side) for side in SIDES}


# How far up the toes are held, in rad from a right angle on. Without a lidar, that has to do for stairs, too: 24°. People still fall going up stairs if the
# lift is as weak as the errors allow. 34° would prevent that, but then the toes slap down on stairs down. With a lidar, 10° do, because it adds more
# before a step up. All were chosen on the people that are not in the tests.
NEUTRAL, NEUTRAL_WITH_LIDAR = 0.42, DEVICE["neutral"]


def lift_for(run, share=1.0, neutral=NEUTRAL, returns=0.15, most=12.0):
    """What holds up the toes of a person of `course`. The weight of the foot is from Winter's tables, and that of the plate is weighed."""
    body, exo = run.body, run.exo
    kg = 0.0145 * body.mass + exo.plate
    ahead, above = 0.03 * body.height, -0.5 * body.ankle
    return [share, kg, ahead, above, 0.006 + kg * (ahead**2 + above**2) + exo.rotor, neutral, returns, most]


def smooth_for(run, fit, share=SHARE, harm=None, off=0.0, lift=None, clearance=None, need=None, square=0.0):
    """The same for a person of `course`. `off` is how far in m somebody took the ball to be in front of where it is."""
    body = run.body
    settings = [run.weight, 0.53 * body.height, share, SNUG]
    foot = [body.heel, body.ball + off, body.ankle]
    return smooth(settings, foot, {side: fit[side][0] for side in SIDES}, run.distances, harm, lift, clearance, need, square)


def pjmc(run, fit, setpoint, threshold=0.15):
    """Proportional joint moment control, as in OpenExo: what the toes push, compared to level walking, times a setpoint in N·m.

    It gets the same filter and the same limits of the motor as the reactive controller. The original has its own.
    """

    def controller(side):
        most, last = fit[side][2], [0.0, 0.0]

        def step(foot, shank, cells, encoder, seconds):
            last[0] += (sum(cells[-3:]) / most - last[0]) * seconds / (seconds + 1 / (2 * np.pi * CUTOFF))
            wanted = min(setpoint * float(np.clip((last[0] - threshold) / (1 - threshold), 0, 1.2)), LIMITS[0])
            last[1] += float(np.clip(wanted - last[1], -LIMITS[3] * seconds, LIMITS[3] * seconds))
            return last[1]

        return step

    return {side: controller(side) for side in SIDES}


def timed(run, fit, torque):
    """A push at a fixed time of the stance, for walking."""
    exos = {side: Timed(fit[side][0], "profile", [torque, 0.35, 0.8, 0.98], LIMITS) for side in SIDES}
    return {side: lambda foot, shank, cells, encoder, seconds, exo=exos[side]: exo.step(foot, shank, seconds) for side in SIDES}
