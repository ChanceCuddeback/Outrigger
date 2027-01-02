"""What nobody knows exactly about a device on a leg, and how far it may be off.

A `Draw` is one combination of errors. Each of them goes from -1 to 1, and 0 is what the controller believes. `python -m checks` draws them by
chance. A search for the worst one can use the same numbers.
"""

import dataclasses

import numpy as np

from course.drop import WEAK
from course.exos import LOOK, NEED, NEUTRAL, NEUTRAL_WITH_LIDAR, PUSH, SHARE, SNUG, WEAK_PUSH, cool, lift_for, places_on_device, smooth
from course.insole import calves
from course.lidar import Lidar, wear
from course.people import PEOPLE, TESTED
from course.person import PLATE_IMU, SIDES, Exo
from course.terrain import COURSES
from course.walk import Run, Sensors

# The least, what the controller believes or the simulation has without errors, and the most. The limits are guesses, not measurements.
RANGES = {
    "delay": (0.002, 0.004, 0.015),  # s from a reading until the motor pushes
    "weight": (0.85, 1.0, 1.15),  # what somebody typed in, compared to the truth
    "leg": (0.95, 1.0, 1.05),  # the same for the length of the leg
    "ball": (-0.02, 0.0, 0.02),  # m that the sensor sits in front of where somebody thinks
    "foot": (0.6, 1.0, 1.5),  # how heavy the foot is thought to be, compared to a table
    "cuff": (100.0, 300.0, 600.0),  # N·m/rad
    "slack": (0.0, 0.026, 0.07),  # rad to each side
    "drag": (0.2, 0.75, 1.5),  # N·m of friction in the motor
    "noise": (0.5, 1.0, 3.0),  # of the IMUs, and how many readings of the distance sensor are missing
    "late": (0.01, 0.01, 0.03),  # s that the distance sensor is late
    "moved": (-0.012, 0.0, 0.012),  # m that the distance sensor has moved after the person stood
    "strength": (0.85, 1.0, 1.1),  # how much torque the motor makes for the same current, compared to its datasheet
}


@dataclasses.dataclass(frozen=True)
class Draw:
    """One person on one ground with one combination of errors, from -1 to 1, in the order of `RANGES`."""

    course: str
    person: int
    weak: bool  # a weak shin on the right leg
    errors: tuple
    seed: int

    def value(self, name):
        least, middle, most = RANGES[name]
        error = self.errors[list(RANGES).index(name)]
        return middle + error * (most - middle if error > 0 else middle - least)

    def size(self):
        """How far it is from what the controller believes. 1 is at a limit in one of them."""
        return float(np.linalg.norm(self.errors))


def draw(number, weak=False):
    """The same number always gives the same draw. Grounds and people take turns."""
    random = np.random.default_rng(70_000 + number)
    return Draw(list(COURSES)[number % len(COURSES)], TESTED[number // len(COURSES) % len(TESTED)], weak, tuple(random.uniform(-1, 1, len(RANGES))), 5000 + number)


def nominal(course, person, weak=False, seed=5000):
    return Draw(course, person, weak, (0.0,) * len(RANGES), seed)


def with_lidar(weak):
    """The device as it should be: a lidar on each shank, and no sensor below the foot. `weak` if the person is known to have drop foot."""
    return {"need": [*NEED[:2], float(weak)], "look": LOOK, "lidar": Lidar(), "sees": True}


def put_on(draw, known, lifts=True, share=None, returns=0.15, clearance=None, need=None, square=0.0, look=None, lidar=None, sees=False, tells=True, insole=None, scales=None):
    """The walk of a draw, and its devices. `known` is `fit` of the person.

    `insole` are two `Sheet`s, for the right and the left leg, and `scales` what they found in an earlier walk. `None` is a device without them.

    With `sees`, the lidar takes the place of the distance sensor, see `with_lidar`. Without it, the distance sensor is what the lidar gets compared to.
    """
    value, usual = draw.value, Sensors()
    noise = value("noise")
    sensors = dataclasses.replace(
        usual,
        gyro_noise=usual.gyro_noise * noise,
        accel_noise=usual.accel_noise * noise,
        gyro_offset=usual.gyro_offset * noise,
        distance_misses=usual.distance_misses * noise,
        # It gives a reading every 10 ms, so it can only be late by a whole number of them.
        distance_delay=round(value("late") / usual.distance_every) * usual.distance_every,
    )
    body = dataclasses.replace(PEOPLE[draw.person], shin=WEAK) if draw.weak else PEOPLE[draw.person]
    exo = Exo(delay=value("delay"), stiffness=value("cuff"), slack=value("slack"), drag=value("drag"), strength=value("strength"))
    run = Run(COURSES[draw.course](np.random.default_rng(draw.seed)), body, exo, seed=draw.seed, sensors=sensors)
    lift = lift_for(run, returns=returns, neutral=NEUTRAL_WITH_LIDAR if look else NEUTRAL)
    lift[1], lift[4] = lift[1] * value("foot"), lift[4] * value("foot")
    if share is None:
        # Without the lidar, the stronger push makes people with drop foot fall on stairs.
        share = PUSH if sees else SHARE
    settings = [run.weight * value("weight"), 0.53 * body.height * value("leg"), share, SNUG]
    hinges = {side: known[side][0] for side in SIDES}

    def harm(side, time, foot, shank, encoder, distance):
        return foot, shank, encoder, distance and max(distance + value("moved") * (time > 2.5), 0.001)

    # The distance sensor sits beside the ball, wherever that is. Somebody typed in another place.
    run.controllers, devices = smooth(settings, [body.heel, body.ball + value("ball"), body.ankle], hinges, run.distances, harm, lift if lifts else None, clearance, need, square, look, [PLATE_IMU[0], PLATE_IMU[2], lidar.begins] if sees else None, tells, places_on_device() if sees else None)
    if lidar and sees:
        # What the errors of the distance sensor are for a lidar: it slips by up to 2°, and comes later by up to 20 ms.
        lidar = dataclasses.replace(
            lidar,
            delay=lidar.delay + value("late") - RANGES["late"][1],
            misses=lidar.misses * noise,
            noise=lidar.noise * (1 + noise) / 2,
            slips=np.radians(2) * value("moved") / RANGES["moved"][2],
        )
    if lidar:
        wear(run, devices, lidar, draw.seed)
    if sees:
        for device in devices.values():
            device.spare(WEAK_PUSH)
        run.controllers = cool(run.controllers, devices, lambda: getattr(run, "motors", {}), draw.seed)
    if insole:
        sheets = dict(zip(SIDES, insole))
        run.controllers, run.calves, run.felt = calves(run.controllers, devices, settings[0], body.heel, lambda side: (run.pushes[side], run.held[side]), sheets, scales)
    return run, devices


def share_of(bad, all_, sure=0.95):
    """How many are bad at most, as a share, if `bad` of `all_` were. With 0 of 48, up to 6 % could still be."""
    from scipy.stats import beta

    return 1.0 if bad >= all_ else float(beta.ppf(sure, bad + 1, all_ - bad))
