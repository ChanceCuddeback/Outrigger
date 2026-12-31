"""A small lidar on the simulated device: many distances at once, over a wide field of view.

It is a sensor that gets added to the leg. The person, the grounds, the motors and the other sensors stay as they are. Its numbers are about those of
an ST VL53L9CX with 24 x 20 zones, see `python/README.md`. Noise, delay and dropouts are guesses on the careful side.

It sees everything that a real one would: the floor, the own foot and shoe, and the other leg. What it does not have: zones that see two distances
at once and mix them, light from the sun, and shiny floors.
"""

import dataclasses

import mujoco
import numpy as np

from course.person import DEVICE, SIDES, from_ankle
from course.walk import DT

# Where it can sit: the part of the body, and x forward and z up from the joint at the end of that part, in m. The ankle for the shank and the foot, the
# knee for the thigh, and the hip for the belt.
MOUNTS = {
    "bar": ("frame", from_ankle("lidar")[0], from_ankle("lidar")[2]),  # outside of the bar, looking down past the actuator. This is the device
    "shank": ("shank", 0.07, 0.30),  # on the cuff of the device
    "shank, high": ("shank", 0.07, 0.38),  # below the knee, on a strap or a stalk of 8 cm
    "foot": ("foot", 0.16, 0.02),  # on top of the toes
    "thigh": ("thigh", 0.09, 0.15),
    "belt": ("trunk", 0.14, 0.05),
}


# y points to the left of the person.
OUTWARD = {"r": -1, "l": 1}


@dataclasses.dataclass(frozen=True)
class Lidar:
    mount: str = "bar"
    down: float = DEVICE["down"]  # rad that the middle of its view points below straight ahead, with an upright leg
    tall: float = DEVICE["view"][0]  # rad, how much it sees from top to bottom
    wide: float = DEVICE["view"][1]
    rows: int = 24
    columns: int = 20
    used: int = 13  # so many columns are used. The others may see the own foot or the actuator, or the other leg
    every: float = 1 / 30  # s
    delay: float = 0.034  # s from the light until the board has it
    noise: float = 0.008  # m, one standard deviation
    error: float = 0.01  # share by which one sensor is off at most
    misses: float = 0.05  # share of zones with nothing
    least: float = 0.05  # m
    most: float = 2.0  # m
    outward: float = from_ankle("lidar")[1]  # m from the middle of the ankle to the outside of the leg
    first: int | None = 7  # the first column that is used, counted from the inside. `None` takes those in the middle
    begins: float = DEVICE["begins"]  # m in front of the ankle from which on it sees the floor and not the own foot. Behind it for one beside the foot
    slips: float = 0.0  # rad that it looks further up from 2.5 s on, because it has slipped on the leg. The board does not know


# In front of the shank on a strap, looking 45° down. That is what it was before, to compare with.
FRONT = Lidar(mount="shank, high", down=np.radians(45), used=6, first=None, outward=0.0, begins=0.12)


def ways(eye):
    """Where each zone looks: forward, outward and up, along the part of the body that carries the lidar."""
    up = eye.tall * ((np.arange(eye.rows) + 0.5) / eye.rows - 0.5) - eye.down
    first = (eye.columns - eye.used) // 2 if eye.first is None else eye.first
    over = eye.wide * ((np.arange(first, first + eye.used) + 0.5) / eye.columns - 0.5)
    up, over = (one.ravel() for one in np.meshgrid(up, over, indexing="ij"))
    return np.stack([np.cos(over) * np.cos(up), np.sin(over), np.cos(over) * np.sin(up)], 1)


class Eye:
    """One lidar on one leg. `look` gives a list of points when a new picture has arrived, else `None`.

    A point is forward and up from the joint, along the part of the body that carries the lidar, in m. So the board needs no angle of the lidar itself.
    """

    def __init__(self, run, side, lidar=None, seed=0):
        self.run, self.side, self.lidar = run, side, lidar or Lidar()
        self.random = np.random.default_rng(9000 + seed)
        self.gain = 1 + self.random.uniform(-1, 1) * self.lidar.error
        part, x, z = MOUNTS[self.lidar.mount]
        body, long = run.body, {"shank": run.body.shank, "thigh": run.body.thigh}.get(part, 0.0)
        self.part = run.model.body(part if part == "trunk" else f"{part}_{side}").id
        # From the start of the body part, which hangs down from its joint.
        self.place, self.sensor = np.array([x, OUTWARD[side] * self.lidar.outward, z - long]), np.array([x, z])
        eye = self.lidar
        self.ways = ways(eye) * [1, OUTWARD[side], 1]
        # The bar with the actuator may stand in its own way. A lidar on the leg has to look through the leg, which is as thick as it is here.
        self.skips = -1 if part == "frame" else self.part
        self.waiting, self.start = [], self.random.integers(round(eye.every / DT))

    def cast(self, data, ways=None):
        """The true distances along each way, or -1, and which geom each one hits."""
        body, ways = data.body(self.part), self.ways if ways is None else ways
        axes = body.xmat.reshape(3, 3)
        far, geoms = np.zeros(len(ways)), np.zeros(len(ways), np.int32)
        mujoco.mj_multiRay(self.run.model, data, body.xpos + axes @ self.place, (ways @ axes.T).ravel(), None, 1, self.skips, geoms, far, len(ways), self.lidar.most)
        return far, geoms

    def look(self, data, n):
        eye, got = self.lidar, None
        if (n - self.start) % round(eye.every / DT) == 0:
            sin, cos = np.sin(eye.slips), np.cos(eye.slips)
            ways = self.ways if n * DT < 2.5 else np.stack([cos * self.ways[:, 0] - sin * self.ways[:, 2], self.ways[:, 1], sin * self.ways[:, 0] + cos * self.ways[:, 2]], 1)
            far, _ = self.cast(data, ways)
            good = (far > eye.least) & (far < eye.most) & (self.random.random(len(far)) > eye.misses)
            far = self.gain * far[good] + self.random.normal(0, eye.noise, good.sum())
            self.waiting.append((n + round(eye.delay / DT), self.sensor + far[:, None] * self.ways[good][:, [0, 2]]))
        if self.waiting and self.waiting[0][0] <= n:
            got = self.waiting.pop(0)[1]
        return got


def wear(run, devices, lidar=None, seed=0):
    """Puts a lidar on each shank, and gives its pictures to `devices`, see `Smooth`. Gives the lidars."""
    eyes, count = {side: Eye(run, side, lidar, seed + number) for number, side in enumerate(SIDES)}, {side: 0 for side in SIDES}

    def watching(side, inner):
        old = round(eyes[side].lidar.delay / DT)

        def step(*senses):
            points = eyes[side].look(run.data, count[side])
            count[side] += 1
            torque = inner(*senses)
            if points is not None:
                devices[side].see(points.tolist(), old)
            return torque

        return step

    for side in SIDES:
        run.controllers[side] = watching(side, run.controllers[side])
    return eyes
