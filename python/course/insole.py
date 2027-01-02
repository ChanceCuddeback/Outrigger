"""An insole with cheap force sensors on the simulated device, and what makes the torque of the calf of it.

It is the FSR-12 of FSRTEK, see `INSOLE` in `crates/ankle`, and lies between the foot and the plate. The motor pushes on the plate, so the foot pushes further
back on the insole than the plate does on the floor, by the torque of the motor divided by the force. Guesses, because its maker says nothing about them: how flesh and
shoe spread the force, creep, noise, and that each cell of a row gets another part of the force.
"""

import math

import numpy as np

from course.person import DEVICE, SIDES
from outrigger_python import Calf

(LENGTH, WIDTH), (LONG, SHORT), (LEAST, MOST) = DEVICE["insole"]
# The cells are read so often, in steps of 2 ms.
EVERY = 2


class Sheet:
    """One insole. `heel` is where the heel pushes on the floor, in m in front of the ankle.

    `spread` is how wide a force at one point gets on its way through flesh and shoe, in m. `error` is how far each cell may be off, as a share. `slipped` is how far the
    insole lies in front of where the controller thinks it is, in m. `rows` are other places for the rows, in m in front of the ankle. `dead` are the cells that read nothing, and `from_time` is when they begin to, in s.
    """

    def __init__(self, seed, heel, spread=0.02, error=0.1, slipped=0.0, dead=(), from_time=0.0, rows=None):
        self.random = np.random.default_rng(9000 + seed)
        # Where the controller thinks that the rows are, and where they are.
        self.thought = rows or [heel + row for row in DEVICE["rows"]]
        self.rows = [row + slipped for row in self.thought]
        self.gains = (1 + self.random.uniform(-error, error, (4, 3))) * self.random.dirichlet([12] * 3, 4) * 3 * SHORT / WIDTH
        self.spread, self.dead, self.from_time = spread, list(dead), from_time
        self.crept = np.zeros((4, 3))
        self.time = 0.0

    def read(self, pushes, motor, seconds):
        """What the 12 cells read, in N. `pushes` are places in m in front of the ankle and forces in N between plate and floor, and `motor` is its torque in N·m."""
        self.time += seconds
        force = sum(push for _, push in pushes)
        # It cannot push behind the heel or in front of the toes, but the straps hold the rest.
        back = np.clip(motor / force, -0.05, 0.05) if force > 30 else 0.0
        rows = [0.0] * 4
        for place, push in pushes:
            for i, row in enumerate(self.rows):
                far = (place - back - row) / (math.sqrt(2) * self.spread)
                half = LONG / 2 / (math.sqrt(2) * self.spread)
                rows[i] += push * (math.erf(far + half) - math.erf(far - half)) / 2
        cells = self.gains * np.array(rows)[:, None]
        self.crept += (cells - self.crept) * seconds / 2.0
        cells = np.clip(cells + 0.05 * self.crept + self.random.normal(0, 0.2, (4, 3)), 0, MOST)
        cells[cells < LEAST] = 0.0
        cells = cells.ravel()
        if self.time > self.from_time:
            cells[self.dead] = 0.0
        return cells.tolist()


def calves(controllers, devices, kg, heel, feel, sheets, scales=None):
    """Gives each device an insole, which tells the other one how much weight is on it.

    `feel(side)` gives the pushes of the floor and the torque of the motor now, or `None` while nobody stands on it. `scales` are those of
    an earlier walk, for each side. Returns the controllers, the insoles, and what they said last: the torque, the share of the weight, and how sure they are.
    """
    both = {side: Calf(kg, heel, sheets[side].thought) for side in SIDES}
    for side in SIDES if scales else ():
        both[side].knowing(scales[side])
    felt, count = {side: None for side in SIDES}, {side: 0 for side in SIDES}

    def feeling(side):
        other = SIDES[1 - SIDES.index(side)]

        def step(*senses):
            count[side] += 1
            now = feel(side)
            seconds = senses[-1]
            if now is not None and count[side] % EVERY == 0:
                both[side].hear(felt[other][1] if felt[other] else None)
                felt[side] = both[side].step(sheets[side].read(*now, EVERY * seconds), EVERY * seconds)
                devices[side].feel_calf((felt[side][0], felt[side][2]) if felt[side] else None)
            return controllers[side](*senses)

        return step

    return {side: feeling(side) for side in SIDES}, both, felt
