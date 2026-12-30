"""What the board has, and nothing else.

Everything that learns while somebody walks gets a `Board`, never a `Run` or its table. A simulation knows the torque of the ankle and when a foot
touches the floor. A device does not, so a method that looks at them would work here and fail on a leg.
"""

from dataclasses import dataclass, fields

import numpy as np

from course.exos import readings
from course.walk import DT, column


@dataclass(frozen=True)
class Board:
    """The readings of one leg, one row for each moment, with 500 of them per second."""

    foot: np.ndarray  # gyroscope in rad/s and accelerometer in m/s², three axes each
    shank: np.ndarray
    encoder: np.ndarray  # rad
    distance: np.ndarray  # m, NaN if the sensor saw nothing
    motor: np.ndarray  # N·m that the motor gave, which it knows from its current. Toes down is positive
    tried: np.ndarray  # N·m of a test signal in that, which the board made up itself
    hold: np.ndarray  # what the controller answered, see `Smooth`
    trust: np.ndarray
    hinge: tuple  # which way the IMUs sit, from the fitting

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            if isinstance(value, np.ndarray):
                value.setflags(write=False)

    @property
    def flies(self):
        """When the foot is in the air, as far as the controller knows."""
        return self.hold < 0.1

    def swings(self, after=0.06, before=0.03, least=0.1):
        """Slices of time with the foot in the air, without so many s after the lift-off and before the landing."""
        edges = np.flatnonzero(np.diff(np.r_[False, self.flies, False].astype(int)))
        cut = [(start + round(after / DT), end - round(before / DT)) for start, end in zip(edges[::2], edges[1::2])]
        return [slice(start, end) for start, end in cut if end - start >= least / DT]


class Recorder:
    """Writes down what one leg has while it walks. Put it on before `Run.go`. It can add a small test signal to the torque."""

    def __init__(self, run, devices, side, hinge, test=None):
        self.run, self.device, self.side, self.hinge, self.test = run, devices[side], side, hinge, test
        self.rows, inner = [], run.controllers[side]

        def step(*senses):
            torque = inner(*senses)
            hold, trust = self.device.hold, self.device.trust
            # Only with a foot in the air, and only as far as the controller trusts its sensors.
            tried = trust * test(len(self.rows)) if test and hold is not None and hold < 0.1 else 0.0
            distance = run.distances[side]
            self.rows.append((np.nan if distance is None else distance, tried, np.nan if hold is None else hold, trust))
            return torque + tried

        run.controllers[side] = step

    def board(self, log):
        """What the board had, after the walk."""
        rows, senses = np.array(self.rows)[: len(log)], readings(log, self.side)
        late = round(self.run.exo.delay / DT)
        # The motor reports the current that it has. What the board tried reaches the leg just as late.
        tried = np.r_[np.zeros(late), rows[: len(rows) - late, 1]]
        return Board(
            senses[:, :6].copy(), senses[:, 6:12].copy(), senses[:, -1].copy(), rows[:, 0].copy(), column(log, f"{self.side}_motor").copy(), tried, rows[:, 2].copy(), rows[:, 3].copy(), self.hinge
        )


def dither(size, seed, hold=0.024):
    """A test torque that jumps between plus and minus `size`, in N·m, by chance, every `hold` s. Nothing else on the leg looks like it."""
    signs = np.random.default_rng(seed).choice([-1.0, 1.0], 20_000)
    return lambda n: size * signs[int(n * DT / hold) % len(signs)]
