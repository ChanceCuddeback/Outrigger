"""Robustness: how wrong may everything be before it matters?

- `delay_margin` says how late the motor may be before a lifted foot begins to shake, from the loop gain. It is for small movements, a still
  shank and a cuff without slack.
- `judge` lets a person walk with one `Draw` of errors. It gives what only the simulation knows, and what the board could have seen itself.
"""

import numpy as np

from checks.draws import put_on, with_lidar
from checks.online import Recorder
from course.person import SIDES
from course.walk import STAND, column

SETTLED = 4.7  # as in `outrigger::swing`
SPEEDS = np.logspace(0, 3.5, 20_000)  # rad/s


def loop(foot, believed, cuff, returns, frame=0.03, damping=3.0):
    """The gain around the loop of the spring and the damper of `outrigger::swing`, without delay. The spring gets the angle from the encoder,
    which sits on the frame, and the damper gets the speed from the gyroscopes."""
    s, quick = 1j * SPEEDS, SETTLED / returns
    foot_turns = 1 / (foot * s**2)
    frame_turns = -1 / (frame * s**2 + damping * s + cuff)
    return believed * quick**2 * (foot_turns - frame_turns) + 2 * believed * quick * s * foot_turns


def delay_margin(foot, believed, cuff=np.inf, returns=0.15):
    """The delay in s with which it begins to shake. It is the least of (phase that is left) / (speed) wherever the gain passes 1."""
    gain = loop(foot, believed, cuff if np.isfinite(cuff) else 1e12, returns)
    size = np.abs(gain)
    passes = np.flatnonzero((size[:-1] >= 1) != (size[1:] >= 1))
    if not len(passes):
        return np.inf
    left = np.mod(np.angle(gain[passes]) + np.pi, 2 * np.pi)
    return float((left / SPEEDS[passes]).min())


def drawn_margins(count, seed=0):
    """Delay margins for draws of how heavy the foot is compared to what the board believes, and of the cuff."""
    random = np.random.default_rng(seed)
    return np.array([delay_margin(0.02 * random.uniform(0.6, 1.5), 0.02, random.uniform(100, 600)) for _ in range(count)])


def judge(draw, known, **settings):
    """Walks with one draw, with the lidar if `settings` do not say otherwise. `known` has the fitting of every person."""
    run, devices = put_on(draw, known[draw.person], **(settings or with_lidar(draw.weak)))
    recorders = {side: Recorder(run, devices, side, known[draw.person][side][0]) for side in SIDES}
    log, fell = run.go()
    boards = {side: recorders[side].board(log) for side in SIDES}
    walks = column(log, "time") > STAND + 1.5
    if not walks.any():
        walks[-1:] = True
    motor, needs = [], []
    for side in SIDES:
        motor.append(np.maximum(column(log, f"{side}_motor")[walks], 0))
        needs.append(np.maximum(column(log, f"{side}_calf") + column(log, f"{side}_cuff"), 0)[walks])
    motor, needs = np.concatenate(motor), np.concatenate(needs)
    return {
        # Only the simulation knows these.
        "fell": fell,
        "shape": float(motor @ needs / np.sqrt((motor @ motor) * (needs @ needs) + 1e-9)),
        # The board sees these.
        "trust": float(min(np.mean(board.trust[walks]) for board in boards.values())),
        "warm": float(np.sqrt(np.mean([np.mean(board.motor[walks] ** 2) for board in boards.values()]))),
    }
