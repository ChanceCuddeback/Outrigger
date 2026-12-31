"""Observability: what can the board find out about the person and itself, from its own sensors?

Two questions, both answered from a `Board` alone:

1. *Told apart.* Many walks with hidden values drawn by chance. Then a ridge regression guesses each hidden value from the average step of the
   board, always for walks that it was not fitted to. It gets the right answers of the other walks, which no device has. So this is about the
   best that is possible with straight lines. If even that fails, no learning on the board will find the value. A share of 1 means that it can
   be told exactly, and 0 or less that the average of all people is as good a guess.
2. *How hard the foot is to turn.* The board adds a small test torque while the foot is in the air, see `inertia`.

Any hidden change leaves a trace that is far above the noise of the sensors, because one step then leads to another. That does not help if a
softer cuff leaves the same trace as another way to roll over the foot.
"""

import dataclasses

import numpy as np
from scipy.signal import butter, lfilter

from checks.online import Recorder, dither
from course.drop import WEAK
from course.exos import SHARE, SNUG, lift_for, smooth
from course.people import PEOPLE, TESTED
from course.person import SIDES, Exo
from course.terrain import COURSES
from course.walk import DT, STAND, Run

# What is hidden, with the least and the most.
HIDDEN = {
    "roll": (-0.1, 0.1),  # how much further to the toes the person rolls, as a share of the way from heel to ball. That is ±2 cm
    "weight": (0.85, 1.15),  # compared to what the board believes
    "plate": (0.2, 1.0),  # kg under the foot
    "drag": (0.2, 1.5),  # N·m of friction in the motor
    "cuff": (100.0, 600.0),  # N·m/rad
}
SIZE = 2.0  # N·m of the test torque


def hidden_walk(number, known, course="level", weak=False):
    """A walk with hidden values. Gives the board of the right leg, the values from -1 to 1, and whether the person fell."""
    random = np.random.default_rng(90_000 + number)
    person, drawn = TESTED[number % len(TESTED)], random.uniform(-1, 1, len(HIDDEN))
    value = {name: least + (most - least) * (x + 1) / 2 for (name, (least, most)), x in zip(HIDDEN.items(), drawn)}
    body, believed = PEOPLE[person], None
    changed = dataclasses.replace(body, roll=body.roll + value["roll"], mass=body.mass * value["weight"], shin=WEAK if weak else np.inf)
    exo = Exo(plate=value["plate"], drag=value["drag"], stiffness=value["cuff"])
    ground = lambda: COURSES[course](np.random.default_rng(6000 + number))
    believed = Run(ground(), body, seed=number)
    run = Run(ground(), changed, exo, seed=number)
    settings = [believed.weight, 0.53 * body.height, SHARE, SNUG]
    hinges = {side: known[person][side][0] for side in SIDES}
    run.controllers, devices = smooth(settings, [body.heel, body.ball, body.ankle], hinges, run.distances, lift=lift_for(believed))
    recorder = Recorder(run, devices, "r", known[person]["r"][0], dither(SIZE, number))
    log, fell = run.go()
    return recorder.board(log), drawn, person, fell is not None, true_inertia(run)


def true_inertia(run):
    """How hard the right foot is to turn around the ankle, with its muscles' own share and the rotor, in kg·m². Only to compare with."""
    model = run.model
    foot, joint = model.body("foot_r").id, model.joint("ankle_r").dofadr[0]
    middle = model.body_ipos[foot]
    return float(model.body_inertia[foot][1] + model.body_mass[foot] * (middle[0] ** 2 + middle[2] ** 2) + model.dof_armature[joint] + run.exo.rotor)


def average_step(board, points=6):
    """The readings at some moments between two landings, on average over all steps, in one row. `None` with fewer than 3 steps."""
    carries = board.hold > 0.5
    lands = np.flatnonzero(np.diff(carries.astype(int)) == 1) + 1
    # A foot that lets go for a moment has not landed again.
    lands = [n for n in lands if n > (STAND + 0.5) / DT and not carries[max(n - 50, 0) : n].any()]
    if len(lands) < 4:
        return None
    on_foot, on_shank = (np.array(way) for way in board.hinge[:2])
    signals = np.stack([board.encoder, board.foot[:, :3] @ on_foot, board.shank[:, :3] @ on_shank, np.linalg.norm(board.foot[:, 3:], axis=1), np.linalg.norm(board.shank[:, 3:], axis=1), board.motor], 1)
    smooth_, a = butter(2, 15 * 2 * DT)
    signals = lfilter(smooth_, a, signals, axis=0)
    steps = [signals[np.linspace(start, end - 1, points).astype(int)] for start, end in zip(lands[:-1], lands[1:])]
    step = np.median(steps, 0)
    step[:, 0] -= step[:, 0].mean()
    return np.r_[step.ravel(), np.median(np.diff(lands)) * DT]


def told_apart(rows, people, values):
    """For each hidden value: the share of its spread that can be told from the rows, for walks that were left out."""
    rows, values, people = np.array(rows), np.array(values), np.array(people)
    # The board knows who wears it, so only what differs from the average walk of that person counts.
    for person in set(people):
        rows[people == person] -= rows[people == person].mean(0)
    rows = rows / (rows.std(0) + 1e-9)
    kernel, count, shares = rows @ rows.T / rows.shape[1], len(rows), []
    for value in values.T:
        value, best = value - value.mean(), -np.inf
        for ridge in (0.1, 0.3, 1.0, 3.0, 10.0):
            hat = kernel @ np.linalg.inv(kernel + ridge * np.eye(count)) * (1 - 1 / count) + 1 / count
            missed = (value - hat @ value) / (1 - np.diag(hat))
            best = max(best, 1 - missed @ missed / (value @ value))
        shares.append(float(best))
    return np.array(shares)


def pieces(board):
    """For each swing, how much the torque and how much the turning of the foot follow the test torque."""
    on_foot = np.array(board.hinge[0])
    b, a = butter(2, [5 * 2 * DT, 40 * 2 * DT], "band")
    turning = np.gradient(board.foot[:, :3] @ on_foot, DT)
    # Toes up is positive for the gyroscope, and negative for the motor.
    tried, motor, turning = (lfilter(b, a, x) for x in (-board.tried, -board.motor, turning))
    return np.array([(tried[swing] @ motor[swing], tried[swing] @ turning[swing]) for swing in board.swings()]).reshape(-1, 2)


def inertia(parts):
    """How hard the foot feels to turn, in kg·m², and how sure that is (one standard deviation).

    The motor also answers to the same gyroscope, so fitting torque against turning only finds the controller again. The test torque is made up
    by chance. Whatever follows it was caused by it. What comes out is what the motor feels: the foot, friction, and a leg that gives way or holds
    against it. It leaves out one swing after another to see how much the answer depends on each.
    """
    if len(parts) < 3 or not parts[:, 1].sum() > 0:
        return np.nan, np.inf
    whole = parts.sum(0)
    left = (whole[0] - parts[:, 0]) / (whole[1] - parts[:, 1])
    return float(whole[0] / whole[1]), float(np.sqrt((len(parts) - 1) * np.mean((left - left.mean()) ** 2)))
