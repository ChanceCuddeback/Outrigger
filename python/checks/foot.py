"""Lets the devices find out themselves how hard the foot is to turn, and shows what that brings. See `outrigger::feel`.

Run it with `python -m checks.foot`. It takes about 30 minutes on one core. Each person walks over all grounds with the same device, which keeps what it has
learned from one ground to the next.

`Feel` only gets what a device has. The simulation is only asked afterwards, and what it says is printed apart.
"""

import dataclasses
import sys

import numpy as np

from checks.observe import true_inertia
from course import drop
from course.exos import lift_for, smooth_for
from course.people import PEOPLE, TESTED, fit
from course.person import SIDES
from course.terrain import COURSES
from course.walk import DT, Run

SIZE = 2.0  # N·m
# How far the value may move away from the table, as a factor.
LIMITS = (0.5, 4.0)


def feels(table, seed, size=SIZE):
    """One `Feel` for each leg, for a foot that is this hard to turn by a table, in kg·m²."""
    from outrigger_python import Feel

    return {side: Feel(size, table, LIMITS[0] * table, LIMITS[1] * table, 2 * seed + s) for s, side in enumerate(SIDES)}


def feeling(run, devices, hinges, lift, feels):
    """Puts a `Feel` on each leg of a run that has its controllers already. `lift` is the one that they have. Gives what each of them said, for
    every moment: the test torque, and whether it believed its value."""
    said = {side: [] for side in SIDES}

    def controller(side):
        inner, device, feel, given = run.controllers[side], devices[side], feels[side], list(lift)
        given[4] = feel.turns
        device.set_lift(given)
        axis, asked = np.array(hinges[side][0]), [0.0] * (round(run.exo.delay / DT) + 1)

        def step(foot, *others):
            torque = inner(foot, *others)
            # The motor knows from its current what it has given since the last reading.
            asked.append(min(max(torque, -run.exo.strongest), run.exo.strongest))
            hold = device.hold
            test = feel.step(float(axis @ foot[:3]), asked.pop(0), hold, device.trust, others[-1])
            device.set_test(test)
            if hold is not None and hold > 0.5 and given[4] != feel.turns:
                given[4] = feel.turns
                device.set_lift(given)
            said[side].append((test, feel.found[3]))
            return torque

        return step

    run.controllers = {side: controller(side) for side in SIDES}
    return said


def session(person, weak, known, off=1.0, learns=True, seed=20, courses=COURSES):
    """One person over all grounds, with a table that is wrong by the factor `off`. Gives a row for each ground."""
    rows, kept = [], None
    for number, course in enumerate(courses):
        body = dataclasses.replace(PEOPLE[person], shin=drop.WEAK) if weak else PEOPLE[person]
        run = Run(COURSES[course](np.random.default_rng(1000 * seed + 10 * number + person)), body, seed=person)
        lift = lift_for(run)
        lift[4] *= off
        kept = kept or feels(lift[4], 10 * seed + person)
        run.controllers, devices = smooth_for(run, known, lift=lift)
        said = feeling(run, devices, {side: known[side][0] for side in SIDES}, lift, kept) if learns else None
        log, fell = run.go()
        rows.append(
            {
                **{"course": course, "person": person, "weak": weak, "off": off, "learns": learns, "seed": seed},
                # What the devices say about themselves. The right leg, and the left one.
                "found": [kept[side].found for side in SIDES],
                "turns": [kept[side].turns for side in SIDES],
                "tested": np.mean([abs(test) > 0 for test, _ in said["r"]]) if learns else 0.0,
                # What only the simulation knows.
                "foot": true_inertia(run),
                "table": lift[4],
                "fell": fell is not None,
                **drop.look(run, log),
            }
        )
    return rows
