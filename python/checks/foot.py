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


def summary(rows):
    """Prints what the devices said, and then what the simulation knows."""
    print("What the devices found, over one walk on each ground. In kg·m²")
    learned = [row for row in rows if row["learns"]]
    for key in sorted({(row["weak"], row["off"]) for row in learned}, key=str):
        last = [row for row in learned if (row["weak"], row["off"]) == key and row["course"] == list(COURSES)[-1]]
        for s, leg in enumerate(("right", "left")):
            found = [(*row["found"][s], row["foot"], row["table"]) for row in last]
            good = [one for one in found if one[3]]
            if not good:
                print(f"  {'weak' if key[0] else 'healthy'} shin, {leg} leg, table x {key[1]}: believed itself in 0 of {len(found)}")
                continue
            values, unsure, swings, _, foot, table = np.array(good, float).T
            print(
                f"  {'weak' if key[0] else 'healthy'} shin, {leg} leg, table x {key[1]}: believed itself in {len(good)} of {len(found)}, after {np.median(swings):.0f} swings ({swings.min():.0f} to {swings.max():.0f}): "
                f"{values.mean():.3f} (sure to ±{unsure.mean():.3f}, {values.min():.3f} to {values.max():.3f}). Table {table.mean():.3f}. The foot alone {foot.mean():.3f}"
            )
    print("What the simulation knows about the walks. All steps of the right leg")
    for key in sorted({(row["weak"], row["off"], row["learns"]) for row in rows}, key=str):
        mine = [row for row in rows if (row["weak"], row["off"], row["learns"]) == key]
        steps = [step for row in mine for step in row["steps"]]
        mean = lambda name: np.mean([step[name] for step in steps])
        print(
            f"  {'weak' if key[0] else 'healthy'} shin, table x {key[1]}, {'learns' if key[2] else 'does not learn'}: {sum(row['fell'] for row in mine)} of {len(mine)} fell, "
            f"{mean('trips'):.1%} of steps trip, ankle {mean('middle'):.0f}°, toes {mean('toes'):.0f} mm, worst tenth {np.percentile([step['toes'] for step in steps], 10):.0f} mm, "
            f"ball lands with {mean('slap'):.2f} m/s, lift {mean('lift'):.1f} N·m"
        )
    tested = [np.array([step["toes"] for step in row["steps"]]).mean() for row in rows if row["learns"] and row["tested"] > 0.05 and row["steps"]]
    print(f"  while it tests: toes {np.mean(tested):.0f} mm on average over {len(tested)} walks")


def main():
    seed = int(sys.argv[1]) if len(sys.argv) > 1 else 21
    rows, known = [], {person: fit(person) for person in TESTED}
    for person in TESTED:
        for weak, off in ((True, 0.6), (True, 1.0), (True, 1.5), (False, 1.0)):
            for learns in (True, False):
                rows += session(person, weak, known[person], off, learns, seed)
    summary(rows)


if __name__ == "__main__":
    main()
