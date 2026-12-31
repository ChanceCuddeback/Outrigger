"""Does tuning the lift while somebody walks find what it should? The board judges itself, and afterwards the simulation grades it.

    python -m checks.prefer strides.pkl     walks with each value, and keeps every stride. About an hour on one core
    python -m checks.prefer strides.pkl 200 lets the board tune 200 times for each person and ground, with those strides

A walk on a course ends after 8 steps of a leg, and tuning takes 200. So the grounds here are longer, made by the same functions. To see how often
luck decides, the second command does not walk again: it draws the strides from the first one, always with the value that the board asked for.
The board gets the numbers of `Meter`, which come from its own sensors. The truth next to them is only looked at when it is done.
"""

import dataclasses
import pathlib
import pickle
import sys
from multiprocessing import Pool

import numpy as np
from outrigger_python import Meter, Prefer

from checks.online import Recorder
from course import terrain
from course.drop import WEAK, gaps
from course.exos import lift_for, smooth_for
from course.people import PEOPLE, TESTED, fit
from course.walk import DT, Run

GROUNDS = {
    "level": lambda random, count=48: terrain.level(random, count + 12),
    "uphill": lambda random, count=48: terrain.slope(random, 6, count),
    "downhill": lambda random, count=48: terrain.slope(random, -6, count),
    "stairs down": lambda random, count=48: terrain.stairs(random, False, count),
    "stairs up": lambda random, count=48: terrain.stairs(random, True, count),
}
# For a quick test.
SHORT = {"downhill short": terrain.COURSES["downhill"]}
VALUES = (0.12, 0.16, 0.20)  # s to bring the toes back
# The least, the most and the first value, how close the toes may come in m, and the least trust. On stairs up, people with drop foot fall with
# 0.16 s or more, and the distance sensor does not see that coming. So only the first one is safe. The second one shows what tuning would do.
RANGES = {"safe": [0.12, 0.15, 0.15, 0.02, 0.5], "wide": [0.12, 0.20, 0.15, 0.02, 0.5]}
RANGE = RANGES["wide"]
# What a slap costs for each m/s, the warmth for each (N·m)²·s, and toes that are too close for each m, with how far they should stay away in m,
# as the distance sensor sees them. This is a wish, not a fact: 1 m/s of slap is as bad as 100 (N·m)²·s of warmth, or toes that are 5 cm too close.
PRICE = [1.0, 0.01, 20.0, 0.06]


def cost(toes, slap, warmth, price=PRICE):
    return price[0] * slap + price[1] * warmth + price[2] * np.maximum(price[3] - toes, 0)


def measure(board, body):
    """The strides of a board, as (moment, toes, slap, warmth, trust)."""
    meter, found = Meter(board.hinge[0], body.ball - body.heel), []
    number = lambda x: None if np.isnan(x) else float(x)
    for i, (foot, distance, hold, trust, motor) in enumerate(zip(board.foot.tolist(), board.distance, board.hold, board.trust, board.motor)):
        stride = meter.step(foot, number(distance), number(hold), float(trust), float(motor), DT)
        if stride:
            found.append((i, *stride))
    return found


def truth(run, log):
    """What the simulation knows about each landing of the right foot: the moment, how close the front of the sole came to the ground in m, and how
    fast the ball landed in m/s."""
    sole = gaps(run)
    flies = ~run.plan.touch["r"][: len(log)].any(1)
    edges, found = np.flatnonzero(np.diff(flies.astype(int))) + 1, []
    for up, down in zip(edges[::2], edges[1::2]):
        if down + 75 > len(log):
            continue
        ball = sole[:, 5]
        touch = down - 20 + np.argmax(np.r_[ball[down - 20 : down + 75] < 0.002, True])
        middle = slice(int(up + 0.25 * (down - up)), int(up + 0.8 * (down - up)))
        found.append((touch, np.nanmin(sole[middle, 3:]), np.max(-np.gradient(ball, DT)[max(touch - 8, 0) : touch + 1])))
    return found


def paired(strides, true):
    """Each stride of the board next to the landing that the simulation saw at that time: toes, slap, warmth, trust, true toes, true slap."""
    rows = []
    for moment, *stride in strides:
        close = min(true, key=lambda one: abs(one[0] - moment), default=None)
        if close and abs(close[0] - moment) < 90:
            rows.append((*stride, *close[1:]))
    return np.array(rows).reshape(-1, 6)


def person_on(ground, person, seed, **length):
    body = dataclasses.replace(PEOPLE[person], shin=WEAK)
    return Run({**GROUNDS, **SHORT}[ground](np.random.default_rng(100 * seed + person), **length), body, seed=person)


def walk(job):
    ground, person, value, seed, known = job
    run = person_on(ground, person, seed)
    run.controllers, devices = smooth_for(run, known, lift=lift_for(run, returns=value))
    recorder = Recorder(run, devices, "r", known["r"][0])
    log, fell = run.go()
    return ground, person, value, fell, paired(measure(recorder.board(log), run.body), truth(run, log))


def collect(name, people=TESTED, grounds=GROUNDS, values=VALUES, seed=7, cores=1):
    with Pool(cores) as pool:
        known = {person: fit(person) for person in people}
        # It goes on where it stopped.
        found = pickle.loads(pathlib.Path(name).read_bytes()) if pathlib.Path(name).exists() else []
        done = {one[:3] for one in found}
        jobs = [(ground, person, value, seed, known[person]) for ground in grounds for person in people for value in values if (ground, person, value) not in done]
        for one in pool.imap(walk, jobs):
            found.append(one)
            print(*one[:3], "fell" if one[3] else "", len(one[4]), "strides", flush=True)
            with open(name, "wb") as file:
                pickle.dump(found, file)
    return found


def tunes(run, device, side, hinge, lift, long):
    """Puts the tuning on one leg of a walk. It only gets what the device has. Gives what happens: the tuner, and a list with every stride."""
    meter, prefer, happened = Meter(hinge[0], long), Prefer(RANGE, PRICE), []
    inner = run.controllers[side]

    def step(foot, *senses):
        torque = inner(foot, *senses)
        stride = meter.step(foot, run.distances[side], device.hold, device.trust, torque, DT)
        if stride:
            used = prefer.value
            value = prefer.step(stride)
            device.set_lift([*lift[:6], value, lift[7]])
            happened.append((used, prefer.phase, *stride))
        return torque

    run.controllers[side] = step
    return prefer, happened


def live(job):
    """A person who walks on and on, while the device tunes."""
    ground, person, seed, count, known = job
    run = person_on(ground, person, seed, count=count)
    lift = lift_for(run, returns=RANGE[2])
    run.controllers, devices = smooth_for(run, known, lift=lift)
    prefer, happened = tunes(run, devices["r"], "r", known["r"][0], lift, run.body.ball - run.body.heel)
    log, fell = run.go()
    return ground, person, fell, prefer.value, prefer.phase, prefer.sure, happened


class Strides:
    """Draws strides of one person on one ground, for any value. Between two values that were walked, it takes a stride of either."""

    def __init__(self, found, ground, person, seed):
        self.rows = {value: rows for g, p, value, fell, rows in found if (g, p) == (ground, person) and len(rows)}
        self.values, self.random = np.array(sorted(self.rows)), np.random.default_rng(seed)

    def at(self, value):
        above = min(max(np.searchsorted(self.values, value), 1), len(self.values) - 1)
        low, high = self.values[above - 1], self.values[above]
        chosen = high if self.random.random() < np.clip((value - low) / (high - low), 0, 1) else low
        return self.rows[chosen][self.random.integers(len(self.rows[chosen]))]

    def true_cost(self, value):
        """On average, with the true slap and toes instead of what the board saw. What counts as close is moved by how much the board is off."""
        above = min(max(np.searchsorted(self.values, value), 1), len(self.values) - 1)
        low, high = self.values[above - 1], self.values[above]
        share = np.clip((value - low) / (high - low), 0, 1)
        off = np.mean([rows[:, 0].mean() - rows[:, 4].mean() for rows in self.rows.values()])
        means = [np.mean(cost(rows[:, 4] + off, rows[:, 5], rows[:, 2])) for rows in (self.rows[low], self.rows[high])]
        return (1 - share) * means[0] + share * means[1]


def tune(strides, limits=RANGE, most=600):
    """Lets the board tune. Gives what it says about itself: the value, if it was sure, the gain and t, and the number of strides."""
    prefer, count = Prefer(limits, PRICE), 0
    while prefer.phase in ("tries", "proves") and count < most:
        prefer.step(strides.at(prefer.value)[:4].tolist())
        count += 1
    kept, settled = prefer.phase == "keeps", prefer.value
    for _ in range(5):
        settled = prefer.step(strides.at(settled)[:4].tolist())
    return settled, kept, prefer.sure, count


def grade(found, times, limits):
    """One row for each ground and person: how often it kept something new, how often that was truly better, and the costs."""
    for ground in GROUNDS:
        for person in TESTED:
            strides = Strides(found, ground, person, 0)
            if len(strides.values) < 2:
                continue
            start, grid = strides.true_cost(limits[2]), np.linspace(*limits[:2], 9)
            costs = np.array([strides.true_cost(value) for value in grid])
            runs = [tune(Strides(found, ground, person, seed), limits) for seed in range(times)]
            kept = [run for run in runs if run[1]]
            truly = [strides.true_cost(run[0]) < start for run in kept]
            yield {
                "ground": ground,
                "person": person,
                "start": start,
                "best value": grid[costs.argmin()],
                "best": costs.min(),
                "kept": len(kept) / times,
                "truly better": np.mean(truly) if kept else np.nan,
                "value": np.median([run[0] for run in kept]) if kept else np.nan,
                "tuned": np.mean([strides.true_cost(run[0]) for run in runs]),
                "said": np.mean([run[2][0] for run in kept]) if kept else np.nan,
                "strides": np.median([run[3] for run in runs]),
            }


def main():
    name = sys.argv[1]
    if len(sys.argv) < 3:
        collect(name)
        return
    with open(name, "rb") as file:
        found = pickle.load(file)
    for name, limits in RANGES.items():
        print(f"\n{name}: {limits[0]} to {limits[1]} s\n")
        print("| Ground | Person | Kept a new value | Truly better then | New value, best value | Cost: before, tuned, best | Strides |")
        print("| --- | --- | --- | --- | --- | --- | --- |")
        for row in grade(found, int(sys.argv[2]), limits):
            better = "–" if np.isnan(row["truly better"]) else f"{row['truly better']:.0%}"
            value = "–" if np.isnan(row["value"]) else f"{row['value']:.2f}"
            print(
                f"| {row['ground']} | {row['person']} | {row['kept']:.0%} | {better} | {value}, {row['best value']:.2f} s | "
                f"{row['start']:.2f}, {row['tuned']:.2f}, {row['best']:.2f} | {row['strides']:.0f} |"
            )


if __name__ == "__main__":
    main()
