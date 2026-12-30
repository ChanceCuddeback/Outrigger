"""Searches for the smallest errors that make somebody fall. Run it with `python -m checks.worst`, see `main`.

Errors that are drawn by chance show what usually happens. They hardly ever hit the worst direction: with 11 kinds of errors, most draws are far away
from it. So this looks for it on purpose, in three steps:

1. `search` finds out in which direction a fall comes nearer, and goes that way until somebody falls. A walk that does not end in a fall still says
   how close it was, see `near`.
2. `simpler` takes away one error after another, as long as the person still falls. What is left is easier to understand.
3. `edge` goes back to the middle along a line, and finds where the falls begin.

This is a test bench. It looks at what only the simulation knows, such as how far the toes are above the ground. Nothing here may run on a leg. What
a board could have noticed is `Watch`, and that only gets a `Board`.
"""

import sys
from dataclasses import dataclass

import mujoco
import numpy as np

from checks.draws import RANGES, Draw, put_on
from checks.online import Recorder
from course.people import TESTED, fit
from course.person import SIDES
from course.walk import BENT, DT, STAND, column

CLOSE = 0.03  # m. Toes that swing higher than this above the ground are far from tripping


@dataclass(frozen=True)
class Found:
    point: np.ndarray
    fell: bool
    tries: int

    @property
    def size(self):
        return float(np.linalg.norm(self.point))


def slope(judge, middle, spread):
    """In which direction a fall comes nearer, from 12 walks for up to 11 errors. Every error is up in half of them and down in the other half, and no
    two always go together (Plackett and Burman, 1946). So each walk tells something about all of them."""
    first = np.array([1, 1, -1, 1, 1, 1, -1, -1, -1, 1, -1])
    signs = np.vstack([*(np.roll(first, i) for i in range(11)), -np.ones(11)])[:, : len(middle)]
    return signs.T @ np.array([judge(middle + spread * row)[1] for row in signs]) / len(signs)


def search(judge, count, rounds=3, limit=1.0, spread=0.5, halvings=5):
    """The smallest point with `count` numbers from -limit to limit that `judge` calls a fall. `judge` gives whether it is one, and how near it was: 1 or
    more for a fall, and less for a walk. This is the first-order reliability method: the point of a flat wall that is nearest to the middle lies straight
    ahead of the wall. So it finds out where the wall faces, goes there, and looks again from there."""
    middle, best, tries = np.zeros(count), None, [0]

    def counted(point):
        tries[0] += 1
        return judge(np.clip(point, -limit, limit))

    for _ in range(rounds):
        way = slope(counted, middle, spread)
        if not way.any():
            break
        # As far as this direction goes within the limits.
        far = way * limit / np.abs(way).max()
        part = edge(counted, far, halvings)
        if part is None:
            # No fall that way. Every error at its limit is the most that there is.
            far = limit * np.sign(way)
            part = edge(counted, far, halvings)
        if part is None:
            break
        if best is None or np.linalg.norm(part * far) < best.size:
            best = Found(part * far, True, 0)
        middle, spread = part * far, spread / 2
    return Found(best.point if best else np.zeros(count), best is not None, tries[0])


def simpler(judge, point):
    """Takes away the errors that a fall does not need, the smallest first."""
    point = np.array(point, float)
    for i in np.argsort(np.abs(point)):
        without = point.copy()
        without[i] = 0
        if point[i] and judge(without)[0]:
            point = without
    return point


def edge(judge, point, halvings=4):
    """The smallest part of a point that still is a fall, from 0 to 1, if everything beyond it is one. `None` if the point itself is no fall."""
    if not judge(np.array(point, float))[0]:
        return None
    least, most = 0.0, 1.0
    for _ in range(halvings):
        middle = (least + most) / 2
        if judge(middle * np.array(point))[0]:
            most = middle
        else:
            least = middle
    return most


def toes(run, side="r"):
    """The least gap in m between the front half of the sole and the ground, for each swing, without its first and last part."""
    model, data = run.model, mujoco.MjData(run.model)
    foot, below, hit, count = model.body(f"foot_{side}").id, np.array([0.0, 0.0, -1.0]), np.zeros(1, np.int32), len(run.poses)
    flies = ~run.plan.touch[side][:count].any(1)
    edges, gaps = np.flatnonzero(np.diff(np.r_[False, flies, False].astype(int))), []
    for start, end in zip(edges[::2], edges[1::2]):
        if start * DT < STAND:
            continue
        least = 1.0
        for n in range(int(start + 0.2 * (end - start)), min(int(start + 0.85 * (end - start)), count), 3):
            data.qpos[:] = run.poses[n]
            mujoco.mj_kinematics(model, data)
            for i in (3, 4, 5):
                far = mujoco.mj_ray(model, data, data.geom(f"sole_{side}{i}").xpos, below, None, 1, foot, hit)
                # Only the ground counts, and not the other leg. The points are balls of 12 mm.
                if hit[0] >= 0 and model.geom_contype[hit[0]] == 2:
                    least = min(least, far - 0.012)
        gaps.append(least)
    return np.array(gaps)


def near(gaps, bent):
    """How near a walk came to a fall, from 0 to 1: how low the toes were in the three worst swings, and how far an ankle was bent, in rad. In these
    simulations, somebody falls because the toes catch and the ankle folds."""
    low = np.clip(1 - np.sort(gaps)[:3] / CLOSE, 0, 1).mean() if len(gaps) else 0.0
    return float(0.8 * low + 0.2 * np.clip(bent / BENT, 0, 1))


def walk(draw, known, **settings):
    """Walks with one draw. Gives when the person fell or `None`, how near it was, the least gap of the toes in m, and what the board of each leg had."""
    run, devices = put_on(draw, known[draw.person], **settings)
    recorders = {side: Recorder(run, devices, side, known[draw.person][side][0]) for side in SIDES}
    log, fell = run.go()
    gaps = np.concatenate([toes(run, side) for side in SIDES])
    bent = max(np.abs(column(log, f"{side}_ankle")).max() for side in SIDES)
    # Somebody who falls earlier is further beyond the edge.
    close = 2.0 - fell / run.plan.time[-1] if fell else near(gaps, bent)
    return fell, close, float(gaps.min()) if len(gaps) else np.nan, {side: recorders[side].board(log) for side in SIDES}


def judge_for(course, person, weak, known, seed=5000, **settings):
    """What `search` needs, for one person on one ground."""

    def judge(point):
        fell, close, _, _ = walk(Draw(course, person, weak, tuple(float(x) for x in point), seed), known, **settings)
        return fell is not None, close

    return judge


class Watch:
    """What the board of one leg could have noticed before a fall. It only gets a `Board`, and at each moment only looks at what came before."""

    def __init__(self, board):
        self.board, self.time = board, np.arange(len(board.hold)) * DT
        # What the distance sensor reads with the foot on the floor, as an average over the last moments.
        floor, floors = np.nan, np.empty(len(self.time))
        for i, (hold, distance) in enumerate(zip(board.hold, board.distance)):
            if hold > 0.9 and np.isfinite(distance):
                floor = distance if np.isnan(floor) else floor + (distance - floor) * DT / 0.3
            floors[i] = floor
        self.gap = board.distance - floors
        # How fast the shank swings forward, in rad/s.
        self.swings = board.shank[:, :3] @ np.array(board.hinge[1])
        begins = round((STAND - 0.2) / DT)
        self.bend = board.encoder - np.median(board.encoder[:begins])

    def low_toes(self, gap=0.006, rate=2.0):
        """When the toes came this close to the ground, in m, while the leg still swung forward faster than this, in rad/s."""
        return self.time[(self.gap < gap) & (self.swings > rate) & (self.time > STAND + 0.5)]

    def bent(self, angle=1.05):
        """When the ankle was bent further than this, in rad."""
        return self.time[(np.abs(self.bend) > angle) & (self.time > STAND)]

    def doubts(self, trust=0.5):
        """When the controller did not trust its sensors any more."""
        return self.time[(self.board.trust < trust) & (self.time > STAND + 1.5)]


def warned(times, fell):
    """How long before a fall the first warning came, in s, or `None` without one. Without a fall, whether there was a false alarm."""
    if fell is None:
        return bool(len(times))
    times = times[times < fell - DT]
    return float(fell - times[0]) if len(times) else None


def main():
    """`python -m checks.worst`, with grounds behind it if not only stairs up. Drop foot, three people, about 70 walks of 6 s for each."""
    known = {person: fit(person) for person in TESTED}
    for course in sys.argv[1:] or ["stairs up"]:
        for person in TESTED:
            judge = judge_for(course, person, True, known)
            found = search(judge, len(RANGES))
            if not found.fell:
                print(f"{course}, person {person}: no fall within the limits, after {found.tries} walks", flush=True)
                continue
            left = simpler(judge, found.point)
            left = left * edge(judge, left)
            draw = Draw(course, person, True, tuple(left), 5000)
            errors = ", ".join(f"{name} {draw.value(name):.3g} instead of {RANGES[name][1]:.3g}" for name, x in zip(RANGES, left) if x)
            fell, _, _, boards = walk(draw, known)
            ahead = warned(Watch(boards["r"]).low_toes(), fell)
            notice = "no warning" if ahead is None else f"the board could have warned {ahead:.1f} s before"
            # The same errors on other steps, to see whether it was bad luck.
            again = sum(judge_for(course, person, True, known, seed)(left)[0] for seed in range(6100, 6106))
            print(f"{course}, person {person}: falls with errors of size {draw.size():.2f}: {errors}. On {again} of 6 other stairs or grounds, too; {notice}", flush=True)


if __name__ == "__main__":
    main()
