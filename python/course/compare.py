"""Compares controllers on every ground, with people and grounds that nothing was learned from.

Run it with `python -m course.compare`, and names of courses if not all. All of them take about 20 minutes on two cores.

- *shape* says how much the torque of the motor looks like that of the ankle: 1 is the same shape at any size, and 0 has nothing to do with it.
  For a given heat of the motor, the effort of the calf falls with it.
- *misplaced* is the share of the push that comes in the air, or while the shin has to pull the toes up.
- *effort* is the average of the squared torque of the calf.

The person here makes the torque that is left, 50 ms later. So less effort is what this person is made to do. A real one may push more instead.
"""

import os
import sys
from multiprocessing import Pool

import numpy as np

from course.exos import SHARE, pjmc, reactive, rolling_for, smooth_for, timed
from course.learn import FILE
from course.people import TESTED, fit, run
from course.person import SIDES
from course.terrain import COURSES
from course.walk import STAND, column

KINDS = ("nothing", "PJMC", "timed", "physics", "reactive", "IMUs only", "with distance", "smooth", "all-knowing")
TORQUE = 0.26  # N·m/kg for PJMC and the timed push, so that the motors get about as warm as with the others


def control(walk, kind, known, share=SHARE):
    if kind == "PJMC":
        return pjmc(walk, known, TORQUE * walk.weight)
    if kind == "timed":
        return timed(walk, known, TORQUE * walk.weight)
    if kind == "physics":
        return reactive(walk, known, share)[0]
    if kind == "reactive":
        return reactive(walk, known, share, np.loadtxt(FILE))[0]
    if kind in ("IMUs only", "with distance"):
        return rolling_for(walk, known, share, sees=kind == "with distance")[0]
    if kind == "smooth":
        return smooth_for(walk, known, share)[0]
    if kind == "all-knowing":
        return {side: lambda *_, side=side: max(share * walk.true[side], 0.0) if walk.data.time > STAND else 0.0 for side in SIDES}
    return {}


def judge(job):
    course, person, kind, known = job
    walk = run(course, person)
    walk.controllers = control(walk, kind, known)
    log, fell = walk.go()
    walks = column(log, "time") > STAND + 1
    motor, cuff, calf, load = (np.concatenate([column(log, f"{s}_{part}")[walks] for s in SIDES]) for part in ("motor", "cuff", "calf", "load"))
    needs = np.maximum(calf + cuff, 0)
    size = np.sqrt((motor @ motor) * (needs @ needs))
    return {
        "fell": fell is not None,
        "shape": motor @ needs / size if size else 0.0,
        "misplaced": motor[(load <= 0) | (needs <= 0)].sum() / max(motor.sum(), 1e-9),
        "warm": np.sqrt(np.mean(motor**2)),
        "peak": np.percentile(calf, 99.5),
        "effort": np.mean(np.maximum(calf, 0) ** 2),
    }


def main():
    courses = sys.argv[1:] or list(COURSES)
    jobs = [(course, person, kind) for course in courses for kind in KINDS for person in TESTED]
    with Pool(os.cpu_count()) as pool:
        known = dict(zip(TESTED, pool.map(fit, TESTED)))
        found = dict(zip(jobs, pool.map(judge, [(*job, known[job[1]]) for job in jobs], chunksize=1)))
    print(f"{'':12s} {'':12s} fell shape misplaced  motor  calf peak effort")
    for course in courses:
        for kind in KINDS:
            mine, without = ([found[course, person, k] for person in TESTED] for k in (kind, "nothing"))
            mean = {key: np.mean([one[key] for one in mine]) for key in mine[0]}
            less = {key: np.mean([one[key] / other[key] - 1 for one, other in zip(mine, without)]) for key in ("peak", "effort")}
            print(
                f"{course:12s} {kind:12s} {sum(one['fell'] for one in mine):4d} {mean['shape']:5.2f} {mean['misplaced']:8.0%}"
                f" {mean['warm']:5.1f} N·m {less['peak']:+7.0%} {less['effort']:+6.0%}"
            )


if __name__ == "__main__":
    main()
