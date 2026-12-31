"""Breaks one sensor after another, on every ground, and looks whether the device lets go.

Run it with `python -m course.broken`. It takes about 5 minutes.
"""

import os
from multiprocessing import Pool

import numpy as np
from scipy.spatial.transform import Rotation

from course.compare import TORQUE
from course.exos import pjmc, reactive, readings, split
from course.learn import FILE
from course.people import TESTED, fit, run
from course.person import SIDES
from course.terrain import COURSES
from course.walk import DT, column

AT = 5.0  # s, when it breaks, on the right leg


def slips(imu, axis, degrees):
    turn = Rotation.from_rotvec(np.radians(degrees) * np.array(axis))
    return [*turn.apply(imu[:3]), *turn.apply(imu[3:])]


def faults(hinge):
    """What each fault makes of foot, shank, cells and encoder. `first` is what they were when it began."""
    return {
        "nothing": lambda f, s, c, e, first: (f, s, c, e),
        "toe cells dead": lambda f, s, c, e, first: (f, s, [*c[:5], 0, 0, 0], e),
        "heel cells dead": lambda f, s, c, e, first: (f, s, [0, 0, 0, *c[3:]], e),
        "insole stuck": lambda f, s, c, e, first: (f, s, first[2], e),
        "insole reads 0": lambda f, s, c, e, first: (f, s, [0.0] * len(c), e),
        "insole reads half": lambda f, s, c, e, first: (f, s, [x / 2 for x in c], e),
        "insole reads double": lambda f, s, c, e, first: (f, s, [x * 2 for x in c], e),
        "foot IMU slips 25°": lambda f, s, c, e, first: (slips(f, hinge[0], 25), s, c, e),
        "shank IMU slips 25°": lambda f, s, c, e, first: (f, slips(s, hinge[1], 25), c, e),
        "encoder slips 15°": lambda f, s, c, e, first: (f, s, c, e + np.radians(15)),
        "encoder stuck": lambda f, s, c, e, first: (f, s, c, first[3]),
        "foot IMU stuck": lambda f, s, c, e, first: (first[0], s, c, e),
        "insole unplugged": lambda f, s, c, e, first: (f, s, [float("nan")] * len(c), e),
    }


def judge(job):
    """For each fault: how long until it lets go in s, for which share of the rest, and how many N·m it pushes in the air. The
    last one is the same for PJMC, which has no such checks.
    """
    course, person = job
    walk, known = run(course, person), fit(person)
    log, _ = walk.go()
    rows, found = {side: readings(log, side) for side in SIDES}, {}
    air = column(log, "r_load") <= 0
    for name, change in faults(known["r"][0]).items():
        first = []

        def harm(side, time, *senses):
            if side != "r" or time < AT:
                return senses
            first.append(senses)
            return change(*senses, first[0])

        controllers, devices = reactive(walk, known, correction=np.loadtxt(FILE), harm=harm)
        other, broken = pjmc(walk, known, TORQUE * walk.weight)["r"], []
        sure, torque = [], []
        for i in range(len(log)):
            for side in SIDES:
                pushes = controllers[side](*split(rows[side][i]), DT)
                if side == "r" and i * DT >= AT:
                    sure.append(devices[side].sure)
                    torque.append(pushes)
            senses = split(rows["r"][i])
            pushes = other(*(change(*senses, first[0]) if first else senses), DT)
            if i * DT >= AT:
                broken.append(pushes)
        off = np.flatnonzero(~np.array(sure))
        found[name] = (off[0] * DT if len(off) else np.inf, len(off) / len(sure), *(np.sqrt(np.mean(np.array(t)[air[-len(t) :]] ** 2)) for t in (torque, broken)))
    return found


def main():
    with Pool(os.cpu_count()) as pool:
        all_ = pool.map(judge, [(course, person) for course in COURSES for person in TESTED], chunksize=1)
    print(f"{'':20s} noticed  after (middle, longest)  off  in the air (PJMC)")
    for name in all_[0]:
        after, off, air, other = np.array([found[name] for found in all_]).T
        seen = np.isfinite(after)
        times = f"{np.median(after[seen]):4.1f} s {after[seen].max():4.1f} s" if seen.any() else "-"
        print(f"{name:20s} {seen.mean():6.0%} {times:>18s} {off.mean():12.0%} {air.mean():6.1f} ({np.nanmean(other):.1f}) N·m")


if __name__ == "__main__":
    main()
