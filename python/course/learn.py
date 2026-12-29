"""Learns the correction of the torque, and shows what it is worth on people and grounds that it has never seen.

Run it with `python -m course.learn`. It takes about 10 minutes, and writes `correction.txt`.
"""

import os
import pathlib
from multiprocessing import Pool

import numpy as np
from outrigger_python import corrections

from course.exos import reactive, readings, split
from course.people import LEARNED, TESTED, fit, run
from course.person import SIDES
from course.terrain import COURSES
from course.walk import DT, column

FILE = pathlib.Path(__file__).with_name("correction.txt")
GROUNDS = ("level", "fast", "uphill", "downhill")
RIDGE = 0.01  # how much large numbers cost
MOST = (0.3, 0.1)  # the library allows no more: a share of the torque, and N·m/kg


def watch(job):
    """What physics alone says on one walk without help, the features, and the true torque of calf and motor. In N·m/kg."""
    course, person, seed = job
    walk = run(course, person, seed)
    log, _ = walk.go()
    controllers, devices = reactive(walk, fit(person))
    rows = {side: readings(log, side) for side in SIDES}
    truth = {side: (column(log, f"{side}_calf") + column(log, f"{side}_cuff")) / walk.weight for side in SIDES}
    out = []
    for i in range(len(log)):
        for side in SIDES:
            controllers[side](*split(rows[side][i]), DT)
            seen = devices[side].seen
            if i * DT > 2.8 and i % 5 == 0 and seen and seen[0] > 0.5:
                physics, features = corrections(seen, walk.body.ankle)
                out.append([physics, truth[side][i], *features])
    return np.array(out)


def main():
    learn = [(course, person, seed) for course in GROUNDS for person in LEARNED for seed in (0, 1)]
    test = [(course, person, 1) for course in COURSES for person in TESTED]
    with Pool(os.cpu_count()) as pool:
        tables = pool.map(watch, learn + test, chunksize=1)
    table = np.vstack(tables[: len(learn)])
    missing, features = table[:, 1] - table[:, 0], table[:, 2:]
    size = features.shape[1]
    numbers = np.linalg.solve(features.T @ features / len(table) + RIDGE * np.eye(size), features.T @ missing / len(table))
    np.savetxt(FILE, numbers[None], fmt="%.3f")
    print("error in N·m/kg on people it has never seen: physics alone, and with the correction")
    for course in COURSES:
        table = np.vstack([t for t, job in zip(tables[len(learn) :], test) if job[0] == course])
        most = MOST[0] * abs(table[:, 0]) + MOST[1]
        change = np.clip(table[:, 2:] @ numbers, -most, most)
        errors = [np.sqrt(np.mean((table[:, 1] - table[:, 0] - c) ** 2)) for c in (0, change)]
        print(f"{course:12s} {errors[0]:.3f} {errors[1]:.3f} {'' if course in GROUNDS else ' (ground never seen)'}")


if __name__ == "__main__":
    main()
