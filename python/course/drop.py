"""Shows what holding up the toes does for a person with drop foot, and for a healthy one.

Run it with `python -m course.drop`, and names of courses if not all. All of them take about 15 minutes on one core.

The shin muscle of the right leg can only give 0.5 N·m here, which is less than the weight of the foot. In the air, the calf of that leg rests.
So the foot hangs and swings as gravity, the leg and the motor make it. This person does not change anything else. A real one often lifts the
knee higher, or swings the leg out.

All numbers are those of the right leg:

- *ankle* is its angle in the middle of the swing and just before the foot lands, in degrees. Toes up is positive.
- *toes* is how close the front half of the sole comes to the ground in the middle of the swing, in mm, on average and in the worst tenth of the steps.
- *ball lands* is how fast the ball of the foot goes down just before it touches the floor, in m/s. That is the slap.
- *push-off* is the work of calf and motor together that pushes the toes down, in J for each step.
"""

import dataclasses
import os
import sys
from multiprocessing import Pool

import mujoco
import numpy as np

from course.exos import lift_for, smooth_for
from course.people import PEOPLE, TESTED, fit
from course.person import SIDES
from course.terrain import COURSES
from course.walk import DT, STAND, Run, column

WEAK = 0.5  # N·m
# Whether the shin is weak, whether there are motors, and whether they lift the toes.
KINDS = {
    "healthy, no motors": (False, False, False),
    "healthy, only push": (False, True, False),
    "healthy, push and lift": (False, True, True),
    "drop foot, only push": (True, True, False),
    "drop foot, push and lift": (True, True, True),
}


def walk(course, person, weak, motors, lifts, known):
    body = dataclasses.replace(PEOPLE[person], shin=WEAK) if weak else PEOPLE[person]
    run = Run(COURSES[course](np.random.default_rng(100 + person)), body, seed=person)
    if motors:
        run.controllers, _ = smooth_for(run, known, lift=lift_for(run) if lifts else None)
    log, fell = run.go()
    return run, log, fell


def gaps(run, side="r"):
    """How far six points of the sole, from heel to ball, are above the ground, in m, for every moment of the walk."""
    model, data = run.model, mujoco.MjData(run.model)
    foot, below, hit = model.body(f"foot_{side}").id, np.array([0.0, 0.0, -1.0]), np.zeros(1, np.int32)
    found = np.full((len(run.poses), 6), np.nan)
    for row, pose in zip(found, run.poses):
        data.qpos[:] = pose
        mujoco.mj_kinematics(model, data)
        for i in range(6):
            place = data.geom(f"sole_{side}{i}").xpos
            far = mujoco.mj_ray(model, data, place, below, None, 1, foot, hit)
            # Only the ground counts, and not the other leg. The points are balls of 12 mm.
            if hit[0] >= 0 and model.geom_contype[hit[0]] == 2:
                row[i] = far - 0.012
    return found


def judge(job):
    course, person, kind, known = job
    run, log, fell = walk(course, person, *KINDS[kind], known)
    return {"fell": fell is not None, **look(run, log)}


def look(run, log):
    """What the right foot did in a walk."""
    sole, time = gaps(run), column(log, "time")
    angle, load, motor = np.degrees(column(log, "r_ankle")), column(log, "r_load"), column(log, "r_motor")
    calf = column(log, "r_calf")
    flies = ~run.plan.touch["r"][: len(log)].any(1)
    edges = np.flatnonzero(np.diff(flies.astype(int))) + 1
    steps = []
    for up, down in zip(edges[::2], edges[1::2]):
        if time[up] < STAND + 0.5 or down + 75 > len(log):
            continue
        at = lambda share: int(up + share * (down - up))
        ball = sole[:, 5]
        touch = down - 20 + np.argmax(np.r_[ball[down - 20 : down + 75] < 0.002, True])
        steps.append(
            {
                "middle": angle[at(0.5)],
                "lands": angle[down - 3],
                "toes": 1000 * np.nanmin(sole[at(0.25) : at(0.8), 3:]),
                "trips": (load[at(0.15) : at(0.85)] > 5).any(),
                "slap": np.max(-np.gradient(ball, DT)[max(touch - 8, 0) : touch + 1]),
                "lift": max(-motor[up:down].min(), 0.0),
            }
        )
    walks = time > STAND + 1
    push = np.maximum((calf + column(log, "r_cuff")) * -np.gradient(np.radians(angle), DT), 0)
    return {
        "steps": steps,
        "push": push[walks].sum() * DT / max(len(steps), 1),
        "effort": np.mean(np.maximum(calf, 0)[walks] ** 2),
        "warm": np.sqrt(np.mean(motor[walks] ** 2)),
    }


def main():
    courses = sys.argv[1:] or list(COURSES)
    jobs = [(course, person, kind) for course in courses for kind in KINDS for person in TESTED]
    with Pool(os.cpu_count()) as pool:
        known = dict(zip(TESTED, pool.map(fit, TESTED)))
        found = dict(zip(jobs, pool.map(judge, [(*job, known[job[1]]) for job in jobs], chunksize=1)))
    print("| Ground | Person and device | Falls | Steps that trip | Ankle: middle, landing | Toes: mean, worst tenth | Ball lands | Lift, at most | Push-off | Motor (RMS) |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    for course in courses:
        for kind in KINDS:
            mine = [found[course, person, kind] for person in TESTED]
            steps = [step for one in mine for step in one["steps"]]
            mean = {key: np.mean([step[key] for step in steps]) for key in steps[0]} if steps else dict.fromkeys(("middle", "lands", "toes", "trips", "slap", "lift"), np.nan)
            worst = np.percentile([step["toes"] for step in steps], 10) if steps else np.nan
            # After a fall, the work and the heat of the walk cannot be compared.
            whole = [one for one in mine if not one["fell"]]
            push, warm = (f"{np.mean([one[key] for one in whole]):.1f}" if whole else "–" for key in ("push", "warm"))
            print(
                f"| {course} | {kind} | {sum(one['fell'] for one in mine)} of {len(mine)} | {mean['trips']:.0%} | {mean['middle']:.0f}°, {mean['lands']:.0f}° "
                f"| {mean['toes']:.0f}, {worst:.0f} mm | {mean['slap']:.2f} m/s | {mean['lift']:.1f} N·m | {push} J | {warm} N·m |",
                flush=True,
            )


if __name__ == "__main__":
    main()
