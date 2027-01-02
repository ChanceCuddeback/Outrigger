"""Weak and tired people, with and without help.

    MYOASSIST=../../myoassist python -m bench.weak           # what happens when all muscles get weak or tired after 5 s
    MYOASSIST=../../myoassist python -m bench.weak --used    # the same for walkers that have learned to walk with a quarter of each muscle tired
    MYOASSIST=../../myoassist python -m bench.weak --hour    # how tired an hour of walking makes each muscle

The same walkers walk with the motors off and with the lidar controller. They wear the device both times. Each one gets weak at six different moments of
a step. That matters, because without errors of the sensors, two walks with the motors off would be the same.
"""

import multiprocessing
import sys

import numpy as np

from bench.exos import fitting, put_on
from bench.record import WALKERS
from bench.tired import Fatigue
from bench.walker import Device, Walker, column
from course.exos import PUSH

SECONDS, TRIES = 30, 6
WAYS = {
    "As strong as always": {},
    **{f"{100 * share:.0f} % strength": {"strength": share} for share in (0.9, 0.8, 0.7, 0.6, 0.5)},
    **{f"{100 * share:.0f} % tired": {"tired": share} for share in (0.2, 0.3, 0.4, 0.5)},
}
SETUPS = {
    "learned without help, off": ("level", "timed", 0),
    "first, off": ("used_strong", "timed", 0),
    "first, helped": ("used_strong", "lidar", PUSH),
    "second, off": ("used_strong_2", "timed", 0),
    "second, helped": ("used_strong_2", "lidar", PUSH),
}
# These have learned to walk while a quarter of each muscle is tired, see `--tired` of `bench.tune`.
USED = {
    "without help, first": ("used_tired", "timed", 0),
    "without help, second": ("used_tired_2", "timed", 0),
    "with help, first": ("used_tired_strong", "lidar", PUSH),
    "with help, second": ("used_tired_strong_2", "lidar", PUSH),
}
USED_WAYS = {"Not tired": {}, **{f"{100 * share:.0f} % tired": {"tired": share} for share in (0.25, 0.35, 0.45)}}


def begin(found):
    global HINGES
    HINGES = found


def trial(job):
    """When it fell or `None`, and after the change: how fast it is, the calf's effort, that of all muscles for each m, and the torque of the motor."""
    (walker, kind, amount), how, number = job
    since = 5 + 0.2 * number
    one = Walker(SECONDS, Device(), seed=number, numbers=np.loadtxt(WALKERS / f"{walker}.txt"), sensors=bool(amount), weak_from=since, **how)
    put_on(one, HINGES, kind, amount)
    log, fell = one.walk()
    late = column(log, "time") > since + 3
    if fell or not late.any():
        return fell, *[np.nan] * 4
    skip = round((since + 3) / one.env.dt)
    speed = column(log, "speed")[late].mean()
    motor = np.sqrt(np.mean([np.mean(column(log, f"{side}_torque")[late] ** 2) for side in "rl"]))
    return fell, speed, np.mean(np.square(one.effort)[skip:]), np.mean(one.muscles[skip:]) / speed, motor


def hour(job):
    """The tired share of each muscle after 10, 30 and 60 min of the same steps, and its highest activity."""
    walker, kind, amount = job
    one = Walker(20, Device(), numbers=np.loadtxt(WALKERS / f"{walker}.txt"), sensors=bool(amount))
    put_on(one, HINGES, kind, amount)
    asked, active, step = [], [], one._step_env

    def watch(muscles):
        asked.append(muscles[: len(one.names)].copy())
        step(muscles)
        active.append(one.physics()[1].act.copy())

    one._step_env = watch
    _, fell = one.walk()
    assert fell is None, walker
    half = len(asked) // 2
    asked, active = np.array(asked[half:]), np.array(active[half:])
    fatigue, after = Fatigue(one.names), []
    for moment in range(round(3600 / one.env.dt)):
        at = moment % len(asked)
        fatigue.work(asked[at], np.minimum(active[at], 1 - fatigue.tired), one.env.dt)
        if moment + 1 in [round(60 * minutes / one.env.dt) for minutes in (10, 30, 60)]:
            after.append(fatigue.tired.copy())
    return one.names, np.array(after), active.max(0)


def main():
    hinges = fitting(np.loadtxt(WALKERS / "level.txt"), Device())
    with multiprocessing.Pool(initializer=begin, initargs=(hinges,)) as pool:
        if sys.argv[1:] == ["--hour"]:
            for name, (names, after, most) in zip(SETUPS, pool.imap(hour, SETUPS.values())):
                print(f"\n{name}\n\n| Muscle, right leg | Highest activity | Tired after 10, 30, 60 min |\n| --- | --- | --- |")
                for i, muscle in enumerate(names):
                    if muscle.endswith("_r"):
                        print(f"| {muscle[:-2]} | {most[i]:.2f} | {', '.join(f'{100 * one[i]:.0f}' for one in after)} % |")
            return
        ways, setups = (USED_WAYS, USED) if sys.argv[1:] == ["--used"] else (WAYS, SETUPS)
        jobs = [(setup, how, number) for how in ways.values() for setup in setups.values() for number in range(TRIES)]
        found = pool.imap(trial, jobs)
        print("| Muscles | " + " | ".join(setups) + " |\n|" + " --- |" * (1 + len(setups)))
        for way in ways:
            cells = []
            for _ in setups:
                tries = np.array([next(found) for _ in range(TRIES)], float)
                falls = np.isfinite(tries[:, 0])
                cell = f"{falls.sum()} of {TRIES}"
                if falls.any():
                    cell += f", after {np.median(tries[falls, 0]):.0f} s"
                if not falls.all():
                    speed, calf, muscles, motor = np.nanmean(tries[~falls, 1:], 0)
                    cell += f"; {speed:.2f} m/s, calf {1000 * calf:.0f}, all {1000 * muscles:.1f}, motor {motor:.1f}"
                cells.append(cell)
            print(f"| {way} | " + " | ".join(cells) + " |", flush=True)


if __name__ == "__main__":
    main()
