"""How the simulated person walks with each controller on both legs, compared to motors that never push.

    MYOASSIST=../../myoassist python -m bench.compare            # on level ground
    MYOASSIST=../../myoassist python -m bench.compare slow fast  # for these walkers of bench/walkers
    MYOASSIST=../../myoassist python -m bench.compare --used     # for walkers that got used to each controller, see bench.tune

This shows whether a controller disturbs the walk, and which torque and heat the motors see. It cannot show how much a real person
would gain.
"""

import multiprocessing
import sys

import numpy as np

from bench.exos import fitting, put_on
from bench.record import SLOPES, WALKERS
from bench.walker import BEFORE, SIDES, Device, Walker, column, person, touches

SECONDS = 60
FRESH = {
    "motors off": ("timed", 0),
    "timed push, 10 N·m": ("timed", 10),
    "timed push, 20 N·m": ("timed", 20),
    "shaping, 5 %": ("shaping", 0.05),
    "shaping, 10 %": ("shaping", 0.10),
    "shaping, 15 %": ("shaping", 0.15),
    "with insole, 5 %": ("insole", 0.05),
    "with insole, 10 %": ("insole", 0.10),
    "with insole, 15 %": ("insole", 0.15),
    "PJMC": ("pjmc", 0.26),
    "reactive, 5 %": ("reactive", 0.05),
    "reactive, 10 %": ("reactive", 0.10),
    "reactive, 15 %": ("reactive", 0.15),
}
# With the walker that got used to each one, and with the device that they learned with.
USED = {
    "motors off": ("timed", 0, "used_off"),
    "timed push, 20 N·m": ("timed", 20, "used_timed"),
    "shaping, 15 %": ("shaping", 0.15, "used_shaping"),
    "with insole, 15 %": ("insole", 0.15, "used_insole"),
    "PJMC": ("pjmc", 0.26, "used_pjmc"),
    "reactive, 15 %": ("reactive", 0.15, "used_reactive"),
    # The same walker, but it got used to them in another way.
    "motors off, second": ("timed", 0, "used_off_2"),
    "shaping, 15 %, second": ("shaping", 0.15, "used_shaping_2"),
    "PJMC, second": ("pjmc", 0.26, "used_pjmc_2"),
    "reactive, 15 %, second": ("reactive", 0.15, "used_reactive_2"),
}


def trial(job):
    device, hinges, kind, amount, numbers, slope, seconds = job
    walker = Walker(seconds, device, numbers=numbers, slope=slope)
    put_on(walker, hinges, kind, amount)
    log, fell = walker.walk()
    time = column(log, "time")
    start = min(8, time[-1] / 2)
    late = time > start
    kg = person(walker.physics()[0])
    skip = len(walker.muscles) // 3
    speed = np.mean(column(log, "speed")[late])
    out = {
        "fell": fell,
        "speed": speed,
        "calf": np.mean(np.square(walker.effort)[skip:]),
        # Of all muscles, for each m.
        "effort": np.mean(walker.muscles[skip:]) / speed,
    }
    sides = []
    for side in SIDES:
        torque, own = column(log, f"{side}_torque"), column(log, f"{side}_own")
        strikes, _ = touches(time, column(log, f"{side}_load"))
        power = -torque * column(log, f"{side}_ankle_rate")
        # The highest torque of the calf in each step.
        peaks = [-own[(time >= a) & (time < b)].min() / kg for a, b in zip(strikes[:-1], strikes[1:]) if a > start]
        steps = max(np.sum(strikes > start), 1)
        # How much the push looks like what the ankle has to hold, calf and motor together. 1 is the same shape at any size.
        needs = np.maximum(torque - own, 0)[late]
        size = np.sqrt((torque[late] @ torque[late]) * (needs @ needs))
        sides.append(
            {
                "peak": np.abs(torque[late]).max(),
                "rms": np.sqrt(np.mean(torque[late] ** 2)),
                "gives": np.sum(np.maximum(power, 0)[late]) * 0.002 / steps,
                "takes": np.sum(np.maximum(-power, 0)[late]) * 0.002 / steps,
                "own": np.mean(peaks) if peaks else np.nan,
                "shape": torque[late] @ needs / size if size else 0.0,
            }
        )
    return out | {key: np.mean([side[key] for side in sides]) for key in sides[0]}


def table(title, names, results):
    print(f"\n{title}\n")
    print("| Controller | Falls | Speed | Highest torque | Average (RMS) | Shape | Gives, takes each step | Calf's own peak | Calf effort | All muscles |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    off = None
    for name, one in zip(names, results):
        off = off or one
        fell = f"after {one['fell']:.0f} s" if one["fell"] else f"not in {SECONDS} s"
        change = {key: 100 * (one[key] / off[key] - 1) for key in ("own", "calf", "effort")}
        print(
            f"| {name} | {fell} | {one['speed']:.2f} m/s | {one['peak']:.1f} N·m | {one['rms']:.1f} N·m "
            f"| {one['shape']:.2f} | {one['gives']:.1f} J, {one['takes']:.1f} J | {one['own']:.2f} N·m/kg ({change['own']:+.0f} %) "
            f"| {change['calf']:+.0f} % | {change['effort']:+.0f} % |",
            flush=True,
        )


def main():
    def load(name):
        return np.loadtxt(WALKERS / f"{name}.txt")

    hinges = fitting(load("level"), Device())
    with multiprocessing.Pool() as pool:
        if sys.argv[1:] == ["--used"]:
            jobs = [(BEFORE, hinges, kind, amount, load(walker), 0.0, SECONDS) for kind, amount, walker in USED.values()]
            table("level, after getting used to it", USED, pool.imap(trial, jobs))
            return
        for task in sys.argv[1:] or ["level"]:
            jobs = [(Device(), hinges, *help_, load(task), SLOPES.get(task, 0.0), SECONDS) for help_ in FRESH.values()]
            table(f"{task}, without getting used to it", FRESH, pool.imap(trial, jobs))


if __name__ == "__main__":
    main()
