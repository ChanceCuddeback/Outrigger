"""How the walker of MyoSuite gets over hills and rough ground with the ankle device, and without it.

    python -m hills.compare                # 24 walks for each line
    python -m hills.compare 8 hills rough  # fewer, and only these grounds

Each walk begins a little differently, and has its own noise, errors of the sensors, and rough ground. The same number has the same start and ground in every line.
"""

import multiprocessing
import os
import sys

import numpy as np

from course.exos import PUSH
from course.person import SIDES
from hills.walker import END, NOTHING, Device, Walker, column, trained

# The device, whether its controller runs, and how strong the right shin is.
KINDS = {
    "no device": (NOTHING, False, 1.0),
    "motors off": (Device(), False, 1.0),
    "with help": (Device(), True, 1.0),
    "weak shin, motors off": (Device(), False, 0.1),
    "weak shin, with help": (Device(), True, 0.1),
}
SHAKE = 0.02  # rad
TOUCHES = 100.0  # N, from which on a foot carries
_policies = {}


def walk(job):
    ground, kind, seed = job
    if ground not in _policies:
        _policies[ground] = trained(ground)
    device, helps, shin = KINDS[kind]
    walker = Walker(_policies[ground], ground, device, seed, shin, SHAKE)
    if helps:
        walker.wear()
    log, fell = walker.walk()
    return judge(log, fell, walker.kg)


def judge(log, fell, kg):
    time = column(log, "time")
    late = time > 1.0  # until then, the push grows
    out = {"fell": fell, "way": column(log, "way")[-1], "sums": np.zeros(4), "gaps": [], "trust": np.nan, "most": 0.0}
    for side in SIDES:
        part = lambda name, side=side: column(log, f"{side}_{name}")[late]
        on = part("load") > TOUCHES
        torque, own = part("torque"), part("own")
        needs = np.maximum(torque - own, 0)
        push = np.maximum(torque, 0)
        out["sums"] += [push[on] @ push[on], push[on] @ needs[on], needs[on] @ needs[on], np.maximum(-own[on], 0) @ np.maximum(-own[on], 0) / kg**2 / max(on.sum(), 1)]
        # How far off the gap is that the lidar sees, in the air.
        air = part("load") == 0
        out["gaps"] += list(np.abs(part("seen") - part("gap"))[air])
        out["most"] = max([out["most"], *np.abs(torque)])
    out["trust"] = np.mean([column(log, f"{side}_trust")[late] for side in SIDES]) if late.any() else np.nan
    return out


def main():
    words = sys.argv[1:]
    count = int(words.pop(0)) if words and words[0].isdigit() else 24
    grounds = words or ["level", "hills", "rough"]
    for ground in grounds:
        trained(ground)  # so that not all processes download it at once
    jobs = [(ground, kind, seed) for ground in grounds for kind in KINDS for seed in range(count)]
    with multiprocessing.Pool(os.cpu_count()) as pool:
        found = dict(zip(jobs, pool.map(walk, jobs, chunksize=1)))
    print(f"{count} walks for each line. It asks for {PUSH:.0%} of the torque of the ankle. The way is {END} m, or 10 s.\n")
    print("| Ground | | Fell | How far, on average | Shape | Size | Gap is off by (middle, 9 of 10 below) | Trust | Most torque |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    for ground in grounds:
        for kind in KINDS:
            mine = [found[ground, kind, seed] for seed in range(count)]
            motor, both, needs, _ = sum(one["sums"] for one in mine)
            gaps = np.array([gap for one in mine for gap in one["gaps"]])
            gaps = gaps[np.isfinite(gaps)]
            helps = KINDS[kind][1] and motor > 0
            line = [
                f"{sum(one['fell'] is not None for one in mine)} of {count}",
                f"{np.mean([one['way'] for one in mine]):.1f} m",
                f"{both / np.sqrt(motor * needs):.2f}" if helps else "–",
                f"{both / needs / PUSH:.2f}" if helps else "–",
                "{:.0f}, {:.0f} mm".format(*1000 * np.percentile(gaps, [50, 90])) if helps and len(gaps) else "–",
                f"{np.nanmean([one['trust'] for one in mine]):.2f}" if helps else "–",
                f"{max(one['most'] for one in mine):.1f} N·m" if helps else "–",
            ]
            print(f"| {ground} | {kind} | " + " | ".join(line) + " |", flush=True)


if __name__ == "__main__":
    main()
