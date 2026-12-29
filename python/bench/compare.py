"""How the simulated person walks with each controller, compared to a device that never pushes.

    MYOASSIST=../../myoassist python -m bench.compare              # the light device of MyoAssist's tutorial, on both legs
    MYOASSIST=../../myoassist python -m bench.compare bench/ankle.txt  # ours, with a walker of `bench.tune`

The muscles do not learn to use the help. So this shows whether a controller disturbs the walk, and which torque and heat the motor
sees. It cannot show how much a real person would gain.
"""

import sys

import numpy as np
import outrigger_python as outrigger

from bench.walker import TUTORIAL, Device, Walker, column, touches

# Of the CubeMars AK80-8: 25 N·m at most, 10 N·m forever. The time to warm up is a guess, and so is the rate.
LIMITS = [25.0, 10.0, 20.0, 500.0]
SECONDS = 40
CONTROLLERS = {
    "rest": ("rest", []),
    "profile, 5 N·m": ("profile", [5.0, 0.5, 0.85, 0.95]),
    "profile, 10 N·m": ("profile", [10.0, 0.5, 0.85, 0.95]),
    "profile, 20 N·m": ("profile", [20.0, 0.5, 0.85, 0.95]),
    "follow, 20 N·m/rad": ("follow", [20.0, 0.0]),
    "follow, 40 N·m/rad": ("follow", [40.0, 0.0]),
    "follow, 60 N·m/rad": ("follow", [60.0, 0.0]),
}


def fitting(device=TUTORIAL, numbers=None, seconds=20):
    """Walks once without help, to find out how the IMUs sit."""
    log, _ = Walker(seconds, device, numbers=numbers).walk()
    fit = outrigger.Fitting()
    for row in log:
        fit.add(row[1:7].tolist(), row[7:13].tolist())
    hinge = fit.hinge()
    if hinge is None:
        raise RuntimeError("the walker did not walk well enough to find the hinge")
    return hinge


def trial(hinge, controller, device=TUTORIAL, numbers=None, seed=0, seconds=SECONDS):
    exo = outrigger.Exo(hinge, *controller, LIMITS)
    walker = Walker(seconds, device, seed, numbers)
    walker.controller = exo.step
    log, fell = walker.walk()
    time, torque = column(log, "time"), column(log, "torque")
    strikes, lifts = touches(time, column(log, "load"))
    # From each toe-off to the next strike. While the toes roll off, the contact flickers, and that is not the air.
    air = np.zeros(len(time), bool)
    for lift in lifts:
        air |= (time > lift) & (time < min(strikes[strikes > lift], default=lift))
    power = -torque * column(log, "ankle_rate")
    late = time > 5
    return {
        "fell": fell,
        "strikes": len(strikes),
        "speed": np.mean(column(log, "speed")[late]) if late.any() else np.nan,
        "peak": torque.max(),
        "rms": np.sqrt(np.mean(torque**2)),
        "air": torque[air].max(initial=0),
        "work": np.sum(np.maximum(power, 0)) * 0.002 / max(len(strikes), 1),
        "effort": np.mean(np.square(walker.effort)[len(walker.effort) // 8 :]) if walker.effort else np.nan,
    }


def main():
    device, numbers = (Device(), np.loadtxt(sys.argv[1])) if len(sys.argv) > 1 else (TUTORIAL, None)
    hinge = fitting(device, numbers)
    print("| Controller | Falls in 40 s | Steps | Speed | Peak torque | Average torque | Torque in the air | Work each step | Calf effort |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    rest = None
    for name, controller in CONTROLLERS.items():
        all_ = [trial(hinge, controller, device, numbers, seed) for seed in range(3)]
        mean = {key: np.nanmean([one[key] for one in all_]) for key in ("strikes", "speed", "peak", "rms", "air", "work", "effort")}
        rest = rest or mean
        falls = [f"{one['fell']:.0f} s" for one in all_ if one["fell"]]
        print(
            f"| {name} | {', '.join(falls) or 'none of 3'} | {mean['strikes']:.0f} | {mean['speed']:.2f} m/s | {mean['peak']:.1f} N·m "
            f"| {mean['rms']:.1f} N·m | {mean['air']:.1f} N·m | {mean['work']:.1f} J | {100 * (mean['effort'] / rest['effort'] - 1):+.0f} % |",
            flush=True,
        )


if __name__ == "__main__":
    main()
