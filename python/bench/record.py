"""Records simulated walks as if they were people in a lab, in the format of tools/prepare.py.

    MYOASSIST=../../myoassist python -m bench.record ../data/simulated

Each leg counts as a person, because its IMUs sit differently. Each walker in `bench/walkers` is an activity, and `level` is called
`treadmill`. Then, in the main folder:

    cargo run --release --bin steps -- data/simulated    # how well steps and angles are found
    cargo run --release --bin shape -- data/simulated python/bench/shaping.txt    # finds the numbers of the energy shaping
"""

import multiprocessing
import pathlib
import sys

import numpy as np

from bench.walker import PLACES, SIDES, Device, Walker, column, person, readings, touches

SECONDS = 40
WALKERS = pathlib.Path(__file__).parent / "walkers"
SLOPES = {"up": 2.0, "down": -2.0}  # degrees


def share_since(time, events):
    """0 to 1 from one event to the next, and NaN before the first and after the last one."""
    index = np.searchsorted(events, time, side="right") - 1
    inside = (index >= 0) & (index < len(events) - 1)
    out = np.full(len(time), np.nan)
    start, end = events[index[inside]], events[index[inside] + 1]
    out[inside] = (time[inside] - start) / (end - start)
    return out


def record(job):
    path, folder = job
    task = path.stem
    walker = Walker(SECONDS, Device(), numbers=np.loadtxt(path), slope=SLOPES.get(task, 0.0))
    mass = person(walker.physics()[0])
    log, fell = walker.walk()
    time = column(log, "time")
    speed = np.convolve(column(log, "speed"), np.ones(500) / 500, "same")
    names = [f"{part}_{kind}_{axis}" for part in ("foot", "shank") for kind in ("gyro", "accel") for axis in "xyz"]
    names += [f"insole_{1000 * place:.0f}mm" for place in PLACES]
    header = ",".join(["time", *names, "ankle", "ankle_torque", "stride", "since_toe_off", "speed"])
    for side in SIDES:
        strikes, lifts = touches(time, column(log, f"{side}_load"))
        out = folder / {"r": "right", "l": "left"}[side] / ("treadmill" if task == "level" else task)
        out.mkdir(parents=True, exist_ok=True)
        columns = [
            *(time, *np.hstack(readings(log, side)).T, column(log, f"{side}_ankle"), column(log, f"{side}_own") / mass),
            *(share_since(time, strikes), share_since(time, lifts), speed),
        ]
        # Every second row, so 250 per second.
        np.savetxt(out / "walk.csv", np.stack(columns, 1)[::2], "%.7g", ",", header=header, comments="")
    return f"{task}: {time[-1]:.0f} s at {speed[len(speed) // 2 :].mean():.2f} m/s, {f'fell after {fell:.0f} s' if fell else 'did not fall'}"


def main():
    folder = pathlib.Path(sys.argv[1])
    with multiprocessing.Pool() as pool:
        for line in pool.imap(record, [(path, folder) for path in sorted(WALKERS.glob("*.txt")) if not path.stem.startswith("used")]):
            print(line, flush=True)


if __name__ == "__main__":
    main()
