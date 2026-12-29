"""Records MyoAssist's walker as if it were a person in a lab, in the format of tools/prepare.py.

    MYOASSIST=../../myoassist python -m bench.record ../data/simulated

Then `cargo run --release --bin steps -- data/simulated` says how well steps and the ankle's angle are found.
"""

import pathlib
import sys

import numpy as np

from bench.walker import COLUMNS, Walker, column, touches


def share_since(time, events):
    """0 to 1 from one event to the next, and NaN before the first and after the last one."""
    index = np.searchsorted(events, time, side="right") - 1
    inside = (index >= 0) & (index < len(events) - 1)
    out = np.full(len(time), np.nan)
    start, end = events[index[inside]], events[index[inside] + 1]
    out[inside] = (time[inside] - start) / (end - start)
    return out


def main():
    folder = pathlib.Path(sys.argv[1]) / "MYO1" / "treadmill"
    folder.mkdir(parents=True, exist_ok=True)
    log, fell = Walker(60).walk()
    time = column(log, "time")
    strikes, lifts = touches(time, column(log, "load"))
    names = COLUMNS[:13]
    speed = np.convolve(column(log, "speed"), np.ones(500) / 500, "same")
    rows = [*log[:, :13].T, column(log, "ankle"), 0 * time, share_since(time, strikes), share_since(time, lifts), speed]
    header = ",".join([*names, "ankle", "ankle_torque", "stride", "since_toe_off", "speed"])
    np.savetxt(folder / "walk.csv", np.stack(rows, 1), "%.7g", ",", header=header, comments="")
    print(f"{time[-1]:.1f} s, {len(strikes)} strikes of the right foot, {'fell' if fell else 'did not fall'}")


if __name__ == "__main__":
    main()
