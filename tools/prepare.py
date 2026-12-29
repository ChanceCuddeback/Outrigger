"""Turns the dataset of Camargo et al. (2021) into plain files that Rust can read.

    python tools/prepare.py <dataset> <output> [ABxx ...]

Needs Python 3.11 or newer with NumPy, pandas and SciPy, and no MATLAB. See README.md in this folder.
"""

import argparse
import io
import pathlib
import re
import sys

import numpy as np
import pandas as pd
import scipy.io

ACTIVITIES = ("treadmill", "levelground", "ramp", "stair")
SENSORS = ("imu", "ik", "id", "gcRight", "conditions")
IMU = [f"{part}_{kind}_{axis}" for part in ("foot", "shank") for kind in ("Gyro", "Accel") for axis in "XYZ"]
COLUMNS = ["time", *(name.lower() for name in IMU), "ankle", "ankle_torque", "stride", "since_toe_off", "speed"]
GRAVITY = 9.81
# Further than an ankle can go, in rad.
ANKLE = np.radians([-50, 40])


def read_table(path):
    """Reads the MATLAB table in a file.

    MATLAB hides the content of a table in a nameless variable. That one is a file of its own, with a short header.
    """
    # The nameless variable of the outer file holds the inner file, and again that of the inner one the content.
    hidden = "__function_workspace__"
    inner = scipy.io.loadmat(path)[hidden].tobytes()
    header = b" " * 116 + b"\0" * 8 + inner[:4]
    table = table_in(scipy.io.loadmat(io.BytesIO(header + inner[8:]))[hidden])
    if table is None:
        raise ValueError(f"{path}: found no table with a column Header")
    return table


def table_in(content):
    """A table is a list of names and a list of columns, somewhere between other lists."""
    lists = [cell for cell in cells(content) if cell.size]
    names = [[text(entry) for entry in cell.flat] for cell in lists if all(text(entry) for entry in cell.flat)]
    columns = [cell for cell in lists if all(is_numbers(entry) for entry in cell.flat)]
    for column in columns:
        for name in names:
            if len(name) == column.size and "Header" in name:
                return pd.DataFrame({n: np.asarray(c, float).ravel() for n, c in zip(name, column.flat)})
    return None


def cells(value):
    """All cell arrays in it, however deep."""
    if not isinstance(value, np.ndarray):
        return
    if value.dtype.names:
        for name in value.dtype.names:
            for entry in value[name].flat:
                yield from cells(entry)
    elif value.dtype == object:
        yield value
        for entry in value.flat:
            yield from cells(entry)


def text(value):
    """The text of a character array, or an empty one if it is something else."""
    if isinstance(value, np.ndarray) and value.dtype.kind == "U":
        return "".join(value.ravel())
    return ""


def is_numbers(value):
    return isinstance(value, np.ndarray) and value.dtype.kind in "fiu" and value.size > 1


def convert(tables):
    """One trial, from the tables of its sensors. `None` for a sensor without a file."""
    imu = tables["imu"]
    for name in ("Header", *IMU):
        if name not in imu:
            raise ValueError(f"imu has no column {name}")
    time = imu["Header"].to_numpy(float)
    out = {"time": time}
    out |= {name.lower(): imu[name].to_numpy(float) for name in IMU}
    for part in ("foot", "shank"):
        gyro, accel = ([f"{part}_{kind}_{axis}" for axis in "xyz"] for kind in ("gyro", "accel"))
        unit = accel_unit(part, *(np.stack([out[name] for name in names]) for names in (gyro, accel)))
        out |= {name: out[name] * unit for name in accel}

    out["ankle"] = np.radians(resample(tables, "ik", "ankle_angle_r", time))
    low, high = np.nanmin(out["ankle"], initial=0), np.nanmax(out["ankle"], initial=0)
    if low < ANKLE[0] or high > ANKLE[1]:
        raise ValueError(f"the ankle moves from {low:.2f} to {high:.2f} rad, so its unit is not degrees")
    out["ankle_torque"] = resample(tables, "id", "ankle_angle_r_moment", time)
    out["stride"] = resample(tables, "gcRight", "HeelStrike", time, latest=True) / 100
    out["since_toe_off"] = resample(tables, "gcRight", "ToeOff", time, latest=True) / 100
    out["speed"] = resample(tables, "conditions", "Speed", time)

    out = pd.DataFrame(out)[COLUMNS]
    inside = (time >= time[0] + 1 - 1e-6) & (time <= time[-1] - 1 + 1e-6)
    return out[inside].reset_index(drop=True)


def accel_unit(part, gyro, accel):
    """What to multiply with to get m/s²: while it hardly turns, it should feel gravity."""
    turning = np.linalg.norm(gyro, axis=0)
    still = turning <= np.nanquantile(turning, 0.05)
    felt = np.nanmedian(np.linalg.norm(accel[:, still], axis=0))
    for gravity in (1, GRAVITY):
        if abs(felt / gravity - 1) < 0.1:
            return GRAVITY / gravity
    raise ValueError(f"the accelerometer of the {part} reads {felt:.3g} at rest, neither 1 nor {GRAVITY}")


def resample(tables, sensor, column, time, latest=False):
    """The column at other times, and NaN where there is nothing.

    In between, it is on a line between both neighbors, or `latest`: what came last.
    """
    table = tables.get(sensor)
    if table is None:
        return np.full(len(time), np.nan)
    if column not in table:
        raise ValueError(f"{sensor} has no column {column}, only {', '.join(table)}")
    at, value = table["Header"].to_numpy(float), table[column].to_numpy(float)
    if not latest:
        return np.interp(time, at, value, left=np.nan, right=np.nan)
    index = np.searchsorted(at, time + 1e-6, side="right") - 1
    found = value[np.maximum(index, 0)]
    return np.where((index >= 0) & (time <= at[-1] + 1e-6), found, np.nan)


def trials(dataset, subjects):
    """Subject, activity, name and files of each trial. The case of file names varies in the dataset."""
    for imu in sorted(dataset.rglob("imu")):
        activity, subject = imu.parent, imu.parents[2].name
        if activity.name not in ACTIVITIES or not re.fullmatch(r"AB\d\d", subject):
            continue
        if subjects and subject not in subjects:
            continue
        there = {
            sensor: {file.name.lower(): file for file in (activity / sensor).glob("*.mat")} for sensor in SENSORS
        }
        for name, file in sorted(there["imu"].items()):
            yield subject, activity.name, file.stem, {sensor: there[sensor].get(name) for sensor in SENSORS}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("dataset", type=pathlib.Path)
    parser.add_argument("output", type=pathlib.Path)
    parser.add_argument("subjects", nargs="*", help="such as AB06; all of them if you name none")
    args = parser.parse_args()
    done, failed = 0, []
    for subject, activity, name, files in trials(args.dataset, args.subjects):
        try:
            out = convert({sensor: read_table(file) if file else None for sensor, file in files.items()})
        except Exception as error:  # One broken file must not stop the other thousand.
            failed.append(f"{subject}/{activity}/{name}: {error}")
            continue
        folder = args.output / subject / activity
        folder.mkdir(parents=True, exist_ok=True)
        out.to_csv(folder / f"{name}.csv", index=False, float_format="%.7g", na_rep="NaN")
        done += 1
    print(f"{done} trials converted, {len(failed)} failed")
    print(*failed, sep="\n", file=sys.stderr)
    return 1 if failed or not done else 0


if __name__ == "__main__":
    sys.exit(main())
