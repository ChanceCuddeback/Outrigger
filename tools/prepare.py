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
SENSORS = ("imu", "ik", "id", "gcRight", "conditions", "fp")
IMU = [f"{part}_{kind}_{axis}" for part in ("foot", "shank") for kind in ("Gyro", "Accel") for axis in "XYZ"]
COLUMNS = ["time", *(name.lower() for name in IMU), "ankle", "ankle_torque", "stride", "since_toe_off", "speed", "contact", "doing"]
GRAVITY = 9.81
# Further than an ankle can go, in rad. On ramps and stairs, AB06 gets to 47.5° with the toes up.
ANKLE = np.radians([-50, 50])
# All IMUs are strapped on alike, so toes up is a turn around their -y, on the foot and on the shank. So the ankle moves up if the one on the foot
# turns around -y, and if the one on the shank turns around +y. Checked with the markers of the cameras for AB07, 08, 09, 11 and 17.
LIFTS = {"foot": -1, "shank": 1}
# How much of the movement of the ankle the gyroscopes have to explain. Below that, the recordings do not fit together in time.
EXPLAINED = 0.6
# From this force on, in N, something touches a force plate, and above the second one, it carries a person.
TOUCH, CARRIES = 20, 300
# No leg turns one way this fast, in rad/s, and as fast the other way one reading later.
JUMP = 1.5


def read_table(path):
    """Reads the MATLAB table in a file.

    MATLAB hides the content of a table in a nameless variable. That one is a file of its own, with a short header.
    """
    # The nameless variable of the outer file holds the inner file, and again that of the inner one the content.
    hidden = "__function_workspace__"
    inner = scipy.io.loadmat(path)[hidden].tobytes()
    header = b" " * 116 + b"\0" * 8 + inner[:4]
    # More nameless variables may follow, and SciPy would only keep the last one. Each says its size behind its type.
    order = "little" if inner[2:4] == b"IM" else "big"
    end = 16 + int.from_bytes(inner[12:16], order)
    table = table_in(scipy.io.loadmat(io.BytesIO(header + inner[8:end]))[hidden])
    if table is None:
        raise ValueError(f"{path}: found no table with a column Header")
    return table


def table_in(content):
    """A table is a list of names and a list of columns, somewhere between other lists."""
    lists = [cell for cell in cells(content) if cell.size]
    names = [[text(entry) for entry in cell.flat] for cell in lists if all(text(entry) for entry in cell.flat)]
    columns = [cell for cell in lists if all(is_numbers(entry) or is_texts(entry) for entry in cell.flat)]
    for column in columns:
        for name in names:
            if len(name) == column.size and "Header" in name:
                return pd.DataFrame({n: values(c) for n, c in zip(name, column.flat)})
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


def is_texts(value):
    """A column of texts, such as what the person does at each moment."""
    return isinstance(value, np.ndarray) and value.dtype == object and value.size > 1 and all(map(text, value.flat))


def values(column):
    """A column of a table as plain numbers or texts."""
    if column.dtype == object:
        return [text(entry) for entry in column.flat]
    return np.asarray(column, float).ravel()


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
        raise ValueError(f"the ankle moves from {low:.2f} to {high:.2f} rad. Either its unit is not degrees, or the cameras lost it")
    for part, sign in signs(out).items():
        out |= {f"{part}_gyro_{axis}": sign * out[f"{part}_gyro_{axis}"] for axis in "xyz"}
    out["ankle_torque"] = resample(tables, "id", "ankle_angle_r_moment", time)
    out["stride"] = resample(tables, "gcRight", "HeelStrike", time, latest=True) / 100
    out["since_toe_off"] = resample(tables, "gcRight", "ToeOff", time, latest=True) / 100
    # On the treadmill, the lab has the speed of the belt. Elsewhere, it has what the person does, such as `walk`.
    conditions = tables.get("conditions")
    treadmill = conditions is not None and "Speed" in conditions
    out["speed"] = resample(tables, "conditions", "Speed", time) if treadmill else np.full(len(time), np.nan)
    out["contact"] = contacts(tables.get("fp"), tables.get("gcRight"), time)
    out["doing"] = doing(conditions, time)

    out = pd.DataFrame(out)[COLUMNS]
    inside = (time >= time[0] + 1 - 1e-6) & (time <= time[-1] - 1 + 1e-6)
    return out[inside].reset_index(drop=True)


def signs(out):
    """What to multiply each gyroscope with: -1 if it turns the wrong way, all three axes together.

    In some trials of the dataset the gyroscope of the shank does, and in some it changes its mind on the way. Those cannot be used. How the ankle
    moves tells which is which. Without that, nobody knows, and it stays as it is.
    """
    for part in LIFTS:
        gyro = np.stack([out[f"{part}_gyro_{axis}"] for axis in "xyz"])
        before, after = gyro[:, :-1], gyro[:, 1:]
        slower = np.minimum(np.linalg.norm(before, axis=0), np.linalg.norm(after, axis=0))
        jumps = (slower > JUMP) & (np.linalg.norm(before + after, axis=0) < 0.4 * slower)
        if jumps.any():
            raise ValueError(f"the gyroscope of the {part} changes its sign at {out['time'][np.argmax(jumps)]:.2f} s")
    rate = np.gradient(out["ankle"], out["time"])
    turns = np.stack([out[f"{part}_gyro_y"] for part in LIFTS] + [np.ones(len(rate))])
    known = np.isfinite(rate) & np.isfinite(turns).all(axis=0)
    if known.sum() < 100:
        return {}
    rate, turns = rate[known], turns[:, known]
    weights = np.linalg.lstsq(turns.T, rate, rcond=None)[0]
    explained = 1 - np.var(rate - weights @ turns) / np.var(rate)
    if explained < EXPLAINED:
        raise ValueError(f"the gyroscopes explain only {explained:.0%} of how the ankle moves, so they do not fit to the cameras")
    return {part: 1 if weight * lifts > 0 else -1 for (part, lifts), weight in zip(LIFTS.items(), weights)}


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


def contacts(plates, cycle, time):
    """1 where the right foot touches a force plate, and 0 elsewhere.

    A plate does not know whose foot it is. The other one lands about half a second later, so the right one is what comes close to a heel strike of
    the lab. Each plate has to be free for 50 ms before, loaded for 100 ms after, and carry a person in the end.
    """
    out = np.zeros(len(time), int)
    if plates is None or cycle is None:
        return out
    at, strikes = plates["Header"].to_numpy(float), cycle["HeelStrike"].to_numpy(float)
    strikes = cycle["Header"].to_numpy(float)[1:][np.diff(strikes) < -50]
    for name in plates:
        if not re.fullmatch(r"FP\d+_vy", name) or not len(strikes):
            continue
        force = plates[name].to_numpy(float)
        loaded = force > TOUCH
        for start in np.flatnonzero(loaded[1:] & ~loaded[:-1]) + 1:
            clean = start >= 50 and not loaded[start - 50 : start].any() and loaded[start : start + 100].all()
            near = np.abs(strikes - at[start]).min() < 0.3
            if clean and near and force[start : start + 400].max() > CARRIES and time[0] <= at[start] <= time[-1]:
                out[np.searchsorted(time, at[start])] = 1
    return out


def doing(conditions, time):
    """What the person does at other times, and an empty text where the lab does not say."""
    if conditions is None or "Label" not in conditions:
        return np.full(len(time), "")
    at, label = conditions["Header"].to_numpy(float), conditions["Label"].to_numpy(str)
    index = np.searchsorted(at, time + 1e-6, side="right") - 1
    found = label[np.maximum(index, 0)]
    return np.where((index >= 0) & (time <= at[-1] + 1e-6), found, "")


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
