"""Records what MyoAssist's walker does in Python, so that the tests can compare the one in Rust with it.

    MYOASSIST=../../myoassist python tools/record.py reference

It needs the same version of MuJoCo as the crate, 3.17.0, with dm_control 1.0.50, and the module of `../python`, which has the motor. The sensors are perfect here.
"""

import os
import pathlib
import sys

os.environ["MYOASSIST"] = str(pathlib.Path(os.environ["MYOASSIST"]).resolve())
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "python"))
import mujoco
import numpy as np

from bench import walker
from bench.walker import SIDES, TUTORIAL, Device, Walker, column

HOME = pathlib.Path(__file__).resolve().parents[2] / "python/bench/walkers"
out = pathlib.Path(sys.argv[1])
GROUPS = ["GLU", "HAM", "BFSH", "GAS", "SOL", "HFL", "RF", "VAS", "TA", "FDL", "EDL"]
LEG = ["load_ipsi", "load_contra", "phi_hip", "phi_knee", "phi_ankle", "phi_mtp", "dphi_hip", "dphi_knee", "F_GLU", "F_VAS", "F_SOL", "F_GAS", "F_HAM", "F_FDL"]


class Still:
    """No noise and no errors."""

    def standard_normal(self, n):
        return np.zeros(n)

    def normal(self, mean, spread, n=None):
        return mean if n is None else np.full(n, float(mean))

    def uniform(self, low, high, n):
        return np.ones(n)

    def random(self):
        return 1.0


def write(name, columns, rows):
    np.savetxt(out / name, rows, fmt="%.17g", delimiter=",", header=",".join(columns), comments="")


def perfect(person):
    person.random = person.encoder_random = person.eyes = Still()
    for pair in person.imus.values():
        for sensor in pair:
            sensor.gyro_offset = 0.0
    for insole in person.insoles.values():
        insole.gain = np.ones(len(walker.PLACES))


def reflexes(name, person, seconds):
    """What the reflexes sense, and what they do."""
    rows = []
    inner = person.ReflexCtrl.update

    def update(senses):
        body = senses["body"]
        row = [body["theta"], body["dtheta"], body["pelvis_pos"][0], body["pelvis_vel"][0]]
        for side in SIDES:
            leg = senses[f"{side}_leg"]
            row += [leg["talus_contra_pos"][0], leg["talus_contra_vel"][0], *(float(leg[key]) for key in LEG)]
        done = inner(senses)
        for side in SIDES:
            row += [float(done[f"{side}_leg"][group]) for group in GROUPS]
        rows.append(row)
        return done

    person.ReflexCtrl.update = update
    person.walk()
    columns = ["theta", "dtheta", "pelvis_x", "pelvis_vx"]
    columns += [f"{side}_{key}" for side in SIDES for key in ("talus_contra_x", "talus_contra_vx", *LEG)]
    columns += [f"{side}_stim_{group}" for side in SIDES for group in GROUPS]
    write(f"reflexes_{name}.csv", columns, rows[: round(seconds * 100)])


def states(name, person, seconds):
    """The whole state at each of the first steps of the muscles, beginning with the start."""
    model, data = person.physics()
    rows = []

    def look():
        rows.append([data.time, *data.qpos, *data.qvel, *data.act, *data.actuator_force, *data.ctrl])

    inner = person._step_env

    def step(muscles):
        if not rows:
            look()
        inner(muscles)
        look()

    person._step_env = step
    person.walk()
    columns = ["time", *(f"q{i}" for i in range(model.nq)), *(f"v{i}" for i in range(model.nv)), *(f"act{i}" for i in range(model.na))]
    columns += [f"force{i}" for i in range(model.nu)] + [f"ctrl{i}" for i in range(model.nu)]
    write(f"states_{name}.csv", columns, rows[: round(seconds * 100) + 1])


def sensor_states(person):
    """The state right before the sensors read it, at the first ten steps of the physics and at each fifth one after that. `row` counts the
    rows of `sensors_level.csv` from 0. Gives something to call after the walk.

    MuJoCo looks for the forces from `warm` on, and what it finds depends on that in the last digits. `change` is how the speeds changed in the last step, and
    `hold` the friction of the right and the left ankle.
    """
    model, data = person.physics()
    rows = []
    look = mujoco.mj_rnePostConstraint

    def looking(m, d):
        # The walker calls this once before each reading, and nothing else in here does.
        row = len(person.log)
        if row < 10 or (row < 250 and row % 5 == 0):
            if np.any(d.qfrc_applied) or np.any(d.xfrc_applied):
                raise RuntimeError("something else pushes, too")
            hold = [m.dof_frictionloss[m.joint(f"ankle_angle_{side}").dofadr[0]] for side in SIDES]
            rows.append([row, *d.qpos, *d.qvel, *d.act, *d.ctrl, *d.qacc_warmstart, *d.qacc, *hold])
        look(m, d)

    def taken():
        mujoco.mj_rnePostConstraint = look
        columns = ["row", *(f"q{i}" for i in range(model.nq)), *(f"v{i}" for i in range(model.nv)), *(f"act{i}" for i in range(model.na))]
        return columns + [f"ctrl{i}" for i in range(model.nu)] + [f"{name}{i}" for name in ("warm", "change") for i in range(model.nv)] + ["hold0", "hold1"], rows

    mujoco.mj_rnePostConstraint = looking
    return taken


WALKS = {"tutorial": (None, TUTORIAL, 0.0), "level": ("level", Device(), 0.0), "slow": ("slow", Device(), 0.0), "up": ("up", Device(), 2.0)}


def made(name, seconds, sensors=False):
    file, device, slope = WALKS[name]
    numbers = None if file is None else np.loadtxt(HOME / f"{file}.txt")
    return Walker(seconds, device, numbers=numbers, sensors=sensors, slope=slope)


if __name__ == "__main__":
    print("MuJoCo", mujoco.__version__)
    summary = []
    for name in WALKS:
        person = made(name, 20)
        log, fell = person.walk()
        time = column(log, "time")
        mean = lambda values: float(np.mean(values)) if len(values) else float("nan")
        summary.append([name, "" if fell is None else fell, mean(column(log, "speed")[time > 3]), mean(person.muscles[300:]), person.footstep["n"], person.weight()])
        reflexes(name, made(name, 4), 4)
        states(name, made(name, 1), 0.5)
    (out / "walks.csv").write_text("name,fell,speed,effort,footsteps,weight\n" + "".join(",".join(map(str, row)) + "\n" for row in summary), encoding="utf8")
    # The start of the tutorial's walk, with a push at both ankles that is known in advance: 10 N·m times a sine.
    person = made("level", 1, sensors=True)
    perfect(person)
    turns = {side: [0] for side in SIDES}

    def pushing(side):
        def push(foot, shank, insole, seconds):
            turns[side][0] += 1
            return 10.0 * np.sin(2 * np.pi * turns[side][0] * seconds)

        return push

    person.controllers = {side: pushing(side) for side in SIDES}
    rows = []
    keep = person._step_env

    def step(muscles):
        keep(muscles)
        rows.append([person.distances[side] if person.distances[side] is not None else float("nan") for side in SIDES])

    person._step_env = step
    taken = sensor_states(person)
    log, _ = person.walk()
    write("sensors_level.csv", walker.COLUMNS, log[:250])
    write("sensor_states_level.csv", *taken())
    write("distances_level.csv", ["r", "l"], rows[:50])
    still = person.standing("r")
    write("standing_level.csv", [f"foot{i}" for i in range(6)] + [f"shank{i}" for i in range(6)] + [f"cell{i}" for i in range(8)] + ["ankle", "ankle_height"], [[*still[0], *still[1], *still[2], still[3], person.ankle_height()]])
