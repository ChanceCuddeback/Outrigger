"""The fit check on a simulated person who sits, with a relaxed leg and the foot in the air."""

import mujoco
import numpy as np
from outrigger_python import Fit, Motor

from course.person import GRAVITY, SIDES, Body, Exo, beyond, model
from course.walk import DT, Sensors

RELAXED = (15.0, 1.0)  # N·m/rad and N·m·s/rad of a relaxed ankle. A guess


def check(exo=None, body=None, strongest=6.0, seconds=8.0, rounds=3, seed=0):
    """Slack in rad from one side to the other, stiffness in N·m/rad and friction in N·m, as the device finds them. `None` if it cannot."""
    exo, body, know = exo or Exo(), body or Body(), Sensors()
    m, random = model(body, exo, []), np.random.default_rng(seed)
    d, fit = mujoco.MjData(m), Fit(strongest, seconds)
    held = {"z": 1.5, "hip_r": np.radians(70), "hip_l": np.radians(70), "knee_r": np.radians(70), "knee_l": np.radians(70)}
    where, moves = {name: m.joint(name).qposadr[0] for name in ("ankle_r", "motor_r")}, {name: m.joint(name).dofadr[0] for name in ("ankle_r", "motor_r")}
    fixed = [m.joint(name).dofadr[0] for name in ("x", "z", "lean", *(f"{joint}_{s}" for s in SIDES for joint in ("hip", "knee")))]
    late, drive = [0.0] * round(exo.delay / DT), Motor(exo.air, exo.strength, exo.drag)
    offset = random.uniform(-1, 1) * np.radians(2)  # The IMUs do not agree with the encoder about 0.
    for n in range(round(rounds * seconds / DT)):
        for name, angle in held.items():
            d.qpos[m.joint(name).qposadr[0]] = angle
        d.qvel[fixed] = 0
        mujoco.mj_forward(m, d)
        ankle, motor = d.qpos[where["ankle_r"]], d.qpos[where["motor_r"]]
        torque = fit.torque(n * DT)
        fit.add(torque, -motor + random.normal(0, know.encoder_noise), ankle + offset + random.normal(0, 0.003))
        late.append(torque)
        over = beyond(ankle + motor, exo.slack)
        rate = d.qvel[moves["ankle_r"]] + d.qvel[moves["motor_r"]]
        cuff = exo.stiffness * over + (exo.damping * rate if over else 0.0)
        d.qfrc_applied[:] = 0
        pushed, m.dof_frictionloss[moves["motor_r"]] = drive.step(late.pop(0), d.qvel[moves["motor_r"]], DT)
        d.qfrc_applied[moves["motor_r"]] = pushed - cuff
        d.qfrc_applied[moves["ankle_r"]] = -cuff - RELAXED[0] * ankle - RELAXED[1] * d.qvel[moves["ankle_r"]]
        mujoco.mj_step(m, d)
    return fit.found
