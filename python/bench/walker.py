"""A walking person with an exoskeleton, simulated by MyoAssist as it is.

MyoAssist moves the muscles 100 times per second. In between, this reads two IMUs and sets the motor at every step of the physics,
500 times per second. Nothing of MyoAssist gets changed, only one of its methods is extended here.
"""

import dataclasses
import glob
import os
import pathlib
import sys

import mujoco
import numpy as np

HOME = pathlib.Path(os.environ.get("MYOASSIST", "../myoassist")).resolve()
sys.path.insert(0, str(HOME))
try:
    from ctrl_optim.ctrl.reflex.reflex_interface import myoLeg_reflex
except ImportError as error:
    sys.exit(f"Set MYOASSIST to the folder of https://github.com/neumovelab/myoassist ({error})")

GRAVITY = 9.81
# The foot is on the floor if the floor pushes harder than this, in N. Labs use the same.
TOUCH = 20.0
CALF = ("soleus_r", "gastroc_r")


@dataclasses.dataclass
class Device:
    """What the exoskeleton adds to the right leg. Its motor only pushes the toes down."""

    motor: float = 0.75  # kg on the shank, at the ankle: motor, its board and a bracket. A guess
    cuff: float = 0.25  # kg on the shank. A guess
    foot: float = 0.5  # kg on the foot. A guess
    strongest: float = 25.0  # N·m, the peak of the CubeMars AK80-8
    drag: float = 0.75  # N·m of friction in motor and gears if nothing makes up for it. From its datasheet
    delay: float = 0.004  # s from a reading until the motor pushes. A guess
    left: float = 0.0  # the weight of the left leg's device, as a share of the right one's. Its motor never runs


# What MyoAssist's tutorial has on both legs. Its muscles are tuned for that, and fall over with other weights.
TUTORIAL = Device(motor=0.325, cuff=0.09, foot=0.75, drag=0.0, left=1.0)


def between(one, other, share):
    """A device that is `share` of the way from one to the other."""
    mix = {}
    for field in dataclasses.fields(Device):
        a, b = getattr(one, field.name), getattr(other, field.name)
        mix[field.name] = a + (b - a) * share
    return Device(**mix)


@dataclasses.dataclass
class Sensor:
    """An IMU, about as good as an ST LSM6DSV with little filtering."""

    place: tuple  # m from the origin of the bone, in its axes
    turned: tuple  # how it is mounted: axis times angle in rad
    gyro_noise: float = 0.001  # rad/s. The datasheet says 2.8 mdps/√Hz
    accel_noise: float = 0.01  # m/s². 60 µg/√Hz
    gyro_offset: float = 0.01  # rad/s, in each axis
    range: float = 16 * GRAVITY  # m/s²

    def __post_init__(self):
        angle = np.linalg.norm(self.turned)
        quat, matrix = np.zeros(4), np.zeros(9)
        mujoco.mju_axisAngle2Quat(quat, np.array(self.turned, float) / max(angle, 1e-9), angle)
        mujoco.mju_quat2Mat(matrix, quat)
        self.matrix = matrix.reshape(3, 3)

    def read(self, model, data, bone, random):
        """Three rates in rad/s, and three pushes in m/s²."""
        speed, change = np.zeros(6), np.zeros(6)
        kind = mujoco.mjtObj.mjOBJ_XBODY
        mujoco.mj_objectVelocity(model, data, kind, bone, speed, 1)
        mujoco.mj_objectAcceleration(model, data, kind, bone, change, 1)
        turn, r = speed[:3], np.array(self.place)
        push = change[3:] + np.cross(change[:3], r) + np.cross(turn, np.cross(turn, r))
        gyro = self.matrix @ turn + self.gyro_offset + random.normal(0, self.gyro_noise, 3)
        accel = self.matrix @ push + random.normal(0, self.accel_noise, 3)
        return [*gyro, *np.clip(accel, -self.range, self.range)]


class Walker(myoLeg_reflex):
    """Walks with the reflexes of MyoAssist's tutorial, and wears a `Device` on the right leg."""

    def __init__(self, seconds, device=TUTORIAL, seed=0, numbers=None, sensors=True):
        found = glob.glob(str(HOME / "ctrl_optim/results/optim_results/tutorial_example/*BestLast.txt"))
        # 81 numbers say how strong each reflex is. Without IMUs, it runs about twice as fast.
        self.numbers = np.loadtxt(found[0]) if numbers is None else np.asarray(numbers)
        self.sensors = sensors
        super().__init__(
            seed=seed,
            mode="2D",
            sim_time=seconds,
            init_pose="walk_left",
            control_params=self.numbers,
            delayed=False,
            exo_bool=True,
            use_4param_spline=True,
            max_torque=0.0,
            leg_model="22",
            msk_key="myolegs22",
            device_key="Tutorial_L1",
        )
        self.random = np.random.default_rng(seed)
        self.device = device
        self.foot_imu = Sensor(place=(0.12, 0.05, 0.0), turned=(0.4, -1.1, 0.3))
        self.shank_imu = Sensor(place=(0.04, -0.2, 0.0), turned=(-0.7, 2.0, 0.5))
        # Called with foot, shank and s since the last reading. Gives N·m of push-off.
        self.controller = lambda foot, shank, seconds: 0.0
        self.log = []
        self.waiting = []
        # How active the calf muscles of the right leg are, 100 times per second, from 0 to 1.
        self.effort = []
        # The average of the squares of all muscles' activity, 100 times per second.
        self.muscles = []

        model, _ = self.physics()
        for side in "rl":
            carries = 1.0 if side == "r" else device.left
            for part, mass in (("actuator", self.device.motor), ("shin_cuff", self.device.cuff), ("foot_attachment", self.device.foot)):
                body = model.body(f"Tutorial_L1_{part}_{side}").id
                # MuJoCo does not allow exactly nothing.
                share = max(mass * carries, 1e-3) / model.body_mass[body]
                model.body_mass[body] *= share
                model.body_inertia[body] *= share
        mujoco.mj_setConst(model, mujoco.MjData(model))
        ankle = model.joint("ankle_angle_r")
        model.dof_frictionloss[ankle.dofadr[0]] += self.device.drag

    def physics(self):
        """The model and the state of MuJoCo itself."""
        model, data = self.env.sim.model.ptr, self.env.sim.data.ptr
        return getattr(model, "_model", model), getattr(data, "_data", data)

    def _step_env(self, muscles):
        model, data = self.physics()
        sim = self.env.sim
        seconds = model.opt.timestep
        sim.data.ctrl[:] = muscles
        right, left = (self.torque_dict[name][0] for name in ("Exo_R", "Exo_L"))
        sim.data.ctrl[left] = 0
        for _ in range(round(self.env.dt / seconds)):
            foot = shank = [0.0] * 6
            if self.sensors:
                mujoco.mj_rnePostConstraint(model, data)
                foot = self.foot_imu.read(model, data, model.body("calcn_r").id, self.random)
                shank = self.shank_imu.read(model, data, model.body("tibia_r").id, self.random)
            wanted = self.controller(foot, shank, seconds)
            self.waiting.append(wanted)
            late = round(self.device.delay / seconds)
            torque = self.waiting.pop(0) if len(self.waiting) > late else 0.0
            torque = min(max(torque, 0.0), self.device.strongest)
            # The motor of the model pushes with 100 N·m at -1.
            sim.data.ctrl[right] = -torque / model.actuator_gainprm[right][0]
            load = data.sensor("r_foot").data[0] + data.sensor("r_toes").data[0]
            other = data.sensor("l_foot").data[0] + data.sensor("l_toes").data[0]
            ankle = data.joint("ankle_angle_r")
            speed = data.joint("pelvis_tx").qvel[0]
            self.log.append((data.time, *foot, *shank, ankle.qpos[0], ankle.qvel[0], load, other, torque, wanted, speed))
            sim.advance(substeps=1, render=False)
        self.env.forward()
        calf = [data.act[model.actuator(name).actadr[0]] for name in CALF]
        self.effort.append(calf)
        self.muscles.append(np.mean(np.square(data.act)))

    def walk(self):
        """Walks until the time is over or it falls. Gives the log, and when it fell or `None`."""
        self.reset(self.numbers)
        self.log.clear()
        self.waiting.clear()
        self.effort.clear()
        self.muscles.clear()
        for _ in range(self.timestep_limit):
            _, _, fell = self.run_reflex_step_Cost()
            if fell:
                break
        log = np.array(self.log)
        return log, log[-1, 0] if fell else None


COLUMNS = [
    "time",
    *(f"{part}_{kind}_{axis}" for part in ("foot", "shank") for kind in ("gyro", "accel") for axis in "xyz"),
    *("ankle", "ankle_rate", "load", "other_load", "torque", "wanted", "speed"),
]


def column(log, name):
    return log[:, COLUMNS.index(name)]


def touches(time, load, shortest=0.1):
    """When a foot touched the floor, and when it left it, in s. It skips contacts and gaps shorter than `shortest`."""
    on = load > TOUCH
    edges = np.flatnonzero(np.diff(on.astype(int))) + 1
    kept = []
    for edge in edges:
        if kept and time[edge] - time[kept[-1]] < shortest:
            kept.pop()
        else:
            kept.append(edge)
    return time[[e for e in kept if on[e]]], time[[e for e in kept if not on[e]]]
