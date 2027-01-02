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
from outrigger_python import Motor

from bench.tired import Fatigue

HOME = pathlib.Path(os.environ.get("MYOASSIST", "../myoassist")).resolve()
sys.path.insert(0, str(HOME))
try:
    from ctrl_optim.ctrl.reflex.reflex_interface import myoLeg_reflex
except ImportError as error:
    sys.exit(f"Set MYOASSIST to the folder of https://github.com/neumovelab/myoassist ({error})")

GRAVITY = 9.81
# The foot is on the floor if the floor pushes harder than this, in N. Labs use the same.
TOUCH = 20.0
CALF = ("soleus", "gastroc")
SHIN = ("tibant", "edl")
SIDES = "rl"


@dataclasses.dataclass
class Device:
    """What the exoskeleton adds to a leg. The numbers are for one side.

    The motor is the one of `outrigger::motor`: it needs some ms for a new torque, and gets weaker when it is warm. Without a rotor it is a perfect one
    that does at once what it was told to, and only has the friction without a load. That is how it was until December 2026.
    """

    motor: float = 0.75  # kg on the shank, at the ankle: motor, its board and a bracket. A guess
    cuff: float = 0.25  # kg on the shank. A guess
    foot: float = 0.5  # kg on the foot. A guess
    strongest: float = 25.0  # N·m, the peak of the CubeMars AK80-8
    drag: float = 0.75  # N·m of friction in motor and gears without a load. From its datasheet
    rubs: float = 0.088  # more friction for each N·m that the motor makes. From its sister, see `outrigger_ankle::MOTOR`
    rotor: float = Motor().inertia  # kg·m² as felt at the ankle. From its datasheet
    delay: float = 0.004  # s from a reading until the motor pushes. A guess
    left: float = 1.0  # what the left leg's device has of the right one's weight and friction. 0 is a device for one leg


# What MyoAssist's tutorial has on both legs. Its muscles are tuned for that, and fall over with other weights.
TUTORIAL = Device(motor=0.325, cuff=0.09, foot=0.75, drag=0.0, rubs=0.0, rotor=0.0)

# Ours as it was until December 30, 2026: a perfect motor without a rotor. All `used_...` in `bench/walkers` learned with it and fall over with the other one,
# but for those with `lidar` or `strong` in their name.
BEFORE = Device(rotor=0.0, rubs=0.0)


def between(one, other, share):
    """A device that is `share` of the way from one to the other."""
    mix = {}
    for field in dataclasses.fields(Device):
        a, b = getattr(one, field.name), getattr(other, field.name)
        mix[field.name] = a + (b - a) * share
    return Device(**mix)


def cross(a, b):
    (a, b, c), (x, y, z) = a, b
    return np.array((b * z - c * y, c * x - a * z, a * y - b * x))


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
        turn = speed[:3]
        # Written out, because this runs 2000 times for each second.
        push = change[3:] + cross(change[:3], self.place) + cross(turn, cross(turn, self.place))
        noise = random.standard_normal(6)
        gyro = self.matrix @ turn + self.gyro_offset + self.gyro_noise * noise[:3]
        accel = self.matrix @ push + self.accel_noise * noise[3:]
        return [*gyro, *np.clip(accel, -self.range, self.range)]


# Where the force sensors of the insole are, in m in front of the ankle. As many as in the lab of Robert Gregg.
PLACES = np.linspace(-0.04, 0.19, 8)
# How far the ankle is in front of the origin of the heel bone, in m.
ANKLE = 0.0488
ENCODER_NOISE = 0.0005  # rad
# The foot as `outrigger` sees it, in m: heel, ball, where the toes push, and the height of the ankle. From the model.
SOLE = (-0.045, 0.135, 0.22, 0.0518)


class ForceSensors:
    """Cheap force sensors under a foot. Each one is off by up to 15 %, bends at high forces, and has noise. In any unit."""

    def __init__(self, random):
        self.gain = random.uniform(0.85, 1.15, len(PLACES))
        # Where the floor pushed last on foot and plate, in m in front of the ankle, and how hard, in N.
        self.pushes = []

    def read(self, model, data, side, random):
        heel, toes, plate = (model.body(f"{name}_{side}").id for name in ("calcn", "toes", "Tutorial_L1_foot_attachment"))
        cells, force = np.zeros(len(PLACES)), np.zeros(6)
        turn, origin = data.xmat[heel].reshape(3, 3), data.xpos[heel]
        self.pushes = []
        for i in range(data.ncon):
            contact = data.contact[i]
            bodies = model.geom_bodyid[contact.geom1], model.geom_bodyid[contact.geom2]
            if heel not in bodies and toes not in bodies and plate not in bodies:
                continue
            mujoco.mj_contactForce(model, data, i, force)
            if not 0 <= force[0] < 1e5:
                raise RuntimeError(f"a contact cannot push with {force[0]} N, so contacts and forces do not belong together")
            # Between two sensors, both feel a part of it.
            place = np.clip(turn[:, 0] @ (contact.pos - origin) - ANKLE, PLACES[0], PLACES[-1])
            self.pushes.append((turn[:, 0] @ (contact.pos - origin) - ANKLE, force[0]))
            if plate in bodies:
                # These cells lie below the foot, and not between foot and plate. So they miss a part, as they always did here.
                continue
            at = min(int((place - PLACES[0]) / (PLACES[1] - PLACES[0])), len(PLACES) - 2)
            share = (place - PLACES[at]) / (PLACES[1] - PLACES[0])
            cells[at] += force[0] * (1 - share)
            cells[at + 1] += force[0] * share
        cells = self.gain * cells / (1 + cells / 3000)
        return np.maximum(cells + random.normal(0, 3, len(cells)), 0).tolist()


class Walker(myoLeg_reflex):
    """Walks with the reflexes of MyoAssist's tutorial, and wears a `Device` on each leg."""

    def __init__(self, seconds, device=TUTORIAL, seed=0, numbers=None, sensors=True, slope=0.0, shin=1.0, weak_from=5.0, strength=1.0, tired=None):
        """`slope` is in degrees, and positive uphill. `shin` is how strong the muscles are that lift the toes of the right leg, as a share.

        With 0.1 or less, that is drop foot. They get weak after `weak_from` s, when the walk is steady and the devices trust their sensors.
        `strength` is the same for all muscles of both legs. With 0.5, they are as weak as in the sarcopenia of MyoSuite. `tired` is the share of each
        muscle that is tired from `weak_from` on, see `bench.tired`, one for all or one for each. Without it, nobody gets tired.
        """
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
        self.encoder_random = np.random.default_rng(seed + 1000)
        self.device = device
        # Mounted differently on each leg, because nobody straps them on the same way twice.
        self.imus = {
            "r": (Sensor(place=(0.12, 0.05, 0.0), turned=(0.4, -1.1, 0.3)), Sensor(place=(0.04, -0.2, 0.0), turned=(-0.7, 2.0, 0.5))),
            "l": (Sensor(place=(0.12, 0.05, 0.0), turned=(-0.3, 0.8, 0.1)), Sensor(place=(0.05, -0.18, 0.0), turned=(0.2, -0.4, 2.9))),
        }
        self.insoles = {side: ForceSensors(self.random) for side in SIDES}
        # What each motor did last, in N·m.
        self.pushed = {side: 0.0 for side in SIDES}
        # For each leg: called with foot, shank, insole and s since the last reading. Gives N·m that push the toes down.
        self.controllers = {}
        # The angle of each ankle in rad as the encoder of the motor reads it, for controllers that need it. The motor sits right on the
        # joint here, so there is no slack.
        self.encoders = {side: 0.0 for side in SIDES}
        # What a distance sensor beside the ball of each foot reads, in m, or `None`. The floor is flat here.
        self.distances = {side: None for side in SIDES}
        self.eyes = np.random.default_rng(seed + 2000)
        self.log = []
        # °C of the air, and of winding and housing of the motors when the walk begins.
        self.warm = (25.0, 25.0, 25.0)
        # How active the calf muscles of both legs are, 100 times per second, from 0 to 1.
        self.effort = []
        # The average of the squares of all muscles' activity, 100 times per second.
        self.muscles = []

        model, _ = self.physics()
        # Uphill, gravity also pulls back. That is the same as a tilted floor, and does not change how the feet touch it.
        model.opt.gravity[:] = [-GRAVITY * np.sin(np.radians(slope)), 0, -GRAVITY * np.cos(np.radians(slope))]
        for side in "rl":
            carries = 1.0 if side == "r" else device.left
            for part, mass in (("actuator", self.device.motor), ("shin_cuff", self.device.cuff), ("foot_attachment", self.device.foot)):
                body = model.body(f"Tutorial_L1_{part}_{side}").id
                # MuJoCo does not allow exactly nothing.
                share = max(mass * carries, 1e-3) / model.body_mass[body]
                model.body_mass[body] *= share
                model.body_inertia[body] *= share
            model.dof_armature[model.joint(f"ankle_angle_{side}").dofadr[0]] += device.rotor * carries
        mujoco.mj_setConst(model, mujoco.MjData(model))
        self.shin, self.weak_from, self.tired = shin, weak_from, tired
        self.pulls = np.flatnonzero(model.actuator_dyntype == mujoco.mjtDyn.mjDYN_MUSCLE)
        self.names = [model.actuator(i).name for i in self.pulls]
        # The third number is the strength. What the muscle does without being active stays.
        self.forces = model.actuator_gainprm[self.pulls, 2].copy()
        self.left = strength * np.where(np.isin(self.names, [f"{name}_r" for name in SHIN]), shin, 1.0)
        self.fatigue = None
        # The tutorial's motors only push the toes down. A motor that drives the ankle directly can lift them, too.
        self.lever = model.actuator_gear[:, 0].copy()
        for side in SIDES:
            model.actuator_ctrlrange[self.torque_dict[f"Exo_{side.upper()}"][0]] = [-1, 1]
        for side, carries in (("r", 1.0), ("l", device.left)):
            model.dof_frictionloss[model.joint(f"ankle_angle_{side}").dofadr[0]] += device.drag * carries

    def physics(self):
        """The model and the state of MuJoCo itself."""
        model, data = self.env.sim.model.ptr, self.env.sim.data.ptr
        return getattr(model, "_model", model), getattr(data, "_data", data)

    def imu_places(self):
        """Where the IMUs on foot and shank of each side are from the axis of the ankle, along their own axes, in m."""
        data, places = self.physics()[1], {}
        for side in SIDES:
            places[side] = []
            for sensor, bone in zip(self.imus[side], ("calcn", "tibia")):
                body = data.body(f"{bone}_{side}")
                ankle = body.xmat.reshape(3, 3).T @ (data.joint(f"ankle_angle_{side}").xanchor - body.xpos)
                places[side].append((sensor.matrix @ (np.array(sensor.place) - ankle)).tolist())
        return places

    def look(self, side):
        """100 times per second, 10 ms late, with 2 mm of noise and 2 % of missing readings, as in `course`."""
        far = self.sees(self.physics()[1], side)
        return max(far + self.eyes.normal(0, 0.002), 0.001) if far is not None and self.eyes.random() > 0.02 else None

    def sees(self, data, side):
        """How far it is from the distance sensor to the floor, in m, along the foot. `None` if that is too far."""
        axes = data.body(f"calcn_{side}").xmat.reshape(3, 3)
        heel, ball, tip, height = SOLE
        # 5 cm above the sole. The second axis of the bone points up.
        place = data.joint(f"ankle_angle_{side}").xanchor + axes @ [ball, 0.05 - height, 0]
        far = place[2] / axes[2, 1] if axes[2, 1] > 0.1 else np.inf
        return max(far, 0.001) if far < 1.3 else None

    def standing(self, side):
        """What foot, shank, insole and encoder read while the person stands upright on both feet, without noise."""
        model, _ = self.physics()
        data = mujoco.MjData(model)
        data.qpos[:] = model.qpos0
        mujoco.mj_forward(model, data)
        imus = []
        for sensor, bone in zip(self.imus[side], ("calcn", "tibia")):
            up = data.body(f"{bone}_{side}").xmat.reshape(3, 3).T @ [0, 0, GRAVITY]
            imus.append([*np.full(3, sensor.gyro_offset), *(sensor.matrix @ up)])
        # Half of the weight in the middle between heel and ball.
        half = self.weight() * GRAVITY / 2
        cells = np.interp(np.arange(len(PLACES)), [1, 2, 3, 4], [0.25, 0.25, 0.25, 0.25], left=0, right=0) * half
        return *imus, (self.insoles[side].gain * cells).tolist(), float(data.joint(f"ankle_angle_{side}").qpos[0])

    def weight(self):
        """Of the person with both devices, in kg."""
        return float(self.physics()[0].body_mass.sum())

    def foot(self, side="r"):
        """The foot with its shoe and the device: kg, how far its middle is in front of the ankle and above it in m, and kg·m² around the ankle."""
        model, _ = self.physics()
        data = mujoco.MjData(model)
        data.qpos[:] = model.qpos0
        mujoco.mj_forward(model, data)
        ankle, first = data.joint(f"ankle_angle_{side}"), model.joint(f"ankle_angle_{side}").bodyid[0]
        kg, middle, turns = 0.0, np.zeros(3), 0.0
        for body in range(model.nbody):
            above = body
            while above not in (0, first):
                above = model.body_parentid[above]
            if above != first:
                continue
            arm = data.xipos[body] - ankle.xanchor
            around = data.ximat[body].reshape(3, 3).T @ ankle.xaxis
            across = arm - ankle.xaxis * (ankle.xaxis @ arm)
            kg += model.body_mass[body]
            middle += model.body_mass[body] * arm
            turns += model.body_mass[body] * across @ across + model.body_inertia[body] @ around**2
        return float(kg), float(middle[0] / kg), float(middle[2] / kg), float(turns)

    def ankle_height(self):
        """How far the ankle is above the sole, in m."""
        model, _ = self.physics()
        data = mujoco.MjData(model)
        data.qpos[:] = model.qpos0
        mujoco.mj_forward(model, data)
        shape = model.geom("calcn_r_geom_1")
        first, count = model.mesh_vertadr[shape.dataid[0]], model.mesh_vertnum[shape.dataid[0]]
        corners = data.geom("calcn_r_geom_1").xmat.reshape(3, 3) @ model.mesh_vert[first : first + count].T
        return float(data.joint("ankle_angle_r").xanchor[2] - data.geom("calcn_r_geom_1").xpos[2] - corners[2].min())

    def _step_env(self, muscles):
        model, data = self.physics()
        sim = self.env.sim
        seconds = model.opt.timestep
        weak = data.time >= self.weak_from
        model.actuator_gainprm[self.pulls, 2] = self.forces * (self.left if weak else 1.0)
        if weak and self.tired is not None:
            self.fatigue = self.fatigue or Fatigue(self.names, self.tired)
            self.fatigue.work(muscles[self.pulls], data.act, self.env.dt)
            muscles = muscles.copy()
            muscles[self.pulls] = self.fatigue.allow(muscles[self.pulls])
        sim.data.ctrl[:] = muscles
        late = round(self.device.delay / seconds)
        for _ in range(round(self.env.dt / seconds)):
            row = [data.time, data.joint("pelvis_tx").qvel[0]]
            if self.sensors:
                # After a step, the contacts and their forces do not belong together anymore, and can be anything. So work them out
                # anew, without changing where the next step starts from.
                start = data.qacc_warmstart.copy()
                mujoco.mj_forward(model, data)
                data.qacc_warmstart[:] = start
                # MuJoCo damps the joints only after it has worked out how fast everything gets faster. For the light ankle, that is several times
                # too much. So take how the speeds really changed in the last step.
                if self.speeds is not None:
                    data.qacc[:] = (data.qvel - self.speeds) / seconds
                self.speeds = data.qvel.copy()
                mujoco.mj_rnePostConstraint(model, data)
            for side in SIDES:
                foot, shank, insole = [0.0] * 6, [0.0] * 6, [0.0] * len(PLACES)
                if self.sensors:
                    foot = self.imus[side][0].read(model, data, model.body(f"calcn_{side}").id, self.random)
                    shank = self.imus[side][1].read(model, data, model.body(f"tibia_{side}").id, self.random)
                    insole = self.insoles[side].read(model, data, side, self.random)
                self.encoders[side] = data.joint(f"ankle_angle_{side}").qpos[0] + self.encoder_random.normal(0, ENCODER_NOISE)
                if self.sensors and len(self.log) % 5 == 0:
                    self.distances[side], self.seen[side] = self.seen[side], self.look(side)
                controller = self.controllers.get(side)
                wanted = controller(foot, shank, insole, seconds) if controller else 0.0
                waiting = self.waiting[side]
                waiting.append(wanted)
                torque = waiting.pop(0) if len(waiting) > late else 0.0
                torque = min(max(torque, -self.device.strongest), self.device.strongest)
                motor = self.torque_dict[f"Exo_{side.upper()}"][0]
                ankle = data.joint(f"ankle_angle_{side}")
                if self.motors[side]:
                    # The torque pushes the toes down, and the angle grows when they go up.
                    torque, hold = self.motors[side].step(torque, -ankle.qvel[0], seconds)
                    at = model.joint(f"ankle_angle_{side}").dofadr[0]
                    model.dof_frictionloss[at] = hold
                    # MuJoCo has copied it twice already for the step that comes now.
                    kind = mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF
                    data.efc_frictionloss[(data.efc_type == kind) & (data.efc_id == at)] = hold
                    data.iefc_frictionloss[(data.iefc_type == kind) & (data.iefc_id == at)] = hold
                self.pushed[side] = torque
                # What the muscles did in the last step. Toes up is positive, for both.
                own = data.qfrc_actuator[model.joint(f"ankle_angle_{side}").dofadr[0]] - data.actuator_force[motor] * self.lever[motor]
                # The motor of the model pushes the toes down with 100 N·m at -1.
                sim.data.ctrl[motor] = -torque / model.actuator_gainprm[motor][0]
                load = data.sensor(f"{side}_foot").data[0] + data.sensor(f"{side}_toes").data[0]
                row += [*foot, *shank, *insole, ankle.qpos[0], ankle.qvel[0], load, torque, wanted, own]
            self.log.append(row)
            sim.advance(substeps=1, render=False)
        self.env.forward()
        self.effort.append([data.act[model.actuator(f"{name}_{side}").actadr[0]] for side in SIDES for name in CALF])
        self.muscles.append(np.mean(np.square(data.act)))

    def walk(self):
        """Walks until the time is over or it falls. Gives the log, and when it fell or `None`."""
        self.reset(self.numbers)
        self.log.clear()
        self.waiting = {side: [] for side in SIDES}
        device, (air, *hot) = self.device, self.warm
        self.motors = {
            side: Motor(air, sticks=device.drag * carries, rubs=device.rubs * carries, hot=hot) if device.rotor else None
            for side, carries in (("r", 1.0), ("l", device.left))
        }
        self.speeds = self.fatigue = None
        self.seen = {side: None for side in SIDES}
        self.effort.clear()
        self.muscles.clear()
        for _ in range(self.timestep_limit):
            _, _, fell = self.run_reflex_step_Cost()
            if fell:
                break
        log = np.array(self.log)
        return log, log[-1, 0] if fell else None


PARTS = [
    *(f"{part}_{kind}_{axis}" for part in ("foot", "shank") for kind in ("gyro", "accel") for axis in "xyz"),
    *(f"insole_{1000 * place:.0f}mm" for place in PLACES),
    *("ankle", "ankle_rate", "load", "torque", "wanted", "own"),
]
COLUMNS = ["time", "speed", *(f"{side}_{part}" for side in SIDES for part in PARTS)]


def person(model):
    """How heavy the person is without the device, in kg."""
    return sum(model.body_mass[i] for i in range(model.nbody) if not model.body(i).name.startswith("Tutorial"))


def column(log, name):
    return log[:, COLUMNS.index(name)]


def readings(log, side):
    """Foot and shank, six numbers each, and the insole, for every row."""
    start = COLUMNS.index(f"{side}_foot_gyro_x")
    return log[:, start : start + 6], log[:, start + 6 : start + 12], log[:, start + 12 : start + 12 + len(PLACES)]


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
