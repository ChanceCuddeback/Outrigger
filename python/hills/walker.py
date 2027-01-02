"""A person with 80 muscles who walks over hills and rough ground, with the ankle device on both legs.

The person, the grounds and the muscles are those of [MyoSuite](https://github.com/MyoHub/myosuite) 3.2 as they are. A neural network that its makers have
trained moves the muscles 100 times per second. It knows nothing about the device, and does not get used to it.

Unlike the walkers of `bench` and `sim`, this one is free to fall to the side and to turn.

In the room, the person walks along -y. Everything of the device is forward, left and up, see `crates/ankle`.
"""

import copy
import dataclasses
import functools

import gymnasium
import mujoco
import myosuite  # noqa: F401, because it tells gymnasium about its grounds
import numpy as np
from course.exos import LOOK, NEED, NEUTRAL_WITH_LIDAR, PUSH, SNUG, WEAK_PUSH, cool, places_on_device, smooth
from course.lidar import OUTWARD, Lidar, ways
from course.person import BAR_IMU, PLATE_IMU, SIDES, from_ankle
from outrigger_python import Motor

GRAVITY = 9.81
GROUNDS = {"level": "myoLegWalk-v0", "hills": "myoLegHillyTerrainWalk-v0", "rough": "myoLegRoughTerrainWalk-v0", "stairs": "myoLegStairTerrainWalk-v0"}
DT = 0.002  # s between two readings of the controller. The physics takes two steps in that time
SHIN = ("tibant", "edl", "ehl")
# The ground is 12 m long and the person starts in its middle. Near the end, the walk is over, because behind it there is a cliff.
END = 5.5  # m
# What is forward, left and up, along the axes of the bones of the leg. These are x forward, y up and z to the right.
AXES = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]]).T
# The foot in m in front of the ankle: where heel and ball are, and how high the ankle is above the sole. From the shapes that touch the floor.
HEEL, BALL = -0.04, 0.13
STANDS, STEPS_IN = 2.0, 1.0  # s, see `Walker.wake`


@dataclasses.dataclass(frozen=True)
class Device:
    """What the device adds to each leg. The same as in `course` and `bench`. Nothing of it touches the floor."""

    motor: float = 0.75  # kg at the ankle, on the shank
    cuff: float = 0.25  # kg on the shank, 0.3 m above the ankle
    plate: float = 0.5  # kg under the foot
    rotor: bool = True  # whether there is a real motor with inertia and friction
    drag: float = 0.75  # N·m
    rubs: float = 0.088  # N·m for each N·m
    strongest: float = 25.0  # N·m
    delay: float = 0.004  # s


NOTHING = Device(motor=0.0, cuff=0.0, plate=0.0, rotor=False, drag=0.0, rubs=0.0)


def load_onto(model, body, kg, place):
    """Adds a small heavy thing to a body, at `place` in m along the axes of the body."""
    if kg == 0:
        return
    old, turn = model.body_mass[body], np.zeros(9)
    mujoco.mju_quat2Mat(turn, model.body_iquat[body])
    turn = turn.reshape(3, 3)
    tensor = turn @ np.diag(model.body_inertia[body]) @ turn.T
    middle = (old * model.body_ipos[body] + kg * np.asarray(place)) / (old + kg)
    for mass, at in ((old, model.body_ipos[body] - middle), (kg, np.asarray(place) - middle)):
        tensor = tensor + mass * (at @ at * np.eye(3) - np.outer(at, at))
    sizes, axes = np.linalg.eigh(tensor)
    if np.linalg.det(axes) < 0:
        axes[:, 0] *= -1
    mujoco.mju_mat2Quat(model.body_iquat[body], axes.ravel())
    model.body_mass[body], model.body_ipos[body], model.body_inertia[body] = old + kg, middle, sizes


class Walker:
    """One walk. `policy` gets what MyoSuite's walker feels, and gives how active each muscle should be.

    `shin` is how strong the muscles are that lift the toes of the right leg, as a share. `shake` is by how much in rad each joint is off at the start, so that no two walks are
    the same. `seed` is for that, for the rough ground and for the noise of the sensors.
    """

    def __init__(self, policy, ground="level", device=NOTHING, seed=0, shin=1.0, shake=0.0):
        self.policy, self.ground, self.device = policy, ground, device
        self.env = gymnasium.make(GROUNDS[ground]).unwrapped
        self.env._step_physics = self._physics
        self.model, self.data = self.env.model, self.env.data
        model = self.model
        self.kg = float(model.body_mass.sum())  # without the device
        self.ankle = {side: model.joint(f"ankle_angle_{side}") for side in SIDES}
        self.at = {side: int(self.ankle[side].dofadr[0]) for side in SIDES}
        self.bones = {side: (model.body(f"calcn_{side}").id, model.body(f"tibia_{side}").id) for side in SIDES}
        self.feet = {body: side for side in SIDES for body in (model.body(f"calcn_{side}").id, model.body(f"toes_{side}").id)}

        # Where the ankle is, along the axes of each bone. That of the foot can also tilt sideways in front of it, so this is where it is while it does not.
        rest = mujoco.MjData(model)
        rest.qpos[:] = model.key_qpos[0]
        mujoco.mj_forward(model, rest)
        self.axis = {side: [self.place(rest, body, rest.joint(f"ankle_angle_{side}").xanchor) for body in self.bones[side]] for side in SIDES}
        self.sole = self.find_sole(rest)
        joint = lambda name: rest.joint(f"{name}_r").xanchor
        # With a straight knee, from the hip to the floor.
        self.leg = float(np.linalg.norm(joint("hip_flexion") - joint("knee_angle")) + np.linalg.norm(joint("knee_angle") - joint("ankle_angle")) + self.sole)
        for side in SIDES:
            foot, shank = self.bones[side]
            load_onto(model, foot, device.plate, self.axis[side][0] + AXES @ [0.06, 0, -self.sole])
            load_onto(model, shank, device.motor, self.axis[side][1] + AXES @ [0, OUTWARD[side] * from_ankle("lidar")[1], 0])
            load_onto(model, shank, device.cuff, self.axis[side][1] + AXES @ [0, 0, 0.3])
            if device.rotor:
                model.dof_armature[self.at[side]] += Motor().inertia
            model.dof_frictionloss[self.at[side]] += device.drag
        for name in SHIN:
            # How strong it is. What it does without being active stays.
            model.actuator_gainprm[model.actuator(f"{name}_r").id, 2] *= shin
        if device != NOTHING:
            # This also changes the order in which MuJoCo looks for contacts. So without a device, leave everything as it was.
            mujoco.mj_setConst(model, mujoco.MjData(model))

        self.random = np.random.default_rng(seed)
        self.offsets = self.random.uniform(-0.01, 0.01, (2, 2, 3))  # rad/s, of the gyroscopes
        self.eyes, self.lidar = {}, Lidar()
        self.controllers, self.devices, self.log = {}, {}, []
        self.pushed, self.wanted = dict.fromkeys(SIDES, 0.0), dict.fromkeys(SIDES, 0.0)
        self.motors = {side: Motor(25.0, sticks=device.drag, rubs=device.rubs) if device.rotor else None for side in SIDES}
        self.waits, self.speeds, self.count = {side: [] for side in SIDES}, None, 0
        self.every = round(DT / model.opt.timestep)
        self.obs, _ = self.env.reset(seed=seed)
        if shake:
            joints = [model.joint(f"{name}_{side}").qposadr[0] for side in SIDES for name in ("hip_flexion", "hip_adduction", "ankle_angle")]
            self.data.qpos[joints] += self.random.normal(0, shake, len(joints))
            mujoco.mj_forward(model, self.data)
            self.obs = self.env._obs_dict_to_vec(self.env._get_obs_dict(self.env._accessor)).astype(np.float32)

    @staticmethod
    def place(data, body, point):
        return data.xmat[body].reshape(3, 3).T @ (point - data.xpos[body])

    def find_sole(self, data):
        """How far the ankle is above the lowest point of the foot, in m, if the foot is level."""
        foot = self.bones["r"][0]
        up = data.xmat[foot].reshape(3, 3)[:, 1]
        lowest = np.inf
        for geom in range(self.model.ngeom):
            if self.model.geom_bodyid[geom] != foot or not self.model.geom_contype[geom]:
                continue
            size, turn = self.model.geom_size[geom], data.geom_xmat[geom].reshape(3, 3)
            # A capsule is as thick as its first size, and half as long as the second. An ellipsoid has three.
            capsule = self.model.geom_type[geom] == mujoco.mjtGeom.mjGEOM_CAPSULE
            reach = size[0] + size[1] * abs(turn[:, 2] @ up) if capsule else np.linalg.norm(size * (turn.T @ up))
            lowest = min(lowest, (data.geom_xpos[geom] - data.xpos[foot]) @ up - reach)
        return float(self.axis["r"][0][1] - lowest)

    # What the device feels

    def imu(self, model, data, side, part):
        """Part 0 is the one on the plate, and 1 that on the bar: three rates in rad/s, and three pushes in m/s², forward, left and up."""
        forward, out, up = (PLATE_IMU, BAR_IMU)[part]
        body = self.bones[side][part]
        place = self.axis[side][part] + AXES @ [forward, OUTWARD[side] * out, up]
        speed, change = np.zeros(6), np.zeros(6)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_XBODY, body, speed, 1)
        mujoco.mj_objectAcceleration(model, data, mujoco.mjtObj.mjOBJ_XBODY, body, change, 1)
        turn = speed[:3]
        push = change[3:] + np.cross(change[:3], place) + np.cross(turn, np.cross(turn, place))
        gyro = AXES.T @ turn + self.offsets[SIDES.index(side), part] + self.random.normal(0, 0.002, 3)
        accel = AXES.T @ push + self.random.normal(0, 0.02, 3)
        return [*gyro, *np.clip(accel, -16 * GRAVITY, 16 * GRAVITY)]

    def cast(self, model, data, side):
        """What each zone of the lidar on the bar hits: how far it is in m, or -1, and where that is from the ankle, forward, outward and up along the bar."""
        forward, out, up = from_ankle("lidar")
        shank, mirror = self.bones[side][1], np.array([1, OUTWARD[side], 1])
        turn, looks = data.xmat[shank].reshape(3, 3) @ AXES, ways(self.lidar)
        start = np.array([forward, out, up])
        eye = data.joint(f"ankle_angle_{side}").xanchor + turn @ (start * mirror)
        far, hits = np.zeros(len(looks)), np.zeros(len(looks), np.int32)
        # The bar is on the outside, so nothing of the own shank is in the way.
        mujoco.mj_multiRay(model, data, pnt=eye, vec=((looks * mirror) @ turn.T).ravel(), geomgroup=None, flg_static=1, bodyexclude=shank, geomid=hits, dist=far, normal=None, nray=len(looks), cutoff=self.lidar.most)
        return far, start + far[:, None] * looks

    def see(self, model, data, side):
        """Takes a picture every 33 ms, and gives it to the device when it arrives, 34 ms later."""
        eye, lidar = self.eyes[side], self.lidar
        if eye["count"] % round(lidar.every / DT) == 0:
            far, _ = self.cast(model, data, side)
            good = (far > lidar.least) & (far < lidar.most) & (self.random.random(len(far)) > lidar.misses)
            far = eye["gain"] * far[good] + self.random.normal(0, lidar.noise, good.sum())
            forward, _, up = from_ankle("lidar")
            eye["waits"].append((eye["count"] + round(lidar.delay / DT), np.array([forward, up]) + far[:, None] * ways(lidar)[good][:, [0, 2]]))
        if eye["waits"] and eye["waits"][0][0] <= eye["count"]:
            self.devices[side].see(eye["waits"].pop(0)[1].tolist(), round(lidar.delay / DT))
        eye["count"] += 1

    def ask(self, model, data, side):
        """One moment of a controller. Gives N·m that push the toes down."""
        encoder = float(data.joint(f"ankle_angle_{side}").qpos[0]) + self.random.normal(0, 0.0005)
        torque = self.controllers[side](self.imu(model, data, side, 0), self.imu(model, data, side, 1), None, encoder, DT)
        if self.eyes:
            self.see(model, data, side)
        return torque

    # The device

    def foot(self, side="r"):
        """The foot with plate and rotor: kg, how far its middle is in front of the ankle and above it in m, and kg·m² around the ankle."""
        model, kg, middle, turns = self.model, 0.0, np.zeros(3), 0.0
        axis = self.axis[side][0]
        heel, toes = (model.body(f"{name}_{side}").id for name in ("calcn", "toes"))
        for body in (heel, toes):
            # The toes have the axes of the foot while they are straight.
            arm = model.body_ipos[body] + (model.body_pos[toes] if body == toes else 0) - axis
            turn = np.zeros(9)
            mujoco.mju_quat2Mat(turn, model.body_iquat[body])
            around = turn.reshape(3, 3)[2]
            kg += model.body_mass[body]
            middle += model.body_mass[body] * arm
            turns += model.body_mass[body] * (arm[0] ** 2 + arm[1] ** 2) + model.body_inertia[body] @ around**2
        return [float(kg), float(middle[0] / kg), float(middle[1] / kg), float(turns + model.dof_armature[self.at[side]])]

    def wear(self, share=PUSH, weak=False):
        """Puts the controller of the ankle device on both legs, with its lidar, as `bench` does it. `share` is that of the torque of the ankle. `weak` tells it
        from the start that the person has drop foot.
        """
        added = 2 * (self.device.motor + self.device.cuff + self.device.plate)
        # Nobody has to walk first to find out how the IMUs sit, because both have the axes of the device.
        hinge = [[0.0, -1.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, 1.0]]
        nothing = dict.fromkeys(SIDES)
        both, self.devices = smooth(
            [self.kg + added, self.leg, share, SNUG],
            [HEEL, BALL, self.sole],
            {side: hinge for side in SIDES},
            nothing,
            lift=[1.0, *self.foot(), NEUTRAL_WITH_LIDAR, 0.15, 12.0],
            need=[*NEED[:2], float(weak)],
            look=LOOK,
            sight=[PLATE_IMU[0], PLATE_IMU[2], self.lidar.begins],
            places=places_on_device(),
        )
        for device in self.devices.values():
            device.spare(WEAK_PUSH)
        self.controllers = cool(both, self.devices, lambda: self.motors)
        self.eyes = {
            side: {"count": number, "waits": [], "gain": 1 + self.random.uniform(-1, 1) * self.lidar.error} for number, side in enumerate(SIDES)
        }
        self.wake()

    def wake(self):
        """The person stands still for 2 s first, so that the devices know where 0 is. MyoSuite begins in the middle of a step. So the sensors then see one
        second in which the body moves smoothly from standing into that pose, on level ground. The simulation itself only begins after that, as always.
        """
        model, first = copy.copy(self.model), self.data.qpos.copy()
        model.hfield_data[:] = 0
        shown, start, way = mujoco.MjData(model), model.key_qpos[0].copy(), np.zeros(model.nv)
        # Standing on the floor, one step behind.
        shown.qpos[:] = start
        mujoco.mj_forward(model, shown)
        # MyoSuite's pose has the toes up by 1.3°.
        for side in SIDES:
            start[self.ankle[side].qposadr[0]] -= np.arcsin(shown.xmat[self.bones[side][0]].reshape(3, 3)[2, 0])
        start[2] += self.sole - shown.joint("ankle_angle_r").xanchor[2]
        start[1] = first[1] + 0.6
        first[2] -= self.height(*first[:2])
        mujoco.mj_differentiatePos(model, way, 1.0, start, first)
        speed, steps = self.data.qvel * STEPS_IN, round(STEPS_IN / DT)
        # The one curve of fifth order that begins at rest and ends with this speed, without a push at both ends.
        curve = [10 * way - 4 * speed, -15 * way + 7 * speed, 6 * way - 3 * speed]
        for n in range(-round(STANDS / DT), steps):
            s = max(n + 1, 0) / steps
            shown.qpos[:] = start
            mujoco.mj_integratePos(model, shown.qpos, sum(c * s**k for c, k in zip(curve, (3, 4, 5))), 1.0)
            shown.qvel[:] = sum(k * c * s ** (k - 1) for c, k in zip(curve, (3, 4, 5))) / STEPS_IN
            mujoco.mj_fwdPosition(model, shown)
            mujoco.mj_fwdVelocity(model, shown)
            shown.qacc[:] = sum(k * (k - 1) * c * s ** (k - 2) for c, k in zip(curve, (3, 4, 5))) / STEPS_IN**2
            mujoco.mj_rnePostConstraint(model, shown)
            for side in SIDES:
                self.ask(model, shown, side)

    def height(self, x, y):
        """How high the ground is there, in m."""
        down = np.array([0.0, 0.0, -1.0])
        far = mujoco.mj_rayHfield(self.model, self.data, self.model.geom("terrain").id, np.array([x, y, 5.0]), down, None)
        return max(5.0 - far, 0.0) if far >= 0 else 0.0

    def gap(self, side):
        """How far the ball of the foot is above the ground, in m, in truth."""
        foot = self.bones[side][0]
        x, y, z = self.data.joint(f"ankle_angle_{side}").xanchor + self.data.xmat[foot].reshape(3, 3) @ AXES @ [BALL, 0, -self.sole]
        return z - self.height(x, y)

    def _physics(self, nstep=None):
        """Takes the place of a method of MyoSuite that does the same without a device."""
        model, data, device = self.model, self.data, self.device
        for _ in range(nstep or self.env.frame_skip):
            if self.count % self.every == 0:
                before = None
                if self.controllers:
                    # So that all places and speeds are those of now. The next step works them out again, so that changes nothing.
                    mujoco.mj_fwdPosition(model, data)
                    mujoco.mj_fwdVelocity(model, data)
                    if self.speeds is not None:
                        # MuJoCo damps the joints after it has worked out how fast everything gets faster. So take how the speeds really changed.
                        data.qacc[:] = (data.qvel - self.speeds) / model.opt.timestep
                    mujoco.mj_rnePostConstraint(model, data)
                    before = [self.gap(side) for side in SIDES]
                    # A full push in the first step throws the person.
                    self.wanted = {side: min(data.time, 1.0) * self.ask(model, data, side) for side in SIDES}
            for side in SIDES:
                self.waits[side].append(self.wanted[side])
                late = self.waits[side].pop(0) if len(self.waits[side]) > round(device.delay / model.opt.timestep) else 0.0
                torque = float(np.clip(late, -device.strongest, device.strongest))
                if device.rotor:
                    torque, hold = self.motors[side].step(torque, -data.qvel[self.at[side]], model.opt.timestep)
                    model.dof_frictionloss[self.at[side]] = hold
                self.pushed[side] = torque
                # It pushes the toes down, and the angle grows when they go up.
                data.qfrc_applied[self.at[side]] = -torque
            self.speeds = data.qvel.copy()
            mujoco.mj_step(model, data)
            if self.count % self.every == 0:
                self.note(before)
            self.count += 1
        mujoco.mj_forward(model, data)

    def note(self, gaps):
        """Writes down one moment. Contacts and forces are those of the step that was just done."""
        data, load, force = self.data, dict.fromkeys(SIDES, 0.0), np.zeros(6)
        for i in range(data.ncon):
            bodies = [self.model.geom_bodyid[geom] for geom in data.contact[i].geom]
            sides = [self.feet[body] for body in bodies if body in self.feet]
            if 0 in bodies and sides:
                mujoco.mj_contactForce(self.model, data, i, force)
                load[sides[0]] += force[0]
        row = [data.time, -data.qpos[1], data.qpos[0]]
        for number, side in enumerate(SIDES):
            device = self.devices.get(side)
            seen = device.gap if device else None
            row += [self.pushed[side], data.qfrc_actuator[self.at[side]], data.qpos[self.ankle[side].qposadr[0]], load[side]]
            row += [gaps[number] if gaps else np.nan, np.nan if seen is None else seen, device.trust if device else np.nan, device.needed if device else np.nan]
        self.log.append(row)

    def walk(self, seconds=10.0):
        """Walks until the ground ends, the time is over, or the person falls. Gives the log, and when it fell, in s, or `None`."""
        for _ in range(round(seconds / self.env.dt)):
            self.obs, _, fell, _, info = self.env.step(self.policy(self.obs))
            if fell or info.get("mj_unstable"):
                return np.array(self.log), float(self.log[-1][0])
            if abs(self.log[-1][1]) > END or abs(self.log[-1][2]) > END:
                break
        return np.array(self.log), None


PARTS = ("torque", "own", "ankle", "load", "gap", "seen", "trust", "needed")
COLUMNS = ("time", "way", "aside", *(f"{side}_{part}" for side in SIDES for part in PARTS))


def column(log, name):
    """`way` is how far it got in m, `torque` and `own` are those of motor and muscles in N·m, where the motor pushes the toes down and muscles lift them, `load` is in N,
    `gap` and `seen` are how far the ball of the foot is above the ground in truth and by the device, in m.
    """
    return log[:, COLUMNS.index(name)]


@functools.cache
def trained(ground):
    """The network that the makers of MyoSuite have trained for this ground. It gets downloaded from huggingface.co. For stairs, there is none."""
    import torch
    from myosuite.core.hf_io import download_baseline_checkpoint
    from myosuite.utils.checkpoint_utils import load_policy

    # The networks are small. With more threads, several walks at once get in each other's way.
    torch.set_num_threads(1)
    folder = download_baseline_checkpoint(GROUNDS[ground], revision="v3.2.0")
    if folder is None:
        raise FileNotFoundError(f"there is no trained walker for {ground}, or huggingface.co cannot be reached")
    return load_policy(gymnasium.make(GROUNDS[ground]).unwrapped, folder, strict=True)
