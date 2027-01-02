"""Makes the person walk over a course.

It works like the control of a walking robot. A plan says where the feet go, and how the center of mass has to move so that the push of the
floor stays under the feet. Then, 500 times per second, it finds the torques of all joints that follow the plan. Only the feet carry the
person. The one exception is a small aid for balance on the trunk: a force forward or backward, and a moment. A person would swing the
arms or change the next step instead. Each run says how much of it was used. It does not matter for the ankle, whose torque comes from the
floor.

At the ankle, the person makes the torque that is needed, minus what the exoskeleton already gives, a moment later.
"""

import dataclasses

import mujoco
import numpy as np
from outrigger_python import Motor
from scipy.linalg import solve_banded
from scipy.ndimage import gaussian_filter1d, minimum_filter1d
from scipy.optimize import nnls

from course.person import CELLS, GRAVITY, SIDES, Body, Exo, beyond, model

DT = 0.002
AID = 0.08  # of the weight, for balance
# Of the weight times 1 m. People swing their arms and turn their hips against the swing of the legs. This person has neither. With less, the
# trunk falls backwards on a fast walk, or the push of the floor has to go back and forth under the foot, which it does not in people.
TURN = 0.25
BOTH = 0.13  # s that both feet are on the floor in each step
DOWN = 0.10  # s until the foot is flat after it touched the floor
# How far the push of the floor has come from heel to ball, as shares of the time that one foot carries. A guess after what people do: it goes
# forward without a stop.
ROLL = ((0.15, 0.30), (0.55, 0.60), (0.85, 0.88))
LOW = (0.24, 0.08)  # s, for how long the hips are low around each moment when the feet are far apart, and how smoothly
LONGEST = 0.985  # no leg gets longer than this share of its length
# How soon the swinging knee is stopped before it is straight, in s, how hard, and how much that counts. Too much of it lifts the person.
KNEE = (0.02, 15.0, 0.3)
# How much it counts that a foot in the air follows its path, and that the body follows its height. People rather miss the first.
SWINGS, HEIGHT = 1.5, 6.0
STEADY = 0.005  # how much it counts that the pushes of the floor change smoothly
FOLLOW = 5.0  # how much it counts that the push is where it should be
UPRIGHT = 0.6  # how much it counts that the trunk stays upright
HANG = 0.6  # rad that the toes hang down in the air
BENT = np.radians(70)  # no ankle bends further. If it does, the person has tripped
STAND = 2.0  # s of standing at the start and at the end


def smooth(x):
    x = np.clip(x, 0, 1)
    return x**3 * (10 - 15 * x + 6 * x**2)


def turned(angle, x, z):
    """A place on the foot, relative to the ankle, if the toes point up by `angle`."""
    return np.array([np.cos(angle) * x - np.sin(angle) * z, np.sin(angle) * x + np.cos(angle) * z])


@dataclasses.dataclass
class Plan:
    time: np.ndarray
    feet: dict  # for each side: x and z of the ankle, and the angle of the foot
    touch: dict  # for each side: whether heel and ball are on the floor
    mass: np.ndarray  # x and z of the center of mass
    share: np.ndarray  # how much of the weight the right foot should carry
    push: np.ndarray  # x of where the floor should push


def plan(body, course, height):
    """`height` is that of the center of mass while standing."""
    ankle, heel, ball = body.ankle, body.heel, body.ball
    random = np.random.default_rng(len(course.steps))  # No two steps roll in the same way.
    # The first two are where the person stands.
    holds = {"r": [(0.0, 0.0, 0.0, 0.0, 0.0)], "l": [(0.0, 0.0, 0.0, 0.0, 0.0)]}
    t, side, order = STAND, "r", []
    for step in course.steps:
        t += step.seconds
        holds[side].append((t, step.x, step.z, step.slope, step))
        order.append((t, side, step))
        side = "l" if side == "r" else "r"
    # The last foot comes next to the other one.
    last = course.steps[-1]
    end = dataclasses.replace(last, x=last.x, land=0.05, seconds=0.56)
    t += end.seconds
    holds[side].append((t, end.x, end.z, end.slope, end))
    order.append((t, side, end))
    time = np.arange(0, t + STAND, DT)

    feet, touch = {}, {}
    lifts = {}
    for i, (landed, foot, _) in enumerate(order):
        # The other foot leaves the floor a bit after this one has touched it.
        if i + 1 < len(order):
            lifts[(order[i + 1][1], i + 1)] = landed + BOTH
    lifts[("r", 0)] = STAND + 0.02
    lifts[("l", 1)] = order[0][0] + BOTH
    for foot in SIDES:
        mine = [i for i, (_, s, _) in enumerate(order) if s == foot]
        starts = [0.0] + [order[i][0] for i in mine]
        ends = [lifts[(foot, i)] for i in mine] + [time[-1] + 1]
        spots = [(0.0, 0.0, 0.0, 0.0)] + [(order[i][2].x, order[i][2].z, order[i][2].slope, order[i][2].land) for i in mine]
        pose, on = np.zeros((len(time), 3)), np.zeros((len(time), 2), bool)

        def stand(k, at):
            """Pose and touch of the foot in its place number k."""
            x, z, slope, land = spots[k]
            flat = np.array([x, z]) + turned(slope, 0, ankle)
            since, left = at - starts[k], ends[k] - at
            # The heel comes up before the other foot is down, and more after that.
            higher = k + 1 < len(spots) and spots[k + 1][1] > z + 0.05
            most = 0.35 if higher else 0.60
            rise = BOTH + 0.16
            up = most * smooth((rise - left) / rise) if k + 1 < len(spots) else 0.0
            tip = 0.0 if k == 0 else land * (1 - smooth(since / DOWN))
            pitch = slope + tip - up
            pivot = heel if tip > 0 and up == 0 else ball
            if tip == 0 and up == 0:
                return np.array([*flat, slope]), (True, True)
            around = flat + turned(slope, pivot, -ankle)
            place = around - turned(pitch, pivot, -ankle)
            return np.array([*place, pitch]), (pivot == heel, pivot == ball)

        for n, at in enumerate(time):
            k = np.searchsorted(starts, at, side="right") - 1
            if at <= ends[k]:
                pose[n], on[n] = stand(k, at)
                continue
            begin, _ = stand(k, ends[k])
            goal, _ = stand(k + 1, starts[k + 1])
            s = (at - ends[k]) / (starts[k + 1] - ends[k])
            rise = spots[k + 1][1] - spots[k][1]
            clear = order[mine[k]][2].clear
            # Up a stair, first up and then forward. Down, the other way round.
            sx = smooth((s - 0.26) / 0.74) if rise > 0.05 else smooth((s - 0.12) / 0.88) if clear > 0.1 else smooth(s / 0.85) if rise < -0.05 else smooth(s)
            sz = smooth(s / 0.55) if rise > 0.05 else smooth((s - 0.42) / 0.58) if rise < -0.05 else smooth(s)
            pose[n, 0] = begin[0] + (goal[0] - begin[0]) * sx
            pose[n, 1] = begin[1] + (goal[1] - begin[1]) * sz + clear * min(1.0, 64 * (s * (1 - s)) ** 3 * (1.0 if clear < 0.1 else 1.6))
            pose[n, 2] = begin[2] + (goal[2] - begin[2]) * smooth(s / (0.5 if rise > 0.05 else 0.8))
            # The foot hangs down along with the shank, mostly at first. The ankle goes up instead, so that the toes stay where they were.
            early = s**0.7
            hang = HANG * 64 * (early * (1 - early)) ** 3
            pose[n, 1] += ball * (np.sin(pose[n, 2]) - np.sin(pose[n, 2] - hang))
            pose[n, 2] -= hang
        feet[foot], touch[foot] = pose, on

    # Where the floor should push: from heel to ball of the foot that carries, and then over to the next one.
    push, ground, share = np.zeros(len(time)), np.zeros(len(time)), np.zeros(len(time))
    middle = 0.35 * ball
    marks = [(0.0, middle, 0.0, 0.5), (STAND - 0.45, middle, 0.0, 0.5), (STAND, middle, 0.0, 0.0)]
    where = {"r": (0.0, 0.0, 0.0), "l": (0.0, 0.0, 0.0)}
    for i, (landed, foot, step) in enumerate(order):
        other = "l" if foot == "r" else "r"
        x, z, slope = where[other]
        first = 1.0 if foot == "r" else 0.0
        reach = np.cos(slope) * (ball - 0.012)
        marks.append((landed - 0.16, x + reach, z + np.sin(slope) * reach, 1 - first))
        marks.append((landed, x + reach, z + np.sin(slope) * reach, 1 - first))
        begin = (heel + 0.03 if step.land > 0 else ball - 0.03) * np.cos(step.slope)
        marks.append((landed + BOTH, step.x + begin, step.z, first))
        # From there it goes forward all the time, fast at first. The other foot lands later.
        if i + 1 < len(order):
            leaves = order[i + 1][0] - 0.16
            differs = body.roll + random.uniform(-0.07, 0.07)
            for when, far in ROLL if step.land > 0 else ():
                along = (heel + min(far + differs, 1.0) * (ball - heel)) * np.cos(step.slope)
                marks.append((landed + BOTH + when * (leaves - landed - BOTH), step.x + along, step.z + np.tan(step.slope) * along, first))
        where[foot] = (step.x, step.z, step.slope)
    marks += [(t + 0.5, end.x + middle, end.z, 0.5), (time[-1], end.x + middle, end.z, 0.5)]
    at = np.array([mark[0] for mark in marks])
    push[:], ground[:], share[:] = (np.interp(time, at, [mark[k] for mark in marks]) for k in (1, 2, 3))
    push = gaussian_filter1d(push, 0.02 / DT)

    # High enough for the leg that carries, and low enough for the one that reaches down.
    over = gaussian_filter1d(ground, 0.16 / DT, mode="nearest") + height
    lower = np.interp(time, [0, STAND - 0.6, STAND, t, t + 0.8], [0.0, 0.0, 1, 1, 0.0])
    over = over - gaussian_filter1d(lower, 0.1 / DT, mode="nearest") * (0.03 + course.hips)
    # No leg may have to be straight. So the hips dip where the feet are far apart. That changes the way forward a bit, so do it twice.
    hips = height - body.thigh - body.shank - ankle
    longest = LONGEST * (body.thigh + body.shank)
    for _ in range(3):
        lift = np.gradient(np.gradient(over, DT), DT)
        # The one way of the center of mass that does not run away: x - h x'' = push.
        ratio = (over - ground) / (GRAVITY + lift) / DT**2
        bands = np.zeros((3, len(time)))
        bands[0, 1:], bands[1], bands[2, :-1] = -ratio[:-1], 1 + 2 * ratio, -ratio[1:]
        bands[1, [0, -1]], bands[0, 1], bands[2, -2] = 1, 0, 0
        ahead = solve_banded((1, 1), bands, push)
        high = np.full(len(time), np.inf)
        for side in SIDES:
            apart = np.minimum(abs(ahead - 0.02 - feet[side][:, 0]), 0.95 * longest)
            high = np.minimum(high, feet[side][:, 1] + np.sqrt(longest**2 - apart**2) + hips)
        dip = np.minimum(high - over, 0)
        over = over + gaussian_filter1d(minimum_filter1d(dip, round(LOW[0] / DT)), LOW[1] / DT, mode="nearest")
    return Plan(time, feet, touch, np.stack([ahead, over], 1), share, push)


@dataclasses.dataclass
class Sensors:
    gyro_noise: float = 0.002  # rad/s
    accel_noise: float = 0.02  # m/s²
    gyro_offset: float = 0.01  # rad/s
    cell_error: float = 0.15  # share by which each force sensor is off
    cell_noise: float = 3.0  # N
    encoder_noise: float = 0.0005  # rad
    # The distance sensor beside the ball, about as good as an ST VL53L4CD. The noise, the delay and the dropouts are guesses.
    distance_every: float = 0.010  # s
    distance_delay: float = 0.010  # s
    distance_noise: float = 0.002  # m
    distance_error: float = 0.03  # share by which it is off at most
    distance_misses: float = 0.02  # share of readings with nothing
    distance_most: float = 1.3  # m


class Run:
    """One person on one course."""

    def __init__(self, course, body=None, exo=None, seed=0, sensors=None):
        self.course, self.body, self.exo = course, body or Body(), exo or Exo()
        self.sensors, self.random = sensors or Sensors(), np.random.default_rng(seed)
        self.model = model(self.body, self.exo, course.geoms)
        self.data = mujoco.MjData(self.model)
        self.offsets = self.random.uniform(-1, 1, (2, 2, 3)) * self.sensors.gyro_offset
        self.gains = 1 + self.random.uniform(-1, 1, (2, CELLS)) * self.sensors.cell_error
        # In m in front of the ankle.
        self.places = np.linspace(self.body.heel + 0.005, self.body.ball + 0.005, CELLS)
        self.controllers, self.true = {}, {}
        # What the distance sensors read last, in m, or `None`. Only some controllers use them.
        self.distances = {side: None for side in SIDES}
        self.eyes = np.random.default_rng(seed + 500)
        self.eye_gains = 1 + self.eyes.uniform(-1, 1, 2) * self.sensors.distance_error
        self.before = {}  # what the floor and the aid did in the last moment
        self.held = {side: 0.0 for side in SIDES}  # what comes through each cuff, in N·m
        self.poses = []
        names = ["x", "z", "lean", *(f"{joint}_{s}" for s in SIDES for joint in ("hip", "knee", "ankle"))]
        self.human = [self.model.joint(name).dofadr[0] for name in names]
        self.frame = [self.model.joint(f"motor_{s}").dofadr[0] for s in SIDES]
        self.where = {name: self.model.joint(name).qposadr[0] for name in [*names, "motor_r", "motor_l"]}
        self.weight = sum(self.model.body_mass)
        mujoco.mj_forward(self.model, self.data)
        self.plan = plan(self.body, course, self.data.subtree_com[1][2] - 0.012)

    def read(self, side):
        """What the exoskeleton can measure on one leg."""
        s, data, know = SIDES.index(side), self.data, self.sensors
        imus = []
        for p, part in enumerate(("foot", "shank")):
            gyro = data.sensor(f"{part}_gyro_{side}").data + self.offsets[s, p] + self.random.normal(0, know.gyro_noise, 3)
            accel = data.sensor(f"{part}_accel_{side}").data + self.random.normal(0, know.accel_noise, 3)
            imus.append([*gyro, *np.clip(accel, -16 * GRAVITY, 16 * GRAVITY)])
        cells = np.zeros(CELLS)
        for x, force in self.pushes[side]:
            place = np.clip((x - self.places[0]) / (self.places[1] - self.places[0]), 0, CELLS - 1.001)
            cells[int(place)] += force * (1 - place % 1)
            cells[int(place) + 1] += force * (place % 1)
        cells = self.gains[s] * cells / (1 + cells / 3000) + self.random.normal(0, know.cell_noise, CELLS)
        encoder = -data.qpos[self.where[f"motor_{side}"]] + self.random.normal(0, know.encoder_noise)
        return imus[0], imus[1], np.maximum(cells, 0).tolist(), encoder

    def look(self, n):
        """What the distance sensors read. They hang 5 cm above the sole, beside the ball, and look down along the foot."""
        know, data = self.sensors, self.data
        if n == 0:
            self.waiting = {side: [None] * round(know.distance_delay / know.distance_every) for side in SIDES}
        if n % round(know.distance_every / DT):
            return
        hit = np.zeros(1, np.int32)
        for s, side in enumerate(SIDES):
            foot = data.body(f"foot_{side}")
            axes = foot.xmat.reshape(3, 3)
            place = foot.xpos + axes @ np.array([self.body.ball, 0.05, 0.05 - self.body.ankle])
            far = mujoco.mj_ray(self.model, data, place, -axes[:, 2], None, 1, foot.id, hit)
            sees = 0 <= far < know.distance_most and self.eyes.random() > know.distance_misses
            self.waiting[side].append(max(self.eye_gains[s] * far + self.eyes.normal(0, know.distance_noise), 0.001) if sees else None)
            self.distances[side] = self.waiting[side].pop(0)

    def feel(self):
        """The forces under each foot, straight up from the sole, and where they are."""
        self.pushes, self.true_center = {s: [] for s in SIDES}, {}
        force = np.zeros(6)
        self.hits = 0
        for i in range(self.data.ncon):
            contact = self.data.contact[i]
            names = [self.model.geom(g).name for g in (contact.geom1, contact.geom2)]
            sole = next(name for name in names if name.startswith("sole"))
            self.hits += any(name.startswith("log") for name in names)
            mujoco.mj_contactForce(self.model, self.data, i, force)
            foot = self.data.body(f"foot_{sole[5]}")
            axes = foot.xmat.reshape(3, 3)
            world = contact.frame.reshape(3, 3).T @ force[:3]
            # The frame of a contact points from the first geom to the second one.
            world = world if names[1] == sole else -world
            self.pushes[sole[5]].append((axes[:, 0] @ (contact.pos - foot.xpos), max(axes[:, 2] @ world, 0.0)))

    def think(self, n):
        """The torques of hips, knees and ankles that follow the plan best."""
        m, d, plan = self.model, self.data, self.plan
        nv = m.nv
        inertia = np.zeros((nv, nv))
        mujoco.mj_fullM(m, inertia, d.qM)
        rows, wanted = [], []

        def task(jacobian, drift, goal, weight):
            rows.append(np.atleast_2d(jacobian) * weight)
            wanted.append(np.atleast_1d(goal - drift) * weight)

        def change(path, columns=None):
            k = min(max(n, 1), len(plan.time) - 2)
            return path[k], (path[k + 1] - path[k - 1]) / (2 * DT), (path[k + 1] - 2 * path[k] + path[k - 1]) / DT**2

        jac, turn, dot = np.zeros((3, nv)), np.zeros((3, nv)), np.zeros((3, nv))
        edges, columns, places, names = [], [], [], []
        for s, side in enumerate(SIDES):
            body = m.body(f"foot_{side}").id
            ankle = d.body(f"foot_{side}").xpos.copy()
            mujoco.mj_jac(m, d, jac, turn, ankle, body)
            mujoco.mj_jacDot(m, d, dot, None, ankle, body)
            axes = d.body(f"foot_{side}").xmat.reshape(3, 3)
            pitch = np.arctan2(axes[2, 0], axes[0, 0])
            goal, speed, push = change(plan.feet[side])
            now = np.array([ankle[0], ankle[2], pitch])
            full = np.stack([jac[0], jac[2], -turn[1]])
            stiff = 500.0 if plan.touch[side][min(n, len(plan.time) - 1)].any() else 900.0
            task(full, np.array([*(dot @ d.qvel)[[0, 2]], 0.0]), push + 2 * np.sqrt(stiff) * (speed - full @ d.qvel) + stiff * (goal - now), 4.0 if plan.touch[side][min(n, len(plan.time) - 1)].any() else SWINGS)
            carries = max(plan.share[min(n, len(plan.time) - 1)] if side == "r" else 1 - plan.share[min(n, len(plan.time) - 1)], 0.02)
            for on, place in zip(plan.touch[side][min(n, len(plan.time) - 1)], (self.body.heel, self.body.ball)):
                if on:
                    point = ankle + axes @ np.array([place, 0, -self.body.ankle])
                    mujoco.mj_jac(m, d, jac, None, point, body)
                    slope = self.slope(point[0])
                    up, along = np.array([-np.sin(slope), np.cos(slope)]), np.array([np.cos(slope), np.sin(slope)])
                    for side_ in (0.6, -0.6):
                        edges.append(up + side_ * along)
                        columns.append((jac[[0, 2]].T @ edges[-1], carries))
                        names.append((side, place, side_))
                        places.append((point[0] - plan.push[min(n, len(plan.push) - 1)]) * edges[-1][1])
        lean, rate = d.qpos[self.where["lean"]], d.qvel[self.human[2]]
        row = np.zeros(nv)
        row[self.human[2]] = 1
        task(row, 0.0, 150 * (0.06 - lean) - 25 * rate, UPRIGHT)
        com = np.zeros((3, nv))
        mujoco.mj_jacSubtreeCom(m, d, com, 1)
        goal, speed, push = change(plan.mass)
        at, moves = d.subtree_com[1][[0, 2]], com[[0, 2]] @ d.qvel
        for k, (gain, damp, weight) in enumerate(((30.0, 11.0, 1.5), (80.0, 18.0, HEIGHT))):
            task(com[2 * k], 0.0, push[k] + damp * (speed[k] - moves[k]) + gain * (goal[k] - at[k]), weight)
        for s, side in enumerate(SIDES):
            # A knee that is nearly straight has to bend again, or the leg gets stuck.
            knee = self.human[4 + 3 * s]
            bent, rate = d.qpos[self.where[f"knee_{side}"]], d.qvel[knee]
            close = np.clip((0.30 + min(0.0, rate) * -KNEE[0] - bent) / 0.2, 0, 1)
            if close > 0 and not plan.touch[side][min(n, len(plan.time) - 1)].any():
                row = np.zeros(nv)
                row[knee] = 1
                task(row, 0.0, 300 * (0.25 - bent) - KNEE[1] * rate, KNEE[2] * close)
            # The frame goes along with the shank.
            row = np.zeros(nv)
            row[self.frame[s]] = row[self.human[5 + 3 * s]] = 1
            task(row, 0.0, 0.0, 30.0)

        # Nothing but the small aid holds the trunk, so there the pushes of the floor have to do it all.
        root = self.human[:3]
        lever = np.zeros(nv)
        lever[self.human[2]] = 1
        aids = [(sign * way, None) for way in (com[0], lever) for sign in (1, -1)]
        columns += aids
        push = np.array([column for column, _ in columns]).T.reshape(nv, -1)
        hold = 40.0 / self.weight
        left = np.vstack([*rows, inertia[root] * hold])
        right = np.concatenate([*wanted, -d.qfrc_bias[root] * hold])
        floor = np.vstack([np.zeros((len(left) - 3, push.shape[1])), -push[root] * hold])
        # First without the floor, and then what the floor has to add. Its pushes cannot pull.
        solve = np.linalg.pinv(left.T @ left + 1e-9 * np.eye(nv)) @ left.T
        keep = np.eye(len(left)) - left @ solve
        calm = np.diag([5e-3 if carries is None else 1e-3 / np.sqrt(carries) for _, carries in columns])
        # While one foot carries, the push belongs where the plan has it, so that the ankle works like that of a person. While the load goes
        # from one foot to the other, that would make the person trip.
        alone = sum(plan.touch[side][min(n, len(plan.time) - 1)].any() for side in SIDES) == 1
        rolls = FOLLOW * alone * np.array([[*places, 0, 0, 0, 0]]) / self.weight
        # Muscles do not change what they do from one moment to the next. A foot that has just touched down begins with nothing.
        names += ["+force", "-force", "+turn", "-turn"]
        steady = STEADY * np.eye(len(names))
        before = np.array([self.before.get(name, 0.0) for name in names])
        force = nnls(np.vstack([keep @ floor, calm, rolls, steady]), np.concatenate([keep @ right, np.zeros(len(columns) + 1), steady @ before]))[0]
        most = AID * self.weight * GRAVITY
        force[-4:] = np.minimum(force[-4:], [most, most, TURN * self.weight * GRAVITY, TURN * self.weight * GRAVITY])
        self.before = dict(zip(names, force))
        self.aid = np.array([force[-4] - force[-3], force[-2] - force[-1]])
        moved = solve @ (right - floor @ force)
        torque = inertia @ moved + d.qfrc_bias - push @ force
        return torque, push[:, -4:] @ force[-4:]

    def slope(self, x):
        steps = self.course.steps
        near = min(steps, key=lambda step: abs(step.x - x))
        return near.slope if abs(near.x - x) < 0.4 else 0.0

    def go(self, seconds=None):
        """Walks the whole course. Gives a table, see `COLUMNS`, and when it fell or tripped, or `None`."""
        m, d, exo = self.model, self.data, self.exo
        mujoco.mj_resetData(m, d)
        for side in SIDES:
            # Knees a little bent, so that they know which way to go.
            d.qpos[self.where[f"hip_{side}"]], d.qpos[self.where[f"knee_{side}"]], d.qpos[self.where[f"ankle_{side}"]] = 0.1, 0.2, 0.1
            d.qpos[self.where[f"motor_{side}"]] = -0.1
        d.qpos[self.where["z"]] -= (self.body.thigh + self.body.shank) * (1 - np.cos(0.1))
        self.before = {}
        late, felt = {s: [0.0] * round(exo.delay / DT) for s in SIDES}, {s: 0.0 for s in SIDES}
        self.motors = {s: Motor(exo.air, exo.strength, exo.drag, hot=exo.hot) for s in SIDES}
        log, self.poses = [], []
        for n in range(len(self.plan.time) if seconds is None else round(seconds / DT)):
            mujoco.mj_forward(m, d)
            # An IMU feels how the speeds really changed in the last step. MuJoCo works out accelerations before it damps the joints, and here they would
            # still be from the torques of the last moment.
            if n:
                d.qacc[:] = (d.qvel - speeds) / DT
                mujoco.mj_rnePostConstraint(m, d)
                mujoco.mj_sensorAcc(m, d)
            speeds = d.qvel.copy()
            self.feel()
            self.look(n)
            torque, help_ = self.think(n)
            d.qfrc_applied[:] = 0
            row = [d.time, d.subtree_com[1][0], d.qpos[self.where["lean"]], self.hits, *self.aid]
            # What each ankle has to hold, with the toes down positive. Only a controller that is told may know it.
            self.true = {side: torque[self.frame[s]] - torque[self.human[5 + 3 * s]] for s, side in enumerate(SIDES)}
            loads = {s: sum(force for _, force in self.pushes[s]) for s in SIDES}
            for s, side in enumerate(SIDES):
                foot, shank, cells, encoder = self.read(side)
                controller = self.controllers.get(side)
                wanted = controller(foot, shank, cells, encoder, DT) if controller else 0.0
                late[side].append(min(max(wanted, -exo.strongest), exo.strongest))
                # What the motor makes of that, and how hard its gears hold.
                pushed, m.dof_frictionloss[self.frame[s]] = self.motors[side].step(late[side].pop(0), d.qvel[self.frame[s]], DT)
                hip, knee, ankle = self.human[3 + 3 * s : 6 + 3 * s]
                # How far the shank leans over the frame. The cuff gives in only beyond the slack.
                angle = d.qpos[self.where[f"ankle_{side}"]] + d.qpos[self.where[f"motor_{side}"]]
                rate = d.qvel[ankle] + d.qvel[self.frame[s]]
                over = beyond(angle, exo.slack)
                cuff = exo.stiffness * over + (exo.damping * rate if over else 0.0)
                d.qfrc_applied[self.frame[s]] = pushed - cuff
                self.held[side] = cuff
                needed = -self.true[side]
                # Without help, the person makes all of it. The help is known with some delay.
                own = needed + felt[side]
                if side == "r" and np.isfinite(self.body.shin):
                    # Drop foot. The plan would hold the toes up, but the muscle is too weak. In the air, the calf rests, so the foot hangs.
                    flies = not self.plan.touch[side][min(n, len(self.plan.time) - 1)].any()
                    own = np.clip(own, 0.0 if flies else -np.inf, self.body.shin)
                felt[side] += (cuff - felt[side]) * DT / 0.05
                d.qfrc_applied[hip], d.qfrc_applied[knee], d.qfrc_applied[ankle] = torque[hip], torque[knee], own - cuff
                axes = d.body(f"foot_{side}").xmat.reshape(3, 3)
                row += [*foot, *shank, *cells, encoder, d.qpos[self.where[f"ankle_{side}"]], np.arctan2(axes[2, 0], axes[0, 0])]
                row += [loads[side], pushed, wanted, cuff, -own]
            d.qfrc_applied[:] += help_
            log.append(row)
            self.poses.append(d.qpos.copy())
            mujoco.mj_step(m, d)
            if d.subtree_com[1][2] - self.plan.mass[min(n, len(self.plan.time) - 1), 1] < -0.25 or not np.isfinite(d.qpos).all() or max(abs(d.qpos[self.where[f"ankle_{s}"]]) for s in SIDES) > BENT:
                return np.array(log), d.time
        return np.array(log), None


PARTS = [
    *(f"{part}_{kind}_{axis}" for part in ("foot", "shank") for kind in ("gyro", "accel") for axis in "xyz"),
    *(f"cell_{i}" for i in range(CELLS)),
    # The angle of the ankle and of the foot, the load in N, and torques in N·m that push the toes down: the motor, what was wanted, what
    # comes through the cuff, and what the calf does.
    *("encoder", "ankle", "tilt", "load", "motor", "wanted", "cuff", "calf"),
]
COLUMNS = ["time", "x", "lean", "hits", "aid_force", "aid_moment", *(f"{side}_{part}" for side in SIDES for part in PARTS)]


def column(log, name):
    return log[:, COLUMNS.index(name)]
