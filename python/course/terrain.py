"""Grounds to walk on, and where the feet go on them.

Each course begins with a few steps on level ground, and ends with some. So the way onto a slope or a stair is part of the test.
"""

import dataclasses

import numpy as np


@dataclasses.dataclass
class Step:
    x: float  # m, where the ankle is above while the foot is flat
    z: float  # m, the ground there
    slope: float = 0.0  # rad, positive uphill
    land: float = 0.26  # rad that the toes point up when it touches the floor, and negative if the toes touch first
    clear: float = 0.05  # m that the foot is lifted in between
    seconds: float = 0.56  # from the last touch of the other foot to this one


@dataclasses.dataclass
class Course:
    name: str
    geoms: list
    steps: list
    hips: float = 0.0  # m that the hips stay lower than on level ground


def box(x0, x1, top):
    return f'<geom class="terrain" type="box" size="{(x1 - x0) / 2} 0.6 0.5" pos="{(x0 + x1) / 2} 0 {top - 0.5}"/>'


def ramp(x0, x1, z0, slope):
    """Its top begins at (x0, z0), and goes up with `slope`."""
    length = (x1 - x0) / np.cos(slope)
    middle = np.array([(x0 + x1) / 2, z0 + np.tan(slope) * (x1 - x0) / 2]) + 0.5 * np.array([np.sin(slope), -np.cos(slope)])
    return f'<geom class="terrain" type="box" size="{length / 2} 0.6 0.5" pos="{middle[0]} 0 {middle[1]}" euler="0 {-slope} 0"/>'


def vary(random, value, share):
    return value * (1 + share * random.uniform(-1, 1))


def level(random, count=14, length=0.6, seconds=0.56, name="level"):
    steps, x = [], 0.0
    for _ in range(count):
        x += vary(random, length, 0.08)
        steps.append(Step(x, 0.0, seconds=vary(random, seconds, 0.04)))
    return Course(name, [box(-2, x + 3, 0)], steps)


def slope(random, degrees, count=10, name=None):
    angle = np.radians(degrees)
    steps, x, start = [], 0.0, None
    for i in range(count + 7):
        length = vary(random, 0.6 if i < 3 or i >= count + 3 else 0.5, 0.06)
        x += length
        if i == 2:
            start = x + 0.22
        if i < 3:
            steps.append(Step(x, 0.0))
        elif i < count + 3:
            # On a steep way down, people put the foot down flatter.
            steps.append(Step(x, np.tan(angle) * (x - start), angle, land=0.2 if degrees > 0 else 0.12, seconds=vary(random, 0.6, 0.04)))
            end = x + 0.22
        else:
            steps.append(Step(x, np.tan(angle) * (end - start)))
    top = np.tan(angle) * (end - start)
    return Course(name or ("uphill" if degrees > 0 else "downhill"), [box(-2, start, 0), ramp(start, end, 0, angle), box(end, x + 3, top)], steps, hips=0.02)


def stairs(random, up, count=8, rise=0.15, tread=0.30):
    sign = 1 if up else -1
    steps, geoms, x = [], [], 0.0
    for _ in range(3):
        x += vary(random, 0.55, 0.06)
        steps.append(Step(x, 0.0))
    edge = x + 0.20
    geoms.append(box(-2, edge, 0))
    for i in range(count):
        top = sign * rise * (i + 1)
        last = i == count - 1
        geoms.append(box(edge + i * tread, edge + (i + 1) * tread + (6 if last else 0), top))
        x = edge + (i + 0.5) * tread + random.uniform(-0.015, 0.015) - (0.05 if up else 0.03)
        steps.append(Step(x, top, land=-0.1 if up else -0.3, clear=0.06 if up else 0.05, seconds=vary(random, 0.66 if up else 0.62, 0.04)))
    for _ in range(4):
        x += vary(random, 0.5, 0.06)
        steps.append(Step(x, sign * rise * count))
    return Course("stairs up" if up else "stairs down", geoms, steps, hips=0.05)


def logs(random, count=4):
    """Logs of different sizes at uneven distances, with a look before some of them. Nothing here repeats."""
    steps, x = [], 0.0
    geoms = []

    def walk(number):
        nonlocal x
        for _ in range(number):
            x += vary(random, 0.52, 0.2)
            steps.append(Step(x, 0.0, seconds=vary(random, 0.6, 0.12)))

    walk(3)
    for i in range(count):
        thick = random.uniform(0.10, 0.20)
        log = x + 0.24 + thick / 2
        geoms.append(f'<geom name="log{i}" class="terrain" type="capsule" size="{thick / 2} 0.55" pos="{log} 0 {thick / 2}" euler="1.5708 0 0" rgba="0.5 0.35 0.2 1" material=""/>')
        # The first leg goes over it slowly, after a pause, and lands flat. Then the other one follows.
        x = log + thick / 2 + 0.16
        steps.append(Step(x, 0.0, land=0.05, clear=thick + 0.10, seconds=random.uniform(0.8, 1.3)))
        x += random.uniform(0.25, 0.4)
        steps.append(Step(x, 0.0, land=0.1, clear=thick + 0.12, seconds=random.uniform(0.75, 1.0)))
        walk(random.integers(1, 4))
    walk(2)
    return Course("logs", [box(-2, x + 3, 0), *geoms], steps, hips=0.03)


def stop(random):
    """Walks, stops in the middle of it, stands for 3 s, and goes on."""
    course = level(random, 12, name="stop and go")
    course.steps[5].x = course.steps[4].x + 0.05
    for step in course.steps[6:]:
        step.x += course.steps[5].x + 0.5 - course.steps[6].x if step is course.steps[6] else 0
    x = course.steps[5].x
    for step in course.steps[6:]:
        x += vary(random, 0.55, 0.08)
        step.x = x
    course.steps[6].seconds = 3.5
    return course


COURSES = {
    "level": level,
    "fast": lambda random: level(random, 16, 0.68, 0.48, "fast"),
    "uphill": lambda random: slope(random, 6),
    "downhill": lambda random: slope(random, -6),
    "stairs up": lambda random: stairs(random, True),
    "stairs down": lambda random: stairs(random, False),
    "logs": logs,
    "stop and go": stop,
}
