"""Controllability: where can the motor bring the foot, how fast, and with how much torque?

Only for a foot in the air. While the foot stands, the person moves the body, and the motor just takes a share of the work. So the foot on the floor is
not controllable, and must not be.

The foot is a wheel with one motor. The motor pushes against a frame, and a cuff ties that to the shank. Within the slack of the cuff, the motor only
turns the frame, and the shank gives no hold. So first the slack has to go.
"""

import numpy as np

FRAME = 0.03  # kg·m² of motor and cuff around the ankle, for the masses in `course.person.Exo`
MOST = 12.0  # N·m that the lift uses at most
# What is not known, with the least and the most. The foot goes from that of a small person to that of a large one with a boot.
UNSURE = {"foot": (0.010, 0.035), "cuff": (100.0, 600.0), "slack": (0.0, 0.07), "drag": (0.2, 1.5), "weight": (0.6, 1.8), "most": (6.0, 12.0)}
HANGS = np.radians(32)  # rad from toes 27° down to 5° up


def plant(foot, cuff, damping, frame=FRAME):
    """Angle and speed of the foot, and of the frame. Gives A and B of x' = A x + B u, for a shank that stays where it is."""
    a = np.array([[0, 1, 0, 0], [0, 0, 0, 0], [0, 0, 0, 1], [0, 0, -cuff / frame, -damping / frame]], float)
    return a, np.array([0, 1 / foot, 0, -1 / frame])


def reachable(a, b):
    """How many of the states the motor can bring anywhere: the rank of [B, AB, A²B, ...]. Time and states are scaled so that no number is huge."""
    scale = max(np.sqrt(abs(np.linalg.eigvals(a))).max() ** 2, 1.0)
    columns = [b / np.abs(b).max()]
    for _ in range(len(b) - 1):
        columns.append(a @ columns[-1] / scale)
    found = np.stack([column / (np.linalg.norm(column) + 1e-300) for column in columns], 1)
    # Angles are smaller than speeds by the scale of time.
    rows = found / (np.linalg.norm(found, axis=1, keepdims=True) + 1e-300)
    return int(np.linalg.matrix_rank(rows, tol=1e-6))


def least_torque(foot, angle, seconds, damping=0.0):
    """The least torque, as RMS in N·m, that turns a foot at rest by `angle` and leaves it at rest, from the Gramian of controllability."""
    a, b = np.array([[0, 1], [0, -damping / foot]]), np.array([0, 1 / foot])
    times, dt = np.linspace(0, seconds, 2001, retstep=True)
    if damping:
        k = damping / foot
        flow = lambda t: np.array([[1, (1 - np.exp(-k * t)) / k], [0, np.exp(-k * t)]])
    else:
        flow = lambda t: np.eye(2) + a * t
    pushes = np.stack([flow(t) @ b for t in times])
    weights = np.full(len(times), dt)
    weights[[0, -1]] /= 2
    gramian = (pushes * weights[:, None]).T @ pushes
    target = np.array([angle, 0.0])
    return float(np.sqrt(target @ np.linalg.solve(gramian, target) / seconds))


def least_time(foot, angle, torque, slack=0.0, frame=FRAME):
    """The least time in s to turn a foot at rest by `angle` and leave it at rest: full torque, and full brakes from the middle on. Before that,
    the frame crosses the slack."""
    if torque <= 0:
        return np.inf
    return float(np.sqrt(2 * 2 * slack * frame / torque) + 2 * np.sqrt(angle * foot / torque))


def drawn(count, seed=0):
    """For each draw: the time in s, the torque for doing it within 0.15 s, and how many states the motor reaches with the cuff tight and slack."""
    random, rows = np.random.default_rng(seed), []
    for _ in range(count):
        value = {name: random.uniform(*limits) for name, limits in UNSURE.items()}
        left = value["most"] - value["drag"] - value["weight"]
        rows.append(
            (
                least_time(value["foot"], HANGS, left, value["slack"]),
                least_torque(value["foot"], HANGS, 0.15) + value["drag"] + value["weight"],
                reachable(*plant(value["foot"], value["cuff"], 3.0)),
                reachable(*plant(value["foot"], 0.0, 0.0)),
            )
        )
    return np.array(rows)
