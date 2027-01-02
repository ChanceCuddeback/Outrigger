"""How human the trained walkers of MyoSuite walk, and whether sensors that only know the plane of walking can follow their feet. Without a device.

    python -m hills.gait
"""

import multiprocessing
import os

import numpy as np
from course.person import SIDES
from hills.compare import SHAKE, TOUCHES
from hills.walker import AXES, DT, GRAVITY, NOTHING, Walker, column, trained

WALKS = 24


def walk(job):
    ground, seed = job
    walker = Walker(trained(ground), ground, NOTHING, seed, shake=SHAKE)
    walker.offsets[:] = 0
    seen = {side: [] for side in SIDES}

    def watching(side):
        foot = walker.bones[side][0]

        def look(imu, *_):
            forward, left, _ = (walker.data.xmat[foot].reshape(3, 3) @ AXES).T
            # How far the toes are up, how far the foot is rolled to a side, and how fast the gyroscope around the ankle says that the toes go up.
            seen[side].append([np.arcsin(forward[2]), np.arcsin(left[2]), -imu[1]])
            return 0.0

        return look

    walker.controllers = {side: watching(side) for side in SIDES}
    log, _ = walker.walk()
    rolls, drifts, torques, loads = [], [], [], []
    for side in SIDES:
        up, roll, rate = np.array(seen[side]).T
        load = column(log, f"{side}_load")
        rolls += list(np.abs(roll[load > TOUCHES]))
        drift = up[0] + np.cumsum(rate) * DT - up
        drifts += [abs(drift[500])] if len(drift) > 500 else []
        torques.append(np.percentile(-column(log, f"{side}_own"), 99) / walker.kg)
        loads.append(np.percentile(load, 99) / walker.kg / GRAVITY)
    return rolls, drifts, np.mean(torques), np.mean(loads)


def main():
    grounds = ("level", "hills", "rough")
    for ground in grounds:
        trained(ground)
    with multiprocessing.Pool(os.cpu_count()) as pool:
        print("| Ground | Foot rolled to the side while it carries: middle, 9 of 10 below | A perfect gyroscope around the ankle is off after 1 s by: middle, 9 of 10 below | Most torque of the muscles | Most load |")
        print("| --- | --- | --- | --- | --- |")
        for ground in grounds:
            found = pool.map(walk, [(ground, seed) for seed in range(WALKS)], chunksize=1)
            roll, drift = (np.degrees(np.percentile([x for one in found for x in one[k]], [50, 90])) for k in (0, 1))
            torque, load = (np.mean([one[k] for one in found]) for k in (2, 3))
            print(f"| {ground} | {roll[0]:.0f}°, {roll[1]:.0f}° | {drift[0]:.0f}°, {drift[1]:.0f}° | {torque:.1f} N·m/kg | {load:.1f} times the weight |", flush=True)


if __name__ == "__main__":
    main()
