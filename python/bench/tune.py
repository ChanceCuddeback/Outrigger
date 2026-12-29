"""Lets the simulated person learn to walk with another device, by changing the numbers of its reflexes.

    MYOASSIST=../../myoassist python -m bench.tune walker.txt

It moves the weight from that of the tutorial to that of the device in small steps, and searches again after each one (CMA-ES). This
took 5 minutes on two cores for the first device.
"""

import multiprocessing
import sys
import time

import cma
import numpy as np

from bench.walker import TUTORIAL, Device, Walker, between, column

SECONDS = 10
SPEED = 1.25  # m/s
SPREAD = 0.008


def cost(job):
    """Low for a walk that does not fall, is as fast as it should be, and needs little effort."""
    numbers, share, seconds = job
    try:
        walker = Walker(seconds, between(TUTORIAL, Device(), share), numbers=numbers, sensors=False)
        log, fell = walker.walk()
    except (ValueError, FloatingPointError, np.linalg.LinAlgError):
        return 1e4
    if fell:
        return 1000 - 50 * fell
    late = column(log, "time") > 3
    speed = column(log, "speed")[late].mean()
    return 100 * np.mean(walker.muscles[300:]) / speed + 200 * max(abs(speed - SPEED) - 0.1, 0)


def main():
    numbers = Walker(1).numbers
    share, step = 0.0, 0.2
    began = time.time()
    with multiprocessing.Pool() as pool:
        while share < 1:
            share = min(share + step, 1)
            search = cma.CMAEvolutionStrategy(numbers, SPREAD, {"popsize": 16, "verbose": -9, "seed": 1})
            for round_ in range(40):
                tried = search.ask()
                costs = pool.map(cost, [(one, share, SECONDS) for one in tried])
                search.tell(tried, costs)
                best = search.result
                # Good enough once the average of the search walks, too.
                if best.fbest < 500 and cost((best.xfavorite, share, 2 * SECONDS)) < 500 and (share < 1 or round_ > 15):
                    break
            walks = best.fbest < 500
            print(f"{share:.2f} of the way: {round_ + 1} rounds, cost {best.fbest:.1f}, {time.time() - began:.0f} s", flush=True)
            if not walks:
                sys.exit("It did not learn to walk with this weight.")
            numbers = best.xfavorite if cost((best.xfavorite, share, SECONDS)) < 500 else best.xbest
            np.savetxt(sys.argv[1], numbers)


if __name__ == "__main__":
    main()
