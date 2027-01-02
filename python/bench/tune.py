"""Lets the simulated person learn to walk with another device, at another speed, on a slope, or with help.

    MYOASSIST=../../myoassist python -m bench.tune bench/walkers/level.txt
    MYOASSIST=../../myoassist python -m bench.tune bench/walkers/up.txt --start bench/walkers/level.txt --slope 3

    MYOASSIST=../../myoassist python -m bench.tune /tmp/used.txt --start bench/walkers/level.txt --help-from shaping --amount 0.15

It changes the numbers of the reflexes. It goes from what the start can do to what you want in small steps, and searches again after
each one (CMA-ES). That takes 5 to 15 minutes on two cores. Without `--start`, it begins with MyoAssist's tutorial.
With help, `--rounds` says how long it may get used to it. Give 0 as the amount to compare with somebody who got as long without help.
"""

import argparse
import dataclasses
import multiprocessing
import pathlib
import time

import cma
import numpy as np

from bench.exos import fitting, put_on
from bench.walker import TUTORIAL, Device, Walker, between, column

SECONDS = 10
SPREAD = 0.008
FELL = 500


@dataclasses.dataclass
class Goal:
    device: Device
    speed: float  # m/s
    slope: float  # degrees, positive uphill
    kind: str = ""  # of help, see `bench.exos`
    amount: float = 0.0
    hinges: dict | None = None
    shin: float = 1.0  # how strong the right leg lifts the toes, see `Walker`
    strength: float = 1.0  # of all muscles
    tired: float = 0.0  # the share of each muscle that is tired from 3 s on


def cost(job):
    """Low for a walk that does not fall, is as fast as it should be, and needs little effort."""
    numbers, goal, seconds = job
    try:
        weak = {"shin": goal.shin, "strength": goal.strength, "tired": goal.tired or None, "weak_from": 3.0}
        walker = Walker(seconds, goal.device, numbers=numbers, sensors=bool(goal.kind), slope=goal.slope, **weak)
        if goal.kind:
            put_on(walker, goal.hinges, goal.kind, goal.amount)
        log, fell = walker.walk()
    except (ValueError, FloatingPointError, np.linalg.LinAlgError):
        return 1e4
    if fell:
        return 1000 - 50 * min(fell, 9)
    late = column(log, "time") > 3
    speed = column(log, "speed")[late].mean()
    # People choose another speed on a slope, too.
    spare = 0.05 if goal.slope == 0 else 0.25
    return 100 * np.mean(walker.muscles[300:]) / max(speed, 0.1) + 200 * max(abs(speed - goal.speed) - spare, 0)


def walk_towards(numbers, start, end, pool, say, rounds=10, seed=1, keep=lambda share, numbers: None):
    """Goes from one goal to the other. Takes smaller steps where it is hard. `keep` gets each walker that it finds on the way."""
    share, step = 0.0, 0.25
    while share < 1:
        to = min(share + step, 1)
        goal = Goal(
            between(start.device, end.device, to),
            start.speed + (end.speed - start.speed) * to,
            start.slope + (end.slope - start.slope) * to,
            end.kind,
            start.amount + (end.amount - start.amount) * to,
            end.hinges,
            start.shin + (end.shin - start.shin) * to,
            start.strength + (end.strength - start.strength) * to,
            end.tired * to,
        )
        search = cma.CMAEvolutionStrategy(numbers, SPREAD, {"popsize": 16, "verbose": -9, "seed": seed})
        found = None
        for round_ in range(25 if to < 1 else 30 + rounds):
            tried = search.ask()
            search.tell(tried, pool.map(cost, [(one, goal, SECONDS) for one in tried]))
            # The middle of the search counts, and not a lucky one at its edge. It also has to walk for longer.
            middle = search.result.xfavorite
            if (to < 1 or round_ >= rounds) and cost((middle, goal, 3 * SECONDS)) < min(FELL, 25):
                found = middle
                break
        say(f"{to:.2f} of the way: {round_ + 1} rounds, {'walks' if found is not None else 'falls or is too slow or fast'}")
        if found is not None:
            numbers, share = found, to
            keep(share, numbers)
        else:
            step /= 2
            if step < 0.05:
                return None
    return numbers


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("output")
    parser.add_argument("--start", help="a file of this program, for level ground at 1.25 m/s with our device")
    parser.add_argument("--speed", type=float, default=1.25)
    parser.add_argument("--slope", type=float, default=0.0)
    parser.add_argument("--help-from", default="", help="timed, shaping, insole, pjmc, reactive, rolling, seeing, smooth, lifting, clearing or needing")
    parser.add_argument("--amount", type=float, default=0.0)
    parser.add_argument("--shin", type=float, default=1.0, help="how strong the right leg lifts the toes. 0.1 is drop foot")
    parser.add_argument("--strength", type=float, default=1.0, help="how strong all muscles of both legs are, as a share")
    parser.add_argument("--tired", type=float, default=0.0, help="the share of each muscle that is tired")
    parser.add_argument("--knows-help", action="store_true", help="the start has already learned to walk with this help")
    parser.add_argument("--keep", action="store_true", help="also saves the walkers on the way, such as used_0.50.txt")
    parser.add_argument("--rounds", type=int, default=10)
    parser.add_argument("--seed", type=int, default=1, help="another one learns another way to walk")
    args = parser.parse_args()
    numbers = np.loadtxt(args.start) if args.start else Walker(1).numbers
    start = Goal(Device() if args.start else TUTORIAL, 1.25, 0.0, amount=args.amount if args.knows_help else 0.0)
    end = Goal(Device(), args.speed, args.slope, args.help_from, args.amount, shin=args.shin, strength=args.strength, tired=args.tired)
    if args.help_from:
        end.hinges = fitting(numbers, Device())
    began, output = time.time(), pathlib.Path(args.output)

    def keep(share, numbers):
        if args.keep:
            np.savetxt(output.with_name(f"{output.stem}_{share:.2f}.txt"), numbers)

    with multiprocessing.Pool() as pool:
        found = walk_towards(
            numbers, start, end, pool, lambda text: print(f"{time.time() - began:4.0f} s, {text}", flush=True), args.rounds, args.seed, keep
        )
    if found is None:
        parser.exit(1, "It did not learn that.\n")
    np.savetxt(args.output, found)


if __name__ == "__main__":
    main()
