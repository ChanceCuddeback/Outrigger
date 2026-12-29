"""The controllers on trial, on both legs."""

import pathlib

import numpy as np
import outrigger_python as outrigger

from bench.walker import PLACES, SIDES, Walker, readings

# Of the CubeMars AK80-8: 25 N·m at most, 10 N·m forever. The time to warm up is a guess, and so is the rate.
LIMITS = [25.0, 10.0, 20.0, 500.0]
KG = 78.0  # the simulated person
HERE = pathlib.Path(__file__).parent
SHAPING = HERE / "shaping.txt"
INSOLE = HERE / "insole.txt"


def controller(kind, amount):
    """`amount` is N·m at the peak for a timed push, and a share of the ankle's own torque for shaping and insole."""
    if amount == 0:
        return "rest", []
    if kind == "timed":
        return "profile", [amount, 0.5, 0.85, 0.95]
    if kind == "shaping":
        return "shaping", [amount * KG, *np.loadtxt(SHAPING).ravel()]
    if kind == "insole":
        numbers = [float(number) for number in INSOLE.read_text(encoding="utf8").split()]
        return "amplified", [amount * KG, *numbers]
    raise ValueError(f"no controller {kind}")


def put_on(walker, fits, kind, amount):
    def controller_for(side):
        hinge, scale = fits[side]
        exo = outrigger.Exo(hinge, *controller(kind, amount), LIMITS, (PLACES.tolist(), scale))
        return lambda foot, shank, insole, seconds: exo.step(foot, shank, seconds, insole)

    walker.controllers = {side: controller_for(side) for side in SIDES}


def fitting(numbers, device, seconds=20):
    """Walks on level ground once without help, to find out how the IMUs of both legs sit, and how much the insoles read."""
    log, _ = Walker(seconds, device, numbers=numbers).walk()
    fits = {}
    for side in SIDES:
        fit = outrigger.Fitting()
        for foot, shank, insole in zip(*readings(log, side)):
            fit.add(foot.tolist(), shank.tolist())
            fit.add_insole(insole.tolist(), 0.002)
        fits[side] = fit.hinge(), fit.scale()
        if None in fits[side]:
            raise RuntimeError("the walker did not walk well enough to find out how the sensors sit")
    return fits
