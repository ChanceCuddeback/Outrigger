"""The controllers on trial, on both legs."""

import pathlib

import numpy as np
import outrigger_python as outrigger

from bench.walker import SIDES, Walker, readings

# Of the CubeMars AK80-8: 25 N·m at most, 10 N·m forever. The time to warm up is a guess, and so is the rate.
LIMITS = [25.0, 10.0, 20.0, 500.0]
KG = 78.0  # the simulated person
SHAPING = pathlib.Path(__file__).parent / "shaping.txt"


def controller(kind, amount):
    """`amount` is N·m at the peak for a timed push, and a share of the ankle's own torque for shaping."""
    if amount == 0:
        return "rest", []
    if kind == "timed":
        return "profile", [amount, 0.5, 0.85, 0.95]
    if kind == "shaping":
        return "shaping", [amount * KG, *np.loadtxt(SHAPING).ravel()]
    raise ValueError(f"no controller {kind}")


def put_on(walker, hinges, kind, amount):
    exos = {side: outrigger.Exo(hinges[side], *controller(kind, amount), LIMITS) for side in SIDES}
    walker.controllers = {side: exo.step for side, exo in exos.items()}


def fitting(numbers, device, seconds=20):
    """Walks on level ground once without help, to find out how the IMUs of both legs sit."""
    log, _ = Walker(seconds, device, numbers=numbers).walk()
    hinges = {}
    for side in SIDES:
        fit = outrigger.Fitting()
        for foot, shank in zip(*readings(log, side)):
            fit.add(foot.tolist(), shank.tolist())
        hinges[side] = fit.hinge()
        if hinges[side] is None:
            raise RuntimeError("the walker did not walk well enough to find the hinge")
    return hinges
