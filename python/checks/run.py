"""Runs many walks on all cores."""

import os
from multiprocessing import Pool

import numpy as np

from checks import observe, robust
from course.people import TESTED, fit

_known = {}


def _keep(known):
    _known.update(known)


def _inertia(job):
    number, weak = job
    board, _, _, _, truth = observe.hidden_walk(number, _known, weak=weak)
    return *observe.inertia(observe.pieces(board)), truth


def _step(number):
    board, values, person, fell, _ = observe.hidden_walk(number, _known)
    return None if fell else observe.average_step(board), person, values


def _judge(draw):
    return robust.judge(draw, _known)


WORK = {"inertia": _inertia, "step": _step, "judge": _judge}


def many(work, jobs):
    """The answers in the order of the jobs."""
    with Pool(os.cpu_count()) as pool:
        known = dict(zip(TESTED, pool.map(fit, TESTED)))
    with Pool(os.cpu_count(), _keep, (known,)) as pool:
        return pool.map(WORK[work], jobs, chunksize=1)


def seen(count):
    """For each hidden value: its name, how much of it can be told, and what chance alone gives in 1 of 20 cases."""
    found = [row for row in many("step", range(count)) if row[0] is not None]
    rows, people, values = zip(*found)
    shares, random = observe.told_apart(rows, people, values), np.random.default_rng(0)
    luck = np.array([observe.told_apart(rows, people, np.array(values)[random.permutation(len(values))]) for _ in range(100)])
    return list(zip(observe.HIDDEN, shares, np.percentile(luck, 95, axis=0)))
