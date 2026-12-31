"""Six made-up people, and their walks without help."""

import numpy as np

from course.exos import fitted
from course.person import Body
from course.terrain import COURSES
from course.walk import Run

# The first three are for tests, and the others for learning.
PEOPLE = [Body(78, 1.75), Body(62, 1.63, 0.08), Body(92, 1.86, -0.08), Body(70, 1.70, 0.04), Body(85, 1.80, -0.04), Body(55, 1.58, 0.0)]
TESTED, LEARNED = (0, 1, 2), (3, 4, 5)


def run(course, person, seed=1):
    """The same person always has the same sensors. The seed changes the ground."""
    return Run(COURSES[course](np.random.default_rng(100 * seed + person)), PEOPLE[person], seed=person)


def fit(person):
    """From another walk than those of the tests."""
    return fitted(run("level", person, seed=0).go()[0])
