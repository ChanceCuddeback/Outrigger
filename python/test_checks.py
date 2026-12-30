"""Tests of the checks for observability, controllability and robustness.

The first class is quick, and tests the methods against what is known on paper. The second one draws many walks by chance, and prints what it finds.
It only runs if you ask for it, because it takes some minutes:

    DRAWS=24 python -m unittest -v test_checks

More draws give surer numbers. With 24 walks and no fall, up to 12 % could still fall.
"""

import os
import unittest

import numpy as np
from outrigger_python import Feel

from checks import control, observe, prefer, robust
from checks.draws import RANGES, draw, nominal, share_of
from checks.online import Board, dither
from checks.run import many, seen
from course.people import fit
from course.walk import DT

DRAWS = int(os.environ.get("DRAWS", 0))


def made_up_board(turns, gains=(0.0, 0.0), size=2.0, steps=60, seed=0):
    """A foot that only the motor turns, half a second in the air and half a second on the floor. The motor follows a spring and a damper, and the test
    torque. `turns` is in kg·m²."""
    random, test, n = np.random.default_rng(seed), dither(size, seed), round(steps / DT)
    muscle = dither(1.5, seed + 1, hold=0.03)
    air = np.arange(n) * DT % 1.0 < 0.5
    angle, rate, rows = 0.0, 0.0, []
    for i in range(n):
        tried = test(i) if air[i] else 0.0
        lift = -gains[0] * angle - gains[1] * rate - tried
        rows.append((rate + random.normal(0, 0.002), -lift, tried))
        # A muscle pushes as well, as fast as the test torque. Nobody knows about it.
        turning = (lift + muscle(i)) / turns if air[i] else 0.0
        rate = (rate + turning * DT) * (1.0 if air[i] else 0.9)
        angle += rate * DT
    rate, motor, tried = np.array(rows).T
    foot = np.zeros((n, 6))
    foot[:, 1] = rate
    empty = np.zeros(n)
    return Board(foot, np.zeros((n, 6)), empty, empty, motor, tried, np.where(air, 0.0, 1.0), empty + 1, ([0.0, 1.0, 0.0],) * 4)


class OnPaper(unittest.TestCase):
    def test_finds_how_hard_a_foot_is_to_turn_even_if_the_motor_answers(self):
        for turns in (0.015, 0.03):
            for gains in ((0.0, 0.0), (20.0, 1.3)):
                found, sure = observe.inertia(observe.pieces(made_up_board(turns, gains)))
                self.assertAlmostEqual(found / turns, 1, delta=0.2)
                self.assertLess(abs(found - turns), 3 * sure)
                self.assertLess(sure, 0.15 * turns)
        # Without a test torque, there is no answer.
        self.assertTrue(np.isnan(observe.inertia(observe.pieces(made_up_board(0.02, size=0.0)))[0]))

    def test_the_board_finds_it_on_its_own(self):
        feel, angle, rate, test, muscle = Feel(2.0, 0.015, 0.005, 0.08, 3), 0.0, 0.0, 0.0, dither(1.5, 4, hold=0.03)
        for n in range(round(40 / DT)):
            air = n * DT % 1.0 < 0.5
            lift = -20 * angle - 1.3 * rate - test
            test = feel.step(rate, -lift, 0.0 if air else 1.0, 1.0, DT)
            rate = rate + (lift + muscle(n)) / 0.03 * DT if air else 0.9 * rate
            angle = angle + rate * DT if air else 0.99 * angle
        value, unsure, _, believed = feel.found
        self.assertTrue(believed)
        self.assertLess(abs(value - 0.03), 3 * unsure)
        self.assertEqual(test, 0)

    def test_tells_apart_what_leaves_a_trace_and_nothing_else(self):
        random = np.random.default_rng(1)
        values, people = random.uniform(-1, 1, (60, 3)), np.arange(60) % 3
        # The first value shows up, the second only together with the third.
        rows = np.stack([values[:, 0], values[:, 1] + values[:, 2], random.normal(size=60)], 1) @ random.normal(size=(3, 8)) + 0.05 * random.normal(size=(60, 8))
        first, second, third = observe.told_apart(rows + 1000 * people[:, None], people, values)
        self.assertGreater(first, 0.9)
        self.assertLess(max(second, third), 0.75)
        # Many numbers that mean nothing must not look like an answer.
        self.assertLess(observe.told_apart(random.normal(size=(60, 200)), people, values).max(), 0.2)

    def test_the_motor_turns_a_foot_as_fast_as_newton_says(self):
        # Half of the way with full torque: angle / 2 = torque / inertia · t² / 2.
        self.assertAlmostEqual(control.least_time(0.02, 0.5, 10.0), 2 * np.sqrt(0.5 * 0.02 / 10))
        self.assertGreater(control.least_time(0.02, 0.5, 10.0, slack=0.05), control.least_time(0.02, 0.5, 10.0) + 0.02)
        self.assertEqual(control.least_time(0.02, 0.5, -1.0), np.inf)
        # The torque that needs the least energy falls in a straight line from plus to minus. Its RMS is √12 · inertia · angle / t².
        self.assertAlmostEqual(control.least_torque(0.02, 0.5, 0.15), np.sqrt(12) * 0.02 * 0.5 / 0.15**2, places=3)
        self.assertAlmostEqual(control.least_torque(0.02, 0.5, 0.15, damping=1e-4), control.least_torque(0.02, 0.5, 0.15), places=1)

    def test_a_loose_cuff_takes_control_away(self):
        self.assertEqual(control.reachable(*control.plant(0.02, 300.0, 3.0)), 4)
        # In the slack, foot and frame only turn against each other.
        self.assertEqual(control.reachable(*control.plant(0.02, 0.0, 0.0)), 2)

    def test_the_delay_margin_is_that_of_a_spring_and_a_damper(self):
        # Without a cuff that gives, the gain passes 1 at ω·√(2 + √5), and atan(2·√(2 + √5)) is left of the phase.
        speed = np.sqrt(2 + np.sqrt(5))
        known = np.arctan(2 * speed) / (robust.SETTLED / 0.15 * speed)
        self.assertAlmostEqual(robust.delay_margin(0.02, 0.02) / known, 1, delta=0.01)
        self.assertLess(robust.delay_margin(0.01, 0.02), 0.65 * known)

    def test_a_shaking_foot_is_what_the_margin_warns_of(self):
        margin = robust.delay_margin(0.02, 0.02)
        for late, shakes in ((0.8 * margin, False), (1.2 * margin, True)):
            quick, dt = robust.SETTLED / 0.15, 1e-4
            angle, rate, waiting = 0.1, 0.0, [0.0] * round(late / dt)
            for _ in range(20_000):
                waiting.append(-(quick**2) * angle - 2 * quick * rate)
                rate += waiting.pop(0) * dt
                angle += rate * dt
            self.assertEqual(abs(angle) + abs(rate) / quick > 0.1, shakes)

    def test_draws_stay_within_their_limits_and_repeat(self):
        for number in range(50):
            one = draw(number)
            self.assertEqual(one, draw(number))
            for name, (least, _, most) in RANGES.items():
                self.assertTrue(least <= one.value(name) <= most)
        for name, (_, middle, _) in RANGES.items():
            self.assertEqual(nominal("level", 0).value(name), middle)
        self.assertEqual(nominal("level", 0).size(), 0)
        # The rule of three: no case among n means less than about 3 / n.
        self.assertAlmostEqual(share_of(0, 100), 0.03, delta=0.001)

    def test_a_board_cannot_be_changed_and_knows_no_truth(self):
        board = made_up_board(0.02, steps=1)
        with self.assertRaises(ValueError):
            board.motor[0] = 1
        self.assertEqual(set(Board.__dataclass_fields__), {"foot", "shank", "encoder", "distance", "motor", "tried", "hold", "trust", "hinge"})


class Tuning(unittest.TestCase):
    def test_the_board_sees_how_hard_the_foot_lands(self):
        ground, person, value, fell, rows = prefer.walk(("downhill short", 0, 0.15, 1, fit(0)))
        self.assertIsNone(fell)
        self.assertGreater(len(rows), 6)
        # In m/s, by gyroscope and accelerometer, and by the simulation.
        self.assertLess(np.abs(rows[:, 1] - rows[:, 5]).mean(), 0.4)
        self.assertGreater(np.corrcoef(rows[:, 1], rows[:, 5])[0, 1], 0.6)

    def test_keeps_only_what_is_better(self):
        # A foot that lands with 1 m/s for 0.15 s, and softer or harder for longer times.
        for slope, keeps in ((-4.0, True), (4.0, True), (0.0, False)):
            walked = [("level", 0, x, None, np.tile([0.09, 1 + slope * (x - 0.15), 0, 1, 0.05, 1 + slope * (x - 0.15)], (50, 1))) for x in (0.12, 0.16, 0.20)]
            for number, one in enumerate(walked):
                one[4][:, 1] += np.random.default_rng(number).normal(0, 0.05, 50)
            found = [prefer.tune(prefer.Strides(walked, "level", 0, seed)) for seed in range(30)]
            kept = np.mean([one[1] for one in found])
            self.assertTrue(kept > 0.8 if keeps else kept < 0.2, (slope, kept))
            if keeps:
                self.assertTrue(all((one[0] > 0.15) == (slope < 0) for one in found if one[1]))


@unittest.skipUnless(DRAWS, "takes some minutes. Set DRAWS=24 to run it")
class ByChance(unittest.TestCase):
    def test_observability(self):
        found = {name: (share, luck) for name, share, luck in seen(max(DRAWS, 24))}
        print("\nhow much of a hidden value the board could tell at best:", ", ".join(f"{name} {share:.2f} (chance {luck:.2f})" for name, (share, luck) in found.items()))
        # Somebody twice as heavy with twice the force walks the same way, so no motion sensor can weigh a person.
        self.assertLess(found["weight"][0], 0.3)
        rows = np.array(many("inertia", [(number, True) for number in range(DRAWS)]))
        good = np.isfinite(rows[:, 0])
        print(f"weak shin, foot feels like {np.median(rows[good, 0]):.3f} kg·m² (alone {rows[:, 2].mean():.3f}), sure to ±{np.median(rows[good, 1]):.3f}, no answer in {(~good).sum()} of {DRAWS}")
        self.assertGreater(good.mean(), 0.9)
        # It cannot be easier to turn than the foot alone.
        self.assertGreater(np.median(rows[good, 0]), 0.9 * rows[:, 2].mean())

    def test_controllability(self):
        time, torque, tight, slack = control.drawn(100 * DRAWS).T
        print(f"\ntoes up within {1000 * np.median(time):.0f} ms, {1000 * np.percentile(time, 95):.0f} ms for 19 of 20; for 150 ms it takes {np.percentile(torque, 95):.1f} N·m (RMS) for 19 of 20")
        self.assertTrue((tight == 4).all() and (slack == 2).all())
        print(f"{np.mean(time > 0.15):.0%} of the draws cannot do it within the 150 ms that the lift wants")
        # The toes have to be up when the foot swings past the other leg, about 0.2 s after it has left the floor.
        self.assertLess(np.percentile(time, 95), 0.2)

    def test_robustness(self):
        margins = robust.drawn_margins(20 * DRAWS)
        print(f"\nthe lift may be late by {1000 * np.median(margins):.0f} ms, {1000 * np.percentile(margins, 5):.0f} ms for 19 of 20, {1000 * margins.min():.0f} ms for the worst")
        self.assertGreater(margins.min(), 0.006)
        for weak in (False, True):
            found = many("judge", [draw(number, weak) for number in range(DRAWS)])
            falls = [row for row in found if row["fell"] is not None]
            up = [row for row in found if row["fell"] is None]
            print(
                f"{'drop foot' if weak else 'healthy'}: {len(falls)} of {DRAWS} fell, at most {share_of(len(falls), DRAWS):.0%} would; "
                f"shape {np.median([row['shape'] for row in up]):.2f}, least {min(row['shape'] for row in up):.2f}; trust at least {min(row['trust'] for row in up):.2f}"
            )
            self.assertLessEqual(len(falls), 0.1 * DRAWS if weak else 0)
            self.assertGreater(np.median([row["shape"] for row in up]), 0.85)


if __name__ == "__main__":
    unittest.main()
