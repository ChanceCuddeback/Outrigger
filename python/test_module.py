"""Python has to get the same torque as Rust. Run: python -m unittest test_module, after `maturin develop`."""

import csv
import pathlib
import subprocess
import unittest

import outrigger_python as outrigger

HERE = pathlib.Path(__file__).parent
LIMITS = [25.0, 10.0, 20.0, 500.0]


def readings():
    with open(HERE / "../recordings/tests/data/simulated.csv", encoding="utf8") as file:
        for row in csv.DictReader(file):
            yield [[float(row[f"{part}_{kind}_{axis}"]) for kind in ("gyro", "accel") for axis in "xyz"] for part in ("foot", "shank")]


class Module(unittest.TestCase):
    def test_the_simulated_lidar_looks_where_the_board_thinks(self):
        import numpy as np

        from course.lidar import MOUNTS, Lidar, ways

        eye = Lidar()
        _, forward, up = MOUNTS[eye.mount]
        rows = ((np.arange(eye.rows) + 0.5) / eye.rows - 0.5) * eye.tall
        columns = ((np.arange(eye.first, eye.first + eye.used) + 0.5) / eye.columns - 0.5) * eye.wide
        hits = iter(np.array([forward, up]) + 0.5 * ways(eye)[:, [0, 2]])
        for along in rows:
            for across in columns:
                np.testing.assert_allclose(outrigger.point(along, across, 0.5), next(hits), atol=1e-5)
        # The first zone that is left out may see the foot.
        self.assertIsNone(outrigger.point(0.0, columns[0] - eye.wide / eye.columns, 0.5))

    def test_same_torque_as_rust(self):
        fit = outrigger.Fitting()
        self.assertIsNone(fit.hinge())
        for foot, shank in readings():
            fit.add(foot, shank)
        exo = outrigger.Exo(fit.hinge(), "profile", [15, 0.5, 0.85, 0.95], LIMITS)
        ours = [exo.step(foot, shank, 0.008) for foot, shank in readings()]
        self.assertGreater(max(ours), 14)
        command = ["cargo", "run", "--quiet", "--release", "--example", "torque"]
        rust = subprocess.run(command, cwd=HERE.parent / "recordings", check=True, capture_output=True, text=True)
        self.assertEqual(ours, [float(line) for line in rust.stdout.split()])

    def test_the_motor_is_late_and_rubs_and_gets_warm(self):
        motor, weak = outrigger.Motor(), outrigger.Motor(air=40.0, strength=0.85, sticks=0.5, rubs=0.0)
        # 1232.6 g·cm² behind gears of 8:1.
        self.assertAlmostEqual(motor.inertia, 1232.6e-7 * 64)
        first, _ = motor.step(10.0, 0.0, 0.0046)
        # After one time constant, 63 % of the current is there.
        self.assertAlmostEqual(first / 10, 0.63, delta=0.03)
        for _ in range(100):
            torque, drag = motor.step(10.0, 0.0, 0.002)
            less, same = weak.step(-10.0, 0.0, 0.002)
        self.assertAlmostEqual(torque, 10.0, delta=0.02)
        self.assertAlmostEqual(drag, 0.75 + 0.088 * 10, delta=0.01)
        # Its housing is 15 K warmer, and warm magnets are 0.11 % weaker for each K.
        self.assertAlmostEqual(less, -8.5 * (1 - 15 * 0.0011), delta=0.02)
        self.assertEqual(same, 0.5)
        self.assertGreater(motor.winding, motor.housing)
        self.assertGreater(motor.housing, 25.0)
        before = motor.winding
        with self.assertRaises(ValueError):
            motor.step(float("nan"), 0.0, 0.002)
        self.assertEqual(motor.winding, before)

    def test_says_what_is_wrong(self):
        hinge = [[0, 1, 0], [0, 1, 0], [0, 0, 1], [0, 0, 1]]
        with self.assertRaisesRegex(ValueError, "no law push with 1 numbers"):
            outrigger.Exo(hinge, "push", [1], LIMITS)
        with self.assertRaisesRegex(ValueError, "no law shaping with 38 numbers"):
            outrigger.Exo(hinge, "shaping", [1] * 38, LIMITS)
        outrigger.Exo(hinge, "shaping", [1] * 39, LIMITS)
        # This law needs an insole.
        insole = ([0.03 * i - 0.04 for i in range(8)], 0.01)
        with self.assertRaisesRegex(ValueError, "no law amplified"):
            outrigger.Exo(hinge, "amplified", [1] * 61, LIMITS)
        outrigger.Exo(hinge, "amplified", [1] * 61, LIMITS, insole)
        exo = outrigger.Exo(hinge, "rest", [], LIMITS)
        with self.assertRaisesRegex(ValueError, "no time"):
            exo.step([0] * 6, [0] * 6, float("nan"))
        self.assertEqual(exo.step([float("nan")] * 6, [0] * 6, 0.002), 0)

    def test_learns_the_scale_of_an_insole(self):
        fit = outrigger.Fitting()
        self.assertIsNone(fit.scale())
        # Half of the time in the air, and 800 otherwise.
        for i in range(10_000):
            fit.add_insole([100.0 if i % 500 < 250 else 0.0] * 8, 0.002)
        self.assertAlmostEqual(fit.scale() * 800, 9.81, places=2)


    def test_an_insole_says_how_hard_the_calf_works(self):
        # The feet take turns for 0.5 s each, and push right on the third row, which feels a fifth of the force.
        calves = [outrigger.Calf(80.0, -0.055) for _ in range(2)]
        place = outrigger.device()["rows"][2] - 0.055
        said = [None, None]
        for i in range(5_000):
            for foot in (0, 1):
                on = (i // 100) % 2 == foot
                cells = [80.0 * 9.81 / 15 if on and 6 <= k < 9 else 0.0 for k in range(12)]
                calves[foot].hear(said[1 - foot] and said[1 - foot][1])
                said[foot] = calves[foot].step(cells, 0.005)
        calf, force, sure = said[1]
        self.assertAlmostEqual(calf, 80 * 9.81 * place, delta=3)
        self.assertAlmostEqual(force, 1, places=1)
        self.assertGreater(sure, 0.9)
        self.assertIsNone(calves[0].step([float("nan")] * 12, 0.005))


if __name__ == "__main__":
    unittest.main()
