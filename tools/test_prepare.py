"""Tests of prepare.py, with made-up tables. Run: python -m unittest discover tools"""

import math
import unittest

import numpy as np
import pandas as pd

import prepare


def tables(gravity=1.0, seconds=10.0):
    """A leg that swings once per second, and rests in between. Not a real person."""
    t = np.arange(0, seconds, 0.005)
    swing = np.where(t % 1 > 0.6, np.sin((t % 1 - 0.6) / 0.4 * math.pi), 0)
    # Toes up is a turn around -y. The foot turns 0.1 s after the shank, so the ankle moves. It is the sum of the difference, without the drift.
    turn = {"shank": 5 * swing, "foot": 5 * np.roll(swing, 20)}
    ankle = np.degrees(np.cumsum(turn["foot"] - turn["shank"]) * 0.005)
    imu = {"Header": t}
    for part in ("foot", "shank"):
        for axis in "XYZ":
            imu[f"{part}_Gyro_{axis}"] = -turn[part] if axis == "Y" else 0 * t
            imu[f"{part}_Accel_{axis}"] = gravity * (1 + swing) if axis == "Z" else 0 * t
    slow = np.arange(0, seconds, 0.01)
    return {
        "imu": pd.DataFrame(imu),
        "ik": pd.DataFrame({"Header": t, "ankle_angle_r": ankle}),
        "id": pd.DataFrame({"Header": slow, "ankle_angle_r_moment": 80 * np.sin(slow)}),
        "gcRight": pd.DataFrame({"Header": t, "HeelStrike": 100 * (t % 1), "ToeOff": 100 * ((t + 0.4) % 1)}),
        "conditions": pd.DataFrame({"Header": np.array([0, seconds]), "Speed": [0.5, 1.5]}),
    }


class Convert(unittest.TestCase):
    def test_columns_and_units(self):
        given = tables()
        out = prepare.convert(given)
        self.assertEqual(list(out.columns), prepare.COLUMNS)
        rest = out[out.stride.between(0.1, 0.5)]
        np.testing.assert_allclose(rest.foot_accel_z, 9.81, rtol=1e-6)
        np.testing.assert_allclose(out.ankle, np.radians(np.interp(out.time, *given["ik"].to_numpy().T)), atol=1e-9)
        np.testing.assert_allclose(out.speed, 0.5 + out.time / 10, atol=1e-9)
        self.assertLessEqual(out.stride.max(), 1)

    def test_accelerometer_that_already_reads_in_si(self):
        out = prepare.convert(tables(gravity=9.81))
        np.testing.assert_allclose(out[out.stride.between(0.1, 0.5)].foot_accel_z, 9.81, rtol=1e-6)

    def test_stops_if_the_unit_is_unknown(self):
        with self.assertRaisesRegex(ValueError, "accelerometer.*foot"):
            prepare.convert(tables(gravity=3.0))

    def test_stops_if_the_ankle_moves_too_far(self):
        bad = tables()
        bad["ik"]["ankle_angle_r"] *= 9
        with self.assertRaisesRegex(ValueError, "cameras lost it"):
            prepare.convert(bad)

    def test_stops_if_an_imu_is_out_of_step(self):
        late = tables()
        for name in late["imu"].columns:
            if name.startswith("foot"):
                late["imu"][name] = np.roll(late["imu"][name], 90)
        with self.assertRaisesRegex(ValueError, "do not fit to the cameras"):
            prepare.convert(late)

    def test_turns_an_inverted_gyroscope_around(self):
        right = prepare.convert(tables())
        for part in ("foot", "shank"):
            given = tables()
            for axis in "XYZ":
                given["imu"][f"{part}_Gyro_{axis}"] *= -1
            pd.testing.assert_frame_equal(prepare.convert(given), right)

    def test_stops_if_a_gyroscope_changes_its_sign(self):
        given = tables()
        # In the middle of a swing.
        given["imu"].loc[given["imu"].Header > 4.8, "shank_Gyro_Y"] *= -1
        with self.assertRaisesRegex(ValueError, "shank changes its sign at 4.8"):
            prepare.convert(given)

    def test_off_the_treadmill_there_are_words_and_no_speed(self):
        given = tables()
        given["conditions"] = pd.DataFrame({"Header": [0.0, 5.0, 8.0], "Label": ["idle", "walk", "idle"]})
        out = prepare.convert(given)
        self.assertTrue(out.speed.isna().all())
        self.assertEqual(set(out.doing[out.time < 4.99]), {"idle"})
        self.assertEqual(set(out.doing[out.time.between(5.01, 7.99)]), {"walk"})
        self.assertEqual(set(out.doing[out.time > 8.01]), {""})

    def test_knows_when_the_foot_touches_a_plate(self):
        given = tables()
        t = np.arange(0, 10, 0.001)
        # The right foot lands 0.1 s before the lab says so at 3 s, and the other one half a second later. At 6.9 s, something light falls down.
        right, left, light = (np.where((t >= a) & (t < a + 0.6), force, 0) for a, force in ((2.9, 700), (3.45, 700), (6.9, 100)))
        given["fp"] = pd.DataFrame({"Header": t, "FP1_vy": right + light, "FP2_vy": left, "FP1_vx": right})
        out = prepare.convert(given)
        np.testing.assert_allclose(out.time[out.contact == 1], [2.9], atol=0.006)

    def test_cuts_a_second_at_both_ends(self):
        out = prepare.convert(tables())
        self.assertAlmostEqual(out.time.min(), 1.0, places=6)
        self.assertAlmostEqual(out.time.max(), 8.995, places=6)

    def test_a_phase_is_not_smeared_where_it_starts_anew(self):
        given = tables()
        given["gcRight"]["Header"] += 0.0025  # between two readings of the IMU
        stride = prepare.convert(given).stride.to_numpy()
        down = np.diff(stride)[np.diff(stride) < 0]
        self.assertEqual(len(down), 8)
        self.assertTrue((down < -0.98).all())

    def test_what_the_lab_does_not_have_is_nan(self):
        given = tables()
        given["id"] = None
        given["ik"] = given["ik"][given["ik"].Header < 5]
        out = prepare.convert(given)
        self.assertTrue(out.ankle_torque.isna().all())
        self.assertTrue(out.ankle[out.time > 5.01].isna().all())
        self.assertTrue(out.ankle[out.time < 4.99].notna().all())

    def test_names_a_missing_column(self):
        bad = tables()
        del bad["imu"]["shank_Gyro_Y"]
        with self.assertRaisesRegex(ValueError, "shank_Gyro_Y"):
            prepare.convert(bad)


class Table(unittest.TestCase):
    def test_finds_the_table_among_other_lists(self):
        def cell(*entries):
            out = np.empty((1, len(entries)), object)
            for i, entry in enumerate(entries):
                out[0, i] = entry
            return out

        # MATLAB's characters come one by one, and its columns upright.
        names = cell(np.array([list("Header")]), np.array([list("Speed")]))
        dimensions = cell(np.array([list("Row")]), np.array([list("Variables")]))
        numbers = cell(np.array([[0.0], [0.1], [0.2]]), np.array([[1], [2], [3]], "uint8"))
        content = np.empty((1, 1), [("MCOS", object)])
        content[0, 0]["MCOS"] = cell(dimensions, np.array([[1, 2, 3]]), names, numbers)
        table = prepare.table_in(content)
        self.assertEqual(table.to_dict("list"), {"Header": [0, 0.1, 0.2], "Speed": [1, 2, 3]})
        self.assertIsNone(prepare.table_in(dimensions))


    def test_reads_a_column_of_words(self):
        def cell(*entries):
            out = np.empty((len(entries), 1), object)
            out[:, 0] = entries
            return out

        names = cell(np.array(["Header"]), np.array(["Label"]))
        columns = cell(np.array([[0.0], [0.1]]), cell(np.array(["idle"]), np.array(["walk"])))
        table = prepare.table_in(cell(names, columns))
        self.assertEqual(table.to_dict("list"), {"Header": [0, 0.1], "Label": ["idle", "walk"]})

    def test_reads_past_what_follows_the_table(self):
        """The real files have a second nameless variable behind the one with the table."""
        import io
        import tempfile

        import scipy.io

        def nameless(value):
            """A variable as MATLAB stores it, without its name."""
            file = io.BytesIO()
            scipy.io.savemat(file, {"a": value})
            named = file.getvalue()[128:]
            tag = bytes([1, 0, 1, 0]) + b"a\0\0\0"
            self.assertEqual(named.count(tag), 1)
            return named.replace(tag, bytes([1, 0, 0, 0, 0, 0, 0, 0]))

        def cell(*entries):
            out = np.empty((1, len(entries)), object)
            out[0, :] = entries
            return out

        content = cell(cell("Header", "Speed"), cell(np.array([[0.0], [0.1]]), np.array([[1.0], [2.0]])))
        inner = b"\0\x01IM" + b"\0" * 4 + nameless(content) + nameless(np.zeros((1, 3)))
        with tempfile.NamedTemporaryFile(suffix=".mat") as file:
            file.write(b" " * 116 + b"\0" * 8 + b"\0\x01IM" + nameless(np.frombuffer(inner, "uint8")[None]))
            file.flush()
            self.assertEqual(prepare.read_table(file.name).to_dict("list"), {"Header": [0, 0.1], "Speed": [1, 2]})


class Files(unittest.TestCase):
    def test_finds_trials_whatever_the_case_of_the_names(self):
        import pathlib
        import tempfile

        with tempfile.TemporaryDirectory() as folder:
            trial = pathlib.Path(folder, "part 1", "AB06", "10_09_18", "treadmill")
            for sensor, name in (("imu", "treadmill_01_01.mat"), ("ik", "Treadmill_01_01.mat")):
                (trial / sensor).mkdir(parents=True)
                (trial / sensor / name).touch()
            found = list(prepare.trials(pathlib.Path(folder), ["AB06"]))
            self.assertEqual(len(found), 1)
            subject, activity, name, files = found[0]
            self.assertEqual((subject, activity, name), ("AB06", "treadmill", "treadmill_01_01"))
            self.assertEqual(files["ik"].name, "Treadmill_01_01.mat")
            self.assertIsNone(files["id"])
            self.assertEqual(list(prepare.trials(pathlib.Path(folder), ["AB07"])), [])


if __name__ == "__main__":
    unittest.main()
