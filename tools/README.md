# Recorded people

Turns the [open dataset of Georgia Tech](https://www.epic.gatech.edu/opensource-biomechanics-camargo-et-al/) into plain files for Rust.
It has 22 healthy adults on a treadmill, level ground, ramps and stairs.

1. Get the dataset. It is about 1 GB for each person, and one person is enough to start with.
2. Convert it. No MATLAB is needed.

```sh
pip install numpy pandas scipy
python tools/prepare.py <dataset> data AB06
```

`data/` is not part of this repository.

## What comes out

One file `data/<person>/<activity>/<trial>.csv` for each trial, with 200 rows per second. The first and the last second are cut off.

| Column | Meaning | Unit |
| --- | --- | --- |
| `time` | | s |
| `foot_gyro_x` to `_z`, `shank_gyro_x` to `_z` | How fast the IMU turns about its own axes | rad/s |
| `foot_accel_x` to `_z`, `shank_accel_x` to `_z` | What pushes on it, gravity included | m/s² |
| `ankle` | Angle of the ankle, toes up is positive | rad |
| `ankle_torque` | Torque of the ankle, as the dataset has it | not checked yet |
| `stride` | Since the last heel strike of the right foot, as a share of the stride | 0 to 1 |
| `since_toe_off` | The same since the last toe-off | 0 to 1 |
| `speed` | Of the belt or of the person | m/s |

`NaN` means that the lab has nothing for that moment.

## What it checks

It stops at a trial if a column is missing, if an accelerometer does not feel gravity while it hardly turns, or if the ankle moves
further than an ankle can. It goes on with the others, and lists what failed.

> **Not tried on real files yet.** The tests use made-up tables. The names of columns come from the paper's page and from other projects.

## Credit

J. Camargo, A. Ramanathan, W. Flanagan, A. Young: *A comprehensive, open-source dataset of lower limb biomechanics in multiple conditions of
stairs, ramps, and level-ground ambulation and transitions*, Journal of Biomechanics 119 (2021) 110320. Listed under CC BY 4.0.
