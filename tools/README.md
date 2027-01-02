# Recorded people

Turns the [open dataset of Georgia Tech](https://www.epic.gatech.edu/opensource-biomechanics-camargo-et-al/) into plain files for Rust.
It has 22 healthy adults on a treadmill, level ground, ramps and stairs.

1. Get the dataset, from there or from Mendeley Data, in three parts: [1](https://doi.org/10.17632/fcgm3chfff.2),
   [2](https://doi.org/10.17632/k9kvm5tn3f.2), [3](https://doi.org/10.17632/jj3r5f9pnf.2). It is about 1 GB for each person, and one person is
   enough to start with. Only the folders `imu`, `ik`, `id`, `gcRight`, `conditions` and `fp` are needed, which are 0.4 GB.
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
| `ankle_torque` | Torque of the ankle. The calf pushes the toes down, which is negative: -150 for AB06 at 1.3 m/s, who weighs 75 kg | N·m |
| `stride` | Since the last heel strike of the right foot, as a share of the stride | 0 to 1 |
| `since_toe_off` | The same since the last toe-off | 0 to 1 |
| `contact` | 1 in the row in which the right foot touches a force plate, and 0 elsewhere. Not every step is on a plate, and none on the treadmill | |
| `speed` | Of the belt. Only on the treadmill | m/s |
| `doing` | What the person does, such as `stand`, `walk` or `stairdescent`. Not on the treadmill. `idle` also has steps at the start and the end | |

`NaN` means that the lab has nothing for that moment.

## What it checks

It stops at a trial if a column is missing, if an accelerometer does not feel gravity while it hardly turns, if the ankle moves
further than an ankle can, or if the gyroscopes do not fit to how the ankle moves. It goes on with the others, and lists what failed.

## Tried on one person

Of the 143 trials of AB06, 105 can be used. **These faults are in the dataset:**

- **The gyroscope of the shank often turns the wrong way**, with the wrong sign on all three axes. In AB06 it does in all trials on the treadmill and on
  stairs, and in some of the others. The script turns it around. It knows which way is right because the ankle moves up if the foot turns around -y and
  the shank around +y. The markers of the cameras say the same for AB07, 08, 09, 11 and 17, with one trial each.
- **A gyroscope changes its sign in the middle of a trial**, from one reading to the next. 31 trials, and left out.
- **The IMUs and the cameras do not fit together.** In `treadmill_03_01`, the foot is 2.4 s behind the shank. 6 trials, and left out.
- **The cameras lost the ankle** in one trial, where it reads -70°. Left out.

**The heel strikes of the lab are not always landings.** On the floor and on ramps they come within about 15 ms of when the force plate is touched. Down
stairs the toes land first, and the lab marks the heel, 0.16 s later in the median. Use `contact` there.

So a count of steps from the raw files says more about the files than about the controller. Of AB07, 08, 11, 12, 17 and 25, 100 to 128 trials each can be used.
AB09 and AB12 have none on the treadmill. Look at what failed.

## Credit

J. Camargo, A. Ramanathan, W. Flanagan, A. Young: *A comprehensive, open-source dataset of lower limb biomechanics in multiple conditions of
stairs, ramps, and level-ground ambulation and transitions*, Journal of Biomechanics 119 (2021) 110320. Listed under CC BY 4.0.
