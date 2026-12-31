# Recorded people: implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Rust finds steps and the ankle angle from the IMUs on foot and shank of 22 recorded people, and says how good it is.

**Architecture:** A Python script turns the dataset into plain files once. The package `recordings` reads them. The logic itself is in `crates/outrigger`, `no_std`, as Skeg `Controller`s that see one reading at a time, so the same code runs on the chip.

**Tech stack:** Rust (edition 2024), Skeg, Trimline, Python 3.11 with SciPy and pandas for the script.

**Spec:** [Exoskeleton control in Rust: design](https://claude.ai/artifact/K4DMCdbi9qKmjwdvdoyLs5), step 1 of its order of work.

## Global constraints

- `crates/outrigger`: `no_std`, no heap, no `unsafe`. It must build for `thumbv7em-none-eabihf` in CI. The ESP32-S3 needs another compiler, and comes with its firmware.
- `trimline = { git = "https://github.com/ChanceCuddeback/Trimline", rev = "64d5e292ac6b3bb1325d2490795fc8156993ad14" }`, and Skeg from there, as `trimline::skeg`.
- Only past readings. A filter that looks ahead is not allowed anywhere but in the reference.
- Units: s, rad, rad/s, m/s², N·m. Flexion is positive (dorsiflexion at the ankle).
- MIT or Apache, as you like. Every file with recorded data names the dataset: Camargo et al., J. Biomech. 119 (2021) 110320, CC BY 4.0.
- Comments and docs in plain, short English. State units, limits and what does not work.
- Branch `feature/recorded-people`, pull request into `dev`.

## What is known about the data, and what is not

- Folders are `ABxx/<session>/<treadmill|levelground|ramp|stair>/<imu|ik|id|fp|gcRight|conditions>/<trial>.mat`. The case of file names varies.
- Each file holds one MATLAB `table`. SciPy cannot read it as such. `read_mat_table` in `data/prep/build_compact_files.py` of [imu-gait-detection](https://github.com/vk-1403/imu-gait-detection) shows a way of about 15 lines. That project has no license, so write our own.
- `imu` has 200 rows per second: `Header` (s), `foot_Gyro_X` to `_Z`, `foot_Accel_X` to `_Z`, and the same for `shank`, `thigh` and `trunk`. `gcRight` has `HeelStrike` and `ToeOff`, each 0 to 100 % since the last one. `conditions` has `Speed` in m/s. `fp` has 1000 rows per second.
- **Not known yet:** units of the accelerometer, axes and signs of the IMUs, names and units of the ankle in `ik` and `id`. Task 1 finds out and writes it down.
- How well others do on it, for heel strikes: mean errors of 15 to 29 ms for the better methods. Those may look ahead.

## Review focus

1. A trial with missing readings or NaN: it goes on, and no event comes from the gap. (Task 3)
2. A person who stands, turns or shuffles: no heel strikes are made up. (Task 3)
3. An IMU that is mounted the other way round: the answer stays the same. (Task 4)
4. A file with a missing column or of another subject layout: an error names file and column. (Task 2)
5. Very slow walking (0.5 m/s): steps are still found, or the report says that they are not. (Task 5)

## Files

| File | What it is for |
| --- | --- |
| `tools/prepare.py`, `tools/README.md` | MATLAB tables to plain files; how to get the dataset; what its columns mean |
| `recordings/src/trial.rs` | One recorded trial |
| `recordings/src/score.rs` | Compares events and angles with the lab |
| `recordings/src/bin/steps.rs` | The table for all people |
| `recordings/tests/data/ab06.csv` | 30 s of one person on the treadmill, with credit |
| `crates/outrigger/src/steps.rs` | Heel strike, foot flat, toe-off |
| `crates/outrigger/src/ankle.rs` | Angle and rate of a joint from two IMUs |

---

### Task 1: From MATLAB to plain files

**Files:** create `tools/prepare.py`, `tools/README.md`, `recordings/tests/data/ab06.csv`; add `docs/DESIGN.md`, `docs/plans/`

**Interfaces:**
- Produces: for each trial a CSV with a header line and 200 rows per second, `NaN` where the lab has nothing: `time`, `foot_gyro_{x,y,z}`, `foot_accel_{x,y,z}`, `shank_gyro_{x,y,z}`, `shank_accel_{x,y,z}`, `ankle` (rad), `ankle_torque` (N·m), `stride` (0 to 1 since heel strike), `since_toe_off` (0 to 1), `speed` (m/s).

- [ ] **Step 1:** Write `prepare.py <dataset> <output> [ABxx ...]`. It resamples `conditions` to the times of `imu`, and cuts the first and last second.
- [ ] **Step 2:** Let it check what it assumes, and stop with a clear message if it is wrong: in the quietest second of each trial, the accelerometer reads 9.81 m/s² ± 5 % after conversion. The ankle moves between −50° and 40°.
- [ ] **Step 3:** Run it on AB06. Write units, axes and signs into `tools/README.md`.
- [ ] **Step 4:** Cut 30 s at a steady speed near 1.2 m/s for the tests. Commit: `turn the dataset into plain files`

### Task 2: Read a trial

**Files:** create the workspace `Cargo.toml`, `AGENTS.md`, `CLAUDE.md`, `clippy.toml`, `.github/workflows/ci.yml`, `recordings/Cargo.toml`, `recordings/src/{lib,trial}.rs`

**Interfaces:**
- Produces:

```rust
pub struct Moment { pub time: f64, pub foot: Imu<f32>, pub shank: Imu<f32>,
    pub ankle: f32, pub ankle_torque: f32, pub speed: f32 }
pub struct Trial { pub name: String, pub moments: Vec<Moment>, pub heel_strikes: Vec<f64>, pub toe_offs: Vec<f64> }
impl Trial { pub fn read(path: &Path) -> Result<Self, TrialError>; }
```

- [ ] **Step 1: Failing tests:** `reads_thirty_seconds` (5800 to 6200 moments, 20 to 35 heel strikes, a toe-off between any two of them); `names_the_missing_column` (without `shank_gyro_y`, the error contains the file and that name).
- [ ] **Step 2:** Implement. A heel strike is where `stride` falls by more than half. CI: format, Clippy, tests, docs, and the build for the chip.
- [ ] **Step 3:** Tests pass. Commit: `read recorded trials`

### Task 3: Steps

**Files:** create `crates/outrigger/{Cargo.toml,README.md,src/lib.rs,src/steps.rs}`, `recordings/src/score.rs`, `recordings/tests/steps.rs`

**Interfaces:**
- Produces:

```rust
pub enum Phase { Swing, HeelStrike, Flat, HeelOff }           // HeelStrike: from first contact until the foot is flat
pub struct Gait { pub phase: Phase, pub since_strike: f32, pub stance: Option<f32> }  // s, and 0 to 1 from recent steps
/// Input: how fast the foot and the shank turn about the ankle, in rad/s. Positive is toes up, and shank forward.
impl Controller for Steps { type Scalar = f32; type Input = [f32; 2]; type Output = Gait; type State = StepsState; }

pub struct Timing { pub found: f64, pub made_up: u32, pub mean_error: f64, pub late: f64 }   // share, count, s, s
pub fn compare(lab: &[f64], ours: &[f64], within: f64) -> Timing;
```

- [ ] **Step 1: Failing tests**
    - On `ab06.csv`: every heel strike within 100 ms, none made up, a mean error of at most 30 ms.
    - `standing_makes_no_steps`: 60 s of noise like that of the sensor, and 60 s of slow sway with 0.3 rad/s.
    - `a_gap_makes_no_step`: with 300 ms of NaN in mid-swing, the next heel strike is still found, and none comes from the gap.
    - `saving_and_restoring_changes_nothing`: as for every `Controller`.
- [ ] **Step 2:** Implement with the known marks of a step: the shank turns forward fastest in mid-swing. Heel strike is the first moment after that when the foot stops turning toes-up and slaps down. Flat is when the foot hardly turns. Toe-off is when it turns toes-down fastest. Thresholds adapt to the size of the last swings, so slow walking works too.
- [ ] **Step 3:** Tests pass. Print how late the events are noticed, and put that into the README. Commit: `find steps from two gyroscopes`

### Task 4: The ankle angle

**Files:** create `crates/outrigger/src/ankle.rs`, `recordings/tests/ankle.rs`

**Interfaces:**
- Produces:

```rust
pub struct Hinge { pub on_shank: Vector3<f32>, pub on_foot: Vector3<f32>, pub zero: f32 }   // the axis in both IMUs, and the angle at rest
impl FindHinge { pub fn new() -> Self; pub fn add(&mut self, shank: &Imu<f32>, foot: &Imu<f32>); pub fn hinge(&self) -> Option<Hinge>; }
pub struct Ankle { pub angle: f32, pub rate: f32, pub shank_tilt: f32 }
impl Controller for JointAngle { type Scalar = f32; type Input = [Imu<f32>; 2]; type Output = Ankle; type State = JointAngleState; }
```

- [ ] **Step 1: Failing tests**
    - `is_exact_with_perfect_sensors`: a made-up leg that swings about a known hinge, in `f64`-computed readings: 0.2° at most.
    - `finds_the_hinge_of_a_real_ankle`: from the first 10 s of `ab06.csv`, then at most 5° RMS over the rest, after a constant offset is taken away.
    - `does_not_care_how_it_is_mounted`: both IMUs turned by random rotations give the same angle to 0.1°.
- [ ] **Step 2:** Implement. The rate is the difference of both gyroscopes along the hinge. The angle is its sum, pulled slowly towards the difference of both tilts from Trimline's `AttitudeFilter`. The hinge is the direction in which both turn most (the largest singular vector of the readings), with the sign from how the shank swings.
- [ ] **Step 3:** Tests pass. Commit: `work out the ankle angle from two IMUs`

### Task 5: All people

**Files:** create `recordings/src/bin/steps.rs`; update `README.md`

- [ ] **Step 1:** `cargo run --release --bin steps -- <folder>` prints for each person and activity: heel strikes found within 100 ms, made up, mean error, how late they are noticed, and the error of the ankle angle. Then the same for the whole dataset, and for speeds below 0.8, from 0.8 to 1.3, and above 1.3 m/s.
- [ ] **Step 2:** Tune only on AB06 to AB15, and report the other people apart.
- [ ] **Step 3:** Compare with the goals of the design. If one is missed, write down by how much and why, and do not change the goal. Put the table into the README.
- [ ] **Step 4:** Commit: `judge steps and ankle angle on 22 people`, and open the pull request.

### Task 6: What is general goes to Trimline

- [ ] **Step 1:** `Hinge`, `FindHinge` and `JointAngle` know nothing about ankles. Open a pull request in Trimline that adds them as `trimline::joint`, with the tests that need no recordings. This needs access to that repository.
- [ ] **Step 2:** After it is merged, use them from there and delete `ankle.rs`, except for names and signs. Task 5 gives the same table as before.

## Not in this step

Controllers, limits, motor and MyoAssist. The bridge has been tried out: the scripts are in `prototype/bridge/`.
