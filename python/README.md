# outrigger for Python

The controllers of `outrigger` as a Python module, and two simulated persons to put them on. Python calls the same Rust code that a chip runs.

- `course` has a person who walks over slopes, stairs and logs, and stops in between. It only needs MuJoCo.
- `bench` uses the person with muscles and reflexes of [MyoAssist](https://github.com/neumovelab/myoassist), on level ground. MyoAssist stays as
  it is.

## Slopes, stairs and logs

```sh
cd python
pip install maturin mujoco numpy scipy
maturin develop --release
python -m unittest test_module test_course test_checks
```

| Command | What it does | How long on two cores |
| --- | --- | --- |
| `python -m course.compare` | Three people on eight grounds, with each controller | 20 minutes |
| `python -m course.drop` | Healthy people and drop foot, with and without a motor that lifts the toes | 10 minutes |
| `python -m course.broken` | Breaks one sensor after another | 5 minutes |
| `python -m course.learn` | Learns the correction of the torque from three other people | 10 minutes |
| `DRAWS=24 python -m unittest -v test_checks` | Optional tests of observability, controllability and robustness, with walks drawn by chance | 6 minutes |
| `python -m checks 48` | The same, and prints the numbers | 12 minutes |
| `MUJOCO_GL=egl python -m course.film walk.mp4` | A video. It also needs FFmpeg, Pillow and Matplotlib | 5 minutes |

### What came out so far

On December 29, 2026, with motors on both legs. *Shape* says how much the torque of the motor looks like what the ankle has to hold: 1 is the
same shape. *Effort* is the average of the squared torque of the calf, compared to walking without help. Nobody fell.

| Ground | PJMC | Timed push | Reactive, physics alone | Reactive | IMUs only | IMUs and distance | All-knowing |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Level | 0.97, -29 % | 0.72, -18 % | 0.92, -22 % | 0.92, -21 % | 0.83, -15 % | 0.88, -15 % | 1.00, -27 % |
| Level, fast | 0.95, -29 % | 0.62, -12 % | 0.93, -24 % | 0.94, -23 % | 0.88, -15 % | 0.88, -15 % | 0.99, -25 % |
| 6° up | 0.97, -28 % | 0.70, -17 % | 0.98, -26 % | 0.99, -24 % | 0.91, -17 % | 0.91, -16 % | 1.00, -26 % |
| 6° down | 0.97, -30 % | 0.69, -16 % | 0.98, -25 % | 0.98, -24 % | 0.91, -15 % | 0.92, -15 % | 1.00, -26 % |
| Stairs up | 0.98, -30 % | 0.64, -13 % | 0.99, -25 % | 0.99, -24 % | 0.97, -19 % | 0.97, -18 % | 1.00, -26 % |
| Stairs down | 0.98, -31 % | 0.63, -13 % | 0.99, -26 % | 0.99, -25 % | 0.94, -16 % | 0.94, -16 % | 1.00, -27 % |
| Over logs | 0.98, -30 % | 0.52, -13 % | 0.99, -26 % | 0.99, -25 % | 0.94, -19 % | 0.94, -19 % | 1.00, -27 % |
| Stop and go | 0.97, -30 % | 0.39, -7 % | 0.98, -26 % | 0.98, -25 % | 0.83, -14 % | 0.88, -16 % | 1.00, -27 % |

- **PJMC** (proportional joint moment control, as in OpenExo) multiplies the push of the toes with a number. That is hard to beat here. The reactive
  controller has the better shape on slopes, stairs and logs, and the worse one on level ground, where false alarms cost it. PJMC takes more off
  the calf, but its motor also works 17 to 33 % harder.
- **The all-knowing** one gets the true torque of the ankle and has no limit on how fast it changes.
- **The correction that was learned is not worth it.** It makes the error of the torque 8 to 18 % smaller on people and grounds that it has never
  seen. In the table, that changes nothing.

> An earlier version of this table had a person whose push went back and forth under the flat foot, and who hopped when the heel came up. Real
> people do neither. Now the ankle has one smooth hump in each step, which is highest at 1.2 to 1.7 N·m/kg.

It lets go when a sensor breaks. This is for one sensor of the right leg, on all grounds and people:

| Broken | Noticed | After, in the middle and at most |
| --- | --- | --- |
| **Nothing** | **17 %** | false alarms in 4 of 24 walks |
| Insole unplugged | 100 % | at once |
| Encoder stuck, or slipped by 15° | 100 % | 0.1 s, 0.9 s |
| Foot IMU stuck | 100 % | 0.3 s, 0.8 s |
| Insole reads 0 | 100 % | 0.4 s, 1.2 s |
| Insole stuck | 100 % | 0.8 s, 1.1 s |
| Toe cells dead | 100 % | 0.7 s, 5.5 s |
| Insole reads double | 100 % | 0.9 s, 4.3 s |
| Insole reads half | 100 % | 2.3 s, 6.7 s |
| Shank IMU slipped by 25° | 100 % | 3.1 s, 4.6 s |
| **Foot IMU slipped by 25°** | **75 %** | 5.3 s, 9.1 s |
| **Heel cells dead** | **not noticed** | as often as false alarms |

The false alarms are on level ground. The tilt by the shank's own IMU is off by about 12° there, and the check takes that for a slip. The torque does
not depend on it.

#### Without a force sensor

The column *IMUs only* is [`rolling`](../crates/outrigger/src/rolling.rs). It has the IMUs, the encoder of the motor, and the device on the other leg.
Nothing was trained. It knows the weight, the length of the leg and the shape of the foot. While somebody walks, it learns three things:

- the errors of the gyroscopes,
- where the ball of the foot is. It began 20 % too far back, and ended within 2 cm,
- how long the person takes to shift the weight from one foot to the other.

In 24 walks, it was never unsure without a reason. A stuck encoder, a stuck foot IMU, and an encoder or a shank IMU that slipped were always
noticed. A foot IMU that slipped by 25° was noticed in 75 % of the walks, after 5 s. In the air, it still pushes with 0.3 to 2.4 N·m on average (RMS), because it
notices 50 ms late that a foot has left the floor, or misses that at times.

When the heel comes up, the motor once jumped by 4 N·m, because the push went from the arc to the ball all at once. The torque of the ankle does
not jump there. Now the push moves on while the heel rises.

**A distance sensor** beside the ball of each foot, looking down along the foot, tells whether the foot is in the air. The simulated one is about like an ST
VL53L4CD: 100 readings per second, 10 ms late, with 2 mm of noise, a scale that is off by up to 3 %, and 2 % of readings missing. All but the rate are
guesses. It helps most on level ground, where wrong pushes in the air fell from 2.4 to 1.1 N·m, and when somebody stops. On stairs and logs, it changes
little. It has a cone of 18°, sunlight, wet floors and grass to deal with, and none of that is simulated. It cannot see the load either.

**One smooth formula instead of states.** `smooth` needs the distance sensor, and never decides what the foot does. It has about a third of the code
and half of the numbers. Three people, motors on, nobody fell. "States" is `rolling` with the distance sensor.

| Ground | States: shape, effort | Smooth: shape, effort | States: push in the air | Smooth | States: change of torque, N·m/s | Smooth |
| --- | --- | --- | --- | --- | --- | --- |
| Level | 0.88, -15 % | 0.91, -16 % | 1.1 N·m | 0.3 N·m | 50 | 35 |
| Level, fast | 0.88, -15 % | 0.88, -17 % | 0.8 N·m | 0.9 N·m | 73 | 37 |
| 6° up | 0.91, -16 % | 0.93, -19 % | 0.5 N·m | 0.9 N·m | 33 | 37 |
| 6° down | 0.92, -15 % | 0.92, -16 % | 0.3 N·m | 0.3 N·m | 31 | 33 |
| Stairs up | 0.97, -18 % | 0.95, -16 % | 0.5 N·m | 0.9 N·m | 30 | 29 |
| Stairs down | 0.94, -16 % | 0.93, -17 % | 0.3 N·m | 0.6 N·m | 28 | 34 |
| Over logs | 0.94, -19 % | 0.95, -20 % | 0.8 N·m | 0.4 N·m | 35 | 29 |
| Stop and go | 0.88, -16 % | 0.89, -17 % | 0.6 N·m | 0.4 N·m | 35 | 28 |

- Its numbers were chosen on the three other people of `course` and on the walker of MyoAssist. The limits of its doubts come from all of them.
- It pushes more in the air uphill and on stairs, because the distance sensor is 10 ms late, and the push is large until the foot leaves.
- A ball that is measured wrong by 2 cm changes the shape by up to 0.02. If the distance sensor moves by
  1 cm in either direction, it finds the floor again within some steps, and helps as before on all grounds and in MyoAssist. Before that, half of the help was gone.

**It cannot feel whether the feet carry the person.** Somebody who sits and moves the knees by 10° gets up to 4 N·m, and by 20° up to 6 N·m.

The fit check (`course.fit`) found the slack of the cuff within 0.1°, its stiffness within 3 %, and the friction within 0.15 N·m. The cuff in the
simulation is as simple as the check thinks it is. A real one is not.

### Holding up the toes

`smooth` can also do what the muscle on the shin does, see [`swing`](../crates/outrigger/src/swing.rs). `course.drop` tests it on a person with drop foot: the
shin muscle of the right leg gives 0.5 N·m at most, so the foot hangs and swings freely. Three people on each ground. "Drop foot" has motors that only push off.

| Ground | Falls: drop foot, with lift | Ankle in mid-swing: healthy, drop foot, with lift | Toes above the ground: healthy, drop foot, with lift | Ball lands: healthy, drop foot, with lift |
| --- | --- | --- | --- | --- |
| Level | 1 of 3, 0 of 3 | 10, -27, 13° | 47, 23, 47 mm | 0.62, 0.55, 0.80 m/s |
| Level, fast | 2 of 3, 0 of 3 | 13, -35, 6° | 50, 15, 44 mm | 0.66, 0.69, 1.13 m/s |
| 6° up | 3 of 3, 0 of 3 | 37, -32, 15° | 54, 25, 48 mm | 0.71, 0.59, 1.00 m/s |
| 6° down | 1 of 3, 0 of 3 | -5, -25, 15° | 59, 47, 59 mm | 0.67, 0.58, 1.32 m/s |
| Stairs up | 3 of 3, 0 of 3 | 30, -20, 17° | 32, 31, 26 mm | 0.44, 0.66, 0.53 m/s |
| Stairs down | 1 of 3, 0 of 3 | 4, -4, 20° | 49, 43, 61 mm | 0.62, 1.05, 2.19 m/s |
| Over logs | 1 of 3, 0 of 3 | 24, -9, 18° | 80, 60, 80 mm | 0.48, 0.50, 0.95 m/s |
| Stop and go | 1 of 3, 0 of 3 | 4, -25, 14° | 45, 25, 54 mm | 0.58, 0.39, 0.83 m/s |

- **Without the lift, 13 of 24 walks end in a fall, and with it none.** On two more sets of grounds, it was 26 of 48 and none. The toes stay as far from the ground as those of a healthy person, except on stairs up:
  there, the closest tenth of the steps comes within 3 mm, and 5 % touch.
- **The foot lands harder** with the lift than that of a healthy person, above all going down stairs. The toes are 20° up when they should point down, because
  the calf of this person rests in the air. A real one can use it.
- The motor lifts with up to 11 N·m, and most of that is needed after the heel has landed, as in healthy people.
- A healthy person needs 12 to 34 % less from the shin with it, and pushes off with 2 to 4 % less work.
- The settings were chosen on the three other people. The one that matters most is the time to bring the toes back: with 0.2 s instead of 0.15 s, the others
  fell on the stairs.

**In MyoAssist**, the shin of the right leg gets weak after 5 s: 10 % of its strength. Without the lift, each of 6 walks ends within a second. With it, 6 of 9 go on
to the end at 40 s, and 3 fall after 11 to 39 s. The ankle is still 9° down in the middle of the swing, against 7° up with a healthy shin, and the toes
sometimes scrape. `used_drop_lifting.txt` is a walker that got used to a weak shin with the lift. That did not make it safer. Without the lift, it could not learn to walk like that.

> **If the device lets go, the toes drop at once.** For somebody who relies on it, that is no safe state. A device for drop foot needs something that holds the
> toes up without power, such as a spring.

### What it can and cannot show

- **It shows** whether the estimate of the torque holds on ground that nobody tuned it for, and whether it notices broken sensors.
- **It does not show that people save effort.** This person makes exactly the torque that is left, 50 ms later. A real one may not.
- The person follows a plan and has no muscles. An aid on the trunk holds the balance: a force of up to 8 % of the weight, and a moment of up to 25 %
  of the weight times 1 m, in place of arms and hips that turn.
- It walks with bent knees, about 40° on level ground while one leg carries. In people, that is much less.
- Where the push of the floor is under the foot follows a guess of how people do it, by time. It does not come out of the walk by itself.
- It walks in a plane. Nothing rolls to the side, and nobody turns.
- The sensors have noise, offsets, and errors of up to 15 % for each force sensor. They do not creep, get warm, or slide around in a shoe.

## MyoAssist


For the `bench`, you need Rust, Python 3.11, and a copy of MyoAssist next to this repository. Install MyoAssist as its README says, in an environment of its
own, because it needs an older MuJoCo (3.4). Then, in that environment:

```sh
cd python
pip install maturin
maturin develop --release
export MYOASSIST=../../myoassist
python -m bench.compare
python -m unittest test_module test_bench
```

| Command | What it does | How long |
| --- | --- | --- |
| `python -m bench.compare` | Walks with each controller on both legs, and prints a table | 2 minutes |
| `python -m bench.compare --used` | The same for walkers that got used to each controller | 2 minutes |
| `python -m bench.record ../data/simulated` | Records walks at three speeds, uphill and downhill, for `steps` and `shape` | 1 minute |
| `MUJOCO_GL=egl python -m bench.film walk.mp4` | A video of two walks next to each other | 4 minutes |
| `python -m bench.tune walker.txt` | Lets the person learn to walk with another device, speed or slope, or with help | 5 to 15 minutes |

Both legs carry the first device: a guess of 1.5 kg on each, with friction in the motor and a delay of 4 ms. The files in `bench/walkers` are
walkers that learned to walk with it.

### What came out so far

On December 29, 2026, level ground, motors on both legs, 60 s. Each walker had 12 rounds of `bench.tune` to get used to its controller.

| Controller | Calf's own peak torque | Calf effort | All muscles for each m | Motor (RMS) |
| --- | --- | --- | --- | --- |
| Motors off | 1.64 N·m/kg | | | 0 |
| Timed push, 20 N·m | +1 % | +3 % | -6 % | 5.8 N·m |
| Energy shaping, 15 %, two IMUs | -15 % | -28 % | -4 % | 6.0 N·m |
| The same with an insole, 15 % | -13 % | -23 % | -4 % | 5.4 N·m |

This is one run each, and nobody searched for the best timing of the push. An earlier walk with the timed push fell after 31 s, with other
noise. **Without** getting used to it, the walker often falls with any controller, above all on slopes.

**On level ground, the insole makes little difference. For walks that it has not seen, it halves the error.** Both were trained on five walks:
three speeds, and 2° up and down. Each walk was left out once, and the error there is 0.11 N·m/kg on average with two IMUs, and 0.05 with the
insole. Even without any training, the force of the floor times its distance to the ankle is within 0.12 to 0.17 N·m/kg of the calf's torque.

> Commit `bf5386f` said that the insole made no difference. That was wrong. The simulated insole read forces that did not belong to the
> contacts, up to 680 000 N. `test_bench.py` guards against that now.

**The reactive controller works on this walker without any change.** Its correction was learned on the people of `course`. With the motors off, its
estimate had the shape of the muscles' torque (0.99), and 0.87 to 1.05 times its size, at three speeds and 2° up and down. It was never unsure.

With motors on, two walkers got used to each controller, in two different ways. Each one then walked 60 s with three sets of sensor errors. Nobody
fell. The first number is for the first walker, and all are compared to the average of the two with motors off, which differ by 8 %.

| Controller | Calf effort | Calf's own peak torque | Motor (RMS) | Shape |
| --- | --- | --- | --- | --- |
| Energy shaping, 15 % | -30 %, -31 % | -16 %, -18 % | 6.1, 7.4 N·m | 0.98 |
| Reactive, 15 % | -22 %, -28 % | -11 %, -17 % | 5.3, 5.3 N·m | 0.97 |
| IMUs only, 15 % | -23 %, -25 % | -11 %, -12 % | 5.2, 5.1 N·m | 0.92, 0.93 |
| IMUs and distance, 15 % | -20 %, -20 % | -10 %, -11 % | 4.9, 5.2 N·m | 0.92, 0.94 |
| The same without states, 15 % | -17 %, -20 % | -8 %, -14 % | 5.0, 4.9 N·m | 0.94, 0.96 |
| PJMC, 0.26 N·m/kg | -21 %, -24 % | -11 %, -15 % | 4.9, 4.9 N·m | 0.95, 0.97 |

- How the walker got used to it changes as much as which controller it was. So this does not show which one is better.
- **Without states it is about as good.** The walkers of both controllers with a distance sensor also tried the other one: `smooth` fell in 1 of 6 walks
  with the walkers of the states, and the states in 3 of 6 with those of `smooth`. When the IMU on one foot was unplugged, 1 of 6 walks fell with `smooth`, whose other
  motor fades out within half a second, and 2 of 6 with the states. That is too few to say which one is safer.
- **The distance sensor gains nothing here,** on level ground at a steady speed. With the walkers that were used to the version without it, 1 of 6 walks
  fell, after 19 s. The walkers for "IMUs only" got used to a version that still jumped when the heel came up.
- Energy shaping was trained on the torques of this very walker, and pushes harder.
- **When the insole was unplugged,** the right motor let go within 12 ms, and the left one 0.6 to 0.8 s later. In 6 tries with two
  walkers, 3 fell, 5 to 16 s later. Losing the help all at once is a danger of its own.
- **The same without an insole:** when the IMU on one foot was unplugged, both motors let go within 20 ms, and 4 of 6 walks ended in a fall, 7 to 18 s later.
  In an earlier version, only the broken side let go, and none of 6 fell.
- **Without getting used to it,** the walker fell with 15 % after 3 to 6 s on level ground, fast, and downhill. It stayed up for 60 s when slow and uphill.
  It also falls without help when slow, fast, or downhill, only later.

### Train the energy shaping

`bench/shaping.txt` has the numbers of the [energy shaping](../crates/outrigger/src/shaping.rs), first those for the stance, then those for the
swing. To find new ones, record walks, and then in the main folder:

```sh
cargo run --release --bin shape -- data/simulated python/bench/shaping.txt
```

`bench/insole.txt` has two more lines, for the force terms that need an insole. For those, add `--insole`.

They are only right for this simulated person. For real people, the same command works on the recordings that [`tools`](../tools) converts.

### What it can and cannot show

- **It shows** whether a controller makes this walker stumble, whether it pushes at the wrong time, and what torque and heat the motor sees.
- **It does not show** how much a person would gain. The muscles follow fixed reflexes. They only learn to use the help in `bench.tune`, and not like people do.
- The walker is not very human. It hits the floor with 4.6 times its weight, where people reach about 1.2, and bends its knees too far.
- It falls easily if anything about it changes, such as the weight on its legs. `bench.tune` is for that.
- `Device` in `bench/walker.py` has guesses for weight, friction and delay. Replace them once the device exists.

## In your own simulation

```python
import outrigger_python as outrigger

fit = outrigger.Fitting()
# For about 10 s of walking: fit.add(foot, shank), each with 6 numbers in rad/s and m/s²
# One for each leg.
exo = outrigger.Exo(fit.hinge(), "profile", [10, 0.5, 0.85, 0.95], [25, 10, 20, 500])
torque = exo.step(foot, shank, 0.002)  # N·m that push the toes down

# The reactive one needs an insole and the encoder of the motor. Also call fit.add_insole(cells, 0.002) while walking.
# kg, height of the ankle above the insole in m, share, least torque and wiggle in N·m
settings = [78, 0.083, 0.15, 1.5, 0]
device = outrigger.Reactive(fit.hinge(), places, fit.scale(), settings, [0] * 8, [25, 10, 20, 1500])
torque = device.step(foot, shank, cells, encoder, 0.002, force_of_the_other_foot)
# Call device.stand() once, while the person stands upright. Until then, it does not push.
```

### The smallest error that makes somebody fall

Errors drawn by chance rarely hit the worst direction. `python -m checks.worst` looks for it: it finds out in which direction the toes come lower, goes that
way until somebody falls, and takes away every error that the fall does not need. A size of 1 is one error at its limit in `checks/draws.py`. About 70 walks
for each person. The simulation and the controller stayed as they are. December 30, 2026, with the toes back up within 0.15 s.

**The weak spot is drop foot on stairs up.** The toes catch on the edge of a step, and the ankle folds. All falls here were like that.

| Drop foot on stairs up | Smallest errors that still make them fall | Size | On 6 other stairs |
| --- | --- | --- | --- |
| Person 0 | foot 7 % heavier than the board believes, slack 1.9° instead of 1.5° | 0.23 | 1 fall |
| Person 1 | foot 60 % heavier, slack 2.5°, friction 1.05 instead of 0.75 N·m | 1.10 | 5 falls |
| Person 2 | foot 6 % heavier, slack 1.6° | 0.15 | 3 falls |

- Without any error, none of 18 such walks ended in a fall, but in 13 of them the toes came within 2 mm of a step. So for the sizes of persons 0 and 2, it takes
  luck, too. When foot, slack and friction are all half way to their limits, persons 0 and 2 fall every time, and person 1 never. At the limits, all do.
- **One error alone** (drop foot, stairs up, three people): a foot that is 18 % heavier than believed, or slack of 2.5 to 2.8° instead of 1.5°, is enough for two of
  them. Person 1 needs a foot that is 67 % heavier, and does not fall from slack. Friction only matters for one person at its limit. A soft cuff, a late motor, a late
  distance sensor and a wrong weight, each at its limit, made nobody fall. For person 0, the length of the leg, the place of the ball, the noise and a
  moved sensor did not either, far beyond their limits.
- **Other grounds:** with all errors at their limits, nobody fell. At twice the limits, one person with drop foot fell going uphill. Healthy people did not
  fall on any ground, up to three times the limits. That was one person, with the errors in the direction that is worst for drop foot, so it is no proof.

**What the board could have noticed.** The toes come within 6 mm of the floor while the leg still swings forward (`Watch.low_toes`). It takes the distance sensor
and the gyroscope of the shank. That came before 161 of 163 falls, for 9 of 10 at least 1.5 s before, so mostly one step or more. In 30 walks on other grounds, drawn by chance, it
never came. On stairs up it came in 2 of 6, and in 124 of 130 walks that were close to a fall but had none. So it says that the toes are too low, and not that
somebody is about to fall. Trust does not help: it was low before 8 of 163 falls. The angle of the ankle only shows it 0.05 s before.

**Which settings of the lift are safe.** Falls with drop foot on stairs up, six walks each, and falls of healthy walkers in MyoAssist, three walks each:

| Toes back within | Stairs up, no errors | Stairs up, foot, slack and friction half way to their limits | MyoAssist, two walkers that never had a lift |
| --- | --- | --- | --- |
| 0.08 s | 0 | 0 | – |
| 0.10 s | 0 | 0 | 3, – |
| 0.12 s | 0, 6 mm left | 0, but they touch | **3, 3** |
| 0.13 s | 0, 5 mm left | 3 | 2, – |
| 0.14 s | 0, 2 to 4 mm left | 4 | 0, 0 |
| 0.15 s | 0, about 0 to 5 mm left | persons 0 and 2 fall | 0, 0 |
| 0.16 s | 0, 0 to 2 mm left | 4 | – |
| 0.18 s | 1 of 1 | 1 of 1 | 0, – |

- **Safe: 0.14 to 0.15 s, and that is narrow.** A softer spring lets the toes catch, and a stiffer one threw a walker in MyoAssist that was not used to it.
- What counts is the stiffness, so a wrong inertia of the foot does the same as another time. In MyoAssist, one walker fell in 2 of 3 walks when the board believed in a foot
  25 % heavier than it is, and at once with 50 %. Another one did not mind. So the foot has to be known to about 10 to 15 % before the time can be made shorter.
- The share of the push from 0 to 0.3 did not decide about falls. It was tested with 0.12 s and errors half way to their limits. On stairs up, people with drop foot fell in 1
  of 2 walks without a push and in 2 of 2 with 0.3, because at that setting the toes touch anyway.
- With a weak shin, MyoAssist does not tell the times apart: 0 to 2 of 3 walks fell with each of them.
