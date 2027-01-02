# outrigger for Python

The controllers of `outrigger` as a Python module, and three simulated persons to put them on. Python calls the same Rust code that a chip runs.

- `course` has a person who walks over slopes, stairs and logs, and stops in between. It only needs MuJoCo.
- `bench` uses the person with muscles and reflexes of [MyoAssist](https://github.com/neumovelab/myoassist), on level ground. MyoAssist stays as
  it is.
- `hills` uses the person of [MyoSuite](https://github.com/MyoHub/myosuite), who has 80 muscles and can fall to the side, on [hills and rough ground](#hills-and-rough-ground).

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
| `python -m checks.foot` | Lets the devices find out how hard the foot is to turn, and compares that with the table | 20 minutes |
| `DRAWS=24 python -m unittest -v test_checks` | Optional tests of observability, controllability and robustness, with walks drawn by chance | 6 minutes |
| `python -m checks 48` | The same, and prints the numbers | 12 minutes |
| `python -m checks.prefer strides.pkl`, and again with ` 400` | Lets the board tune the lift, and grades it | 1 hour on one core, 2 minutes |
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

Both legs carry the first device: a guess of 1.5 kg on each, the motor of [`crates/ankle`](../crates/ankle/README.md#the-motor) and a delay of 4 ms. The files in `bench/walkers` are
walkers that learned to walk with it.

**Since December 31, 2026, the motor has a rotor.** Before, it was a perfect one with friction. With the rotor, which makes the foot about 60 % harder to turn, most of the old walkers fell within
a second, even with the motor off. `level`, `slow` and `up` have learned anew since, and so
have `used_lidar`, `used_lidar_2` and `used_drop_lidar` with the lidar controller and 0.17 N·m per kg, and `used_strong` and `used_strong_2` with 0.3. The walkers of the older controllers have not, and keep the old device, which is `BEFORE` in `bench/walker.py`. All tables here with an earlier date are
from before.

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
- `Device` in `bench/walker.py` has guesses for weight and delay, and a motor that nobody has measured. Replace them once the device exists.

## Hills and rough ground

`hills` puts the ankle device with its two IMUs, encoder and lidar on the walker of [MyoSuite](https://github.com/MyoHub/myosuite) 3.2. A neural network that its makers have trained moves the muscles. MyoSuite stays as it is, and
without the device the walker moves exactly as in MyoSuite, to the last bit. Use an environment of its own, with Python 3.12:

```sh
cd python
pip install maturin MyoSuite==3.2.0 torch rsl-rl-lib
maturin develop --release
python -m unittest test_hills   # needs no trained walker
python -m hills.compare         # 2 minutes on four cores
python -m hills.gait            # 1 minute
```

The trained walkers (Apache 2.0) come from [huggingface.co](https://huggingface.co/myohub/myosuite-3-baselines). If a firewall lets only `huggingface.co` and `us.aws.cdn.hf.co` through, set `HF_HUB_DISABLE_XET=1`.

**This walker cannot tell yet whether the device helps.** January 2, 2027, MuJoCo 3.17, 24 walks of 5.5 m for each line, a push of 0.3 N·m per kg. The hills are up to 0.63 m high and 19° steep, and the rough ground goes up and down by 8 cm.

| Ground | Without the device: fell | Motors off: fell | With help: fell | Trust of the controller |
| --- | --- | --- | --- | --- |
| Level | 0 | 11 | 15 | 0.00 |
| Hills | 4 | 20 | 22 | 0.00 |
| Rough | 3 | 6 | 6 | 0.15 |

- **The controller notices that it does not know where the foot is, and lets go** within the first second. On level ground and hills, the motors then do nothing. So the lines "with help" are about a device that is switched off.
- **That is because the feet of this walker roll to the side,** much further than one would expect of people. The controller only knows the plane of walking. Even a perfect gyroscope around the ankle is soon wrong then:

| Ground | Foot rolled to the side while it carries: middle, 9 of 10 below | A perfect gyroscope around the ankle is off after 1 s by: middle, 9 of 10 below | Most torque of the muscles | Most load |
| --- | --- | --- | --- | --- |
| Level | 13°, 30° | 10°, 17° | 2.8 N·m/kg | 3.3 times the weight |
| Hills | 25°, 33° | 23°, 38° | 3.1 N·m/kg | 3.0 times the weight |
| Rough | 21°, 29° | 9°, 34° | 2.2 N·m/kg | 2.6 times the weight |

- **The 1.5 kg on each leg and the rotor alone make it fall,** because it was trained without them. It has to learn to walk with the device first.
- **Drop foot cannot be tried.** With 10 % of the right shin, all walks end after about 1 m, with and without the device, before the push has grown to its full size.
- **There is no walker for stairs.** The makers of MyoSuite have not published one that works. `stairs` is there as a ground, for whoever has one.

A walker for this should be trained with the device on, and be paid for feet that stay flat.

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

### Tuning the lift while somebody walks

How quickly the toes come back up (`returns`) has no true value, so [`prefer`](../crates/outrigger/src/prefer.rs) can look for the best one while
somebody walks. **It works as it should, but it is not worth switching on.** Nothing uses it by default.

- **The price of a stride** is 1 for each m/s with which the ball lands, 0.01 for each (N·m)²·s that the motor lifts with, and 20 for each m that the
  toes come closer than 6 cm. That is a wish and not a fact. All of it comes from the IMU on the foot, the distance sensor and the motor.
- **The search** tries 9 values in 10 blocks of 6 strides, with a small Gaussian process that also expects the ground to change. Then old and new
  take turns, A B B A, six times, on new strides. The new value only stays if it was cheaper with less than 1 in 40 for luck.

**Does the board see the truth?** For drop foot, 27 to 30 strides for each value, three people:

| Ground | Landing speed: by the board, true | They go together | Price differs from stride to stride by |
| --- | --- | --- | --- |
| Level | 0.63 to 0.99, 0.65 to 0.95 m/s | 0.65 to 0.99, but not for person 2 | 0.12 to 0.29 |
| 6° up | 0.92 to 1.15, 0.88 to 1.11 m/s | 0.72 to 0.99 | 0.06 to 0.23 |
| 6° down | 1.54 to 1.93, 1.29 to 1.75 m/s | 0.85 to 0.97 | 0.16 to 0.43 |
| Stairs down | 2.4 to 4.2, 2.2 to 4.6 m/s | 0.28 to 0.99 | 0.8 to 2.0 |
| **Stairs up** | the slap is small | | **the toes seem to be 12 to 36 cm away, and are 6 to 19 mm from the next edge** |

"They go together" is the correlation, and 1 is perfect. On stairs up, the board sees the worst values as the best ones: with 0.20 s, all three people
fell, and with 0.16 s, one of them did.

**What the board decides, and what the truth says to that.** 400 times for each person and ground, with strides drawn from those walks
(`python -m checks.prefer`). The price is that of the truth.

| Ground | Kept something, 0.12 to 0.15 s | Price before, after | Kept something, 0.12 to 0.20 s | Price before, after |
| --- | --- | --- | --- | --- |
| Level | 0 % | the same | 28 to 88 %, 0.19 to 0.20 s | 0.86, 0.85 to 0.97, 0.76 |
| 6° up | 54 to 78 %, 0.12 s | 1.00, 0.98 to 1.26, 1.23 | 70 to 93 %, 0.12 s | 1.00, 0.97 to 1.26, 1.21 |
| 6° down | 3 to 4 % | the same | 4 to 5 % | the same |
| Stairs down | 1 to 6 % | the same, or 0.05 dearer for person 2 | 5 to 49 % | 2.43, 2.39 for person 0 |

- **When the board keeps something, the truth agrees in 96 % of the cases** with the small range, and in 98 % with the large one.
- **The large range is a trap.** On level ground, the board is right that 0.20 s is gentler, by up to a fifth of the price. Then the person comes to
  stairs, and falls. The board cannot learn that on level ground, and does not see it on the stairs.
- **The small range is safe, and gains 2 to 4 %,** only uphill. The best value downhill is also 0.12 s, but only by 2 %.
- It takes 200 to 270 strides of one leg on the same ground, or about 4 minutes. That is not only so for strides that were
  drawn: in three long walks with the device tuning in the large range, person 1 got 0.20 s on level ground after 229 strides (0.29 cheaper, by the
  board), and person 0 got 0.12 s uphill after 216 (0.12 cheaper). Downhill, person 1 got
  0.12 s after 216 (0.07 cheaper), which the drawn strides hardly ever could prove. So drawing strides by chance makes the proof look harder than it
  is on steady ground. The truth says that 0.12 s is the best there, by 0.03. Nobody fell.
- In MyoAssist, a healthy walker went on for 240 s while the device tuned in the large range. After 234 strides, it left the value at 0.15 s, because
  0.19 s was no better. The walker with a weak shin fell after 19 s, long before anything could be tuned.
- The share of the push-off cannot be tuned like this. No sensor of the device shows how much that helps the person.
- These walks showed that the controller lost its trust for up to a quarter of a long walk on level ground, because the shank's own tilt is off by up to
  30° there. The short courses had hidden that. Now it only compares encoder and IMUs while the foot stands, and all six people keep their trust for
  a minute. The numbers above are from before that.

#### Learning how hard the foot is to turn

The spring of the lift needs to know how hard the foot is to turn. That number comes from a table. With [`feel`](../crates/outrigger/src/feel.rs), the board
finds it out itself: it adds ±2 N·m by chance while the foot is in the air, and looks how the foot follows. **It works, but the lift gets no better, so nothing uses it.**

What the boards said about themselves, only from their own sensors. Three people over all grounds, 96 walks that learn. In kg·m²:

| Table | Believed itself | After swings | Value, and how sure it thinks it is |
| --- | --- | --- | --- |
| Weak shin, 0.010 (much too low) | 3 of 3 | 32 to 47 | 0.033 ± 0.004 |
| Weak shin, 0.017 | 3 of 3 | 32 to 43 | 0.034 ± 0.004 |
| Weak shin, 0.026 | 0 of 3, so it kept the table | | |
| Healthy shin, 0.017 (left legs, too) | 6 of 6 | 18 to 32 | 0.033 ± 0.004 |

What only the simulation knows:

- The foot alone has 0.022. **So the board finds 1.5 times that, and does not notice.** The motor rubs with 0.75 N·m, which feels like a heavier foot. In MyoAssist, where the motor
  does not rub, all boards with 15 swings or more found 0.012 to 0.017, and the foot has 0.012 by the masses of the model.
- When does its own check fail? With the recorded swings in random order, it believed a value that was wrong by more than a quarter in 1 to 2 of 100 cases, compared to all swings
  together. It threw away a table that was right in 1 of 100, and missed that a table was too low by half in 4 of 100.

| Weak shin, steps of the right leg | Falls | Steps that trip | Ankle in mid-swing | Toes | Ball lands |
| --- | --- | --- | --- | --- | --- |
| Table x 0.6, not learning | 2 of 24 | 2.3 % | 12° | 53 mm | 1.26 m/s |
| Table x 0.6, learning | 2 of 24 | 1.7 % | 14° | 55 mm | 1.76 m/s |
| Table, not learning | 0 of 24 | 0.5 % | 15° | 54 mm | 1.46 m/s |
| Table, learning | 0 of 24 | 2.7 % | 16° | 55 mm | 1.51 m/s |
| Table x 1.5, not learning | 0 of 24 | 0.5 % | 17° | 55 mm | 1.47 m/s |
| Table x 1.5, learning | 0 of 24 | 2.2 % | 17° | 56 mm | 1.33 m/s |

- With a table that is too low, both falls came on the stairs up, before the board was sure. Learning was too slow to prevent them.
- The test torque caused no fall here, and the toes did not come closer to the ground. Perhaps more steps touch, by 1 to 3 of 100, but that is not sure.
- Healthy people: 0 of 24 fell with and without it, and nothing changed by more than 1 mm or 1°.
- MyoAssist, weak shin, 9 walks each: 6 fell without learning, and 6 with it. Two of those fell about 2 s after the shin got weak, with the table x 0.6 and the test
  on. Healthy: 0 of 3 with and without.

### What the optional checks found

`python -m checks 96`, December 30, 2026. Each walk has its own person, ground and errors, drawn by chance within the limits in `checks/draws.py`. The limits are
guesses. What learns gets a `Board` of `checks/online.py`: the IMUs, the encoder, the distance sensor, the motor and what the controller answered. The truth of the
simulation only grades it afterwards.

**Observability.** How much of a hidden value the board could tell at best, if somebody gave it the right answers of other walks to learn from. 1 is all of it, and
chance alone gives up to 0.05:

| How far the push rolls to the toes | Friction in the motor | Give of the cuff | Weight under the foot | Weight of the person |
| --- | --- | --- | --- | --- |
| 0.49 | 0.24 | 0.61 | 0.09 | 0.04 |

- Nobody can weigh a person with motion sensors: twice the weight with twice the force moves the same way.
- Every hidden change leaves a trace far above the noise. The problem is to tell one from another.

**Controllability** of a foot in the air. From 27° toes down to 5° up, it takes 109 ms at least, and 152 ms for 19 of 20 draws. So a heavy foot with a weak motor cannot do
what the lift asks for, which is 150 ms. Within the slack of the cuff, the motor does not control the foot.

**Robustness.** The lift may be late by 21 ms, and by 14 ms for 19 of 20 draws.

| | Falls | With 95 % surety, at most | Shape: middle, least |
| --- | --- | --- | --- |
| Healthy, all grounds | 0 of 96 | 3 % | 0.92, 0.82 |
| Drop foot, all grounds | 1 of 96 | 5 % | 0.90, 0.76. |
| **Drop foot, only stairs up** | **10 of 48** | 33 % | |

The average over all grounds hides the stairs. Without errors, none of 24 such walks ended in a fall, and with foot, slack and friction half way to their limits, 16 of 24.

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

### Toes that come too low go higher for the next steps

The warning of the last section is a number: how far the ball is above the floor while the leg swings forward. `clearance` feeds it back all the time. If the gap
is less than 30 mm, the angle that holds the toes becomes *the angle at that moment + what is missing / distance from ankle to ball*. It goes back to neutral with a
time constant of 5 s, and never above 29°. The 30 mm were chosen on people 3 to 5. December 30, 2026.

**It only helps the next step.** On stairs, the sensor sees the step below until the ball has passed the edge, for example 190 mm. Then it reads how close it was, to some mm.

People 0 to 2 with drop foot, on stairs up that were not used to choose anything:

| Errors | Falls without | Falls with | Steps that trip | Toes: mean, worst tenth | Ball lands |
| --- | --- | --- | --- | --- | --- |
| None | 0 of 18 | 0 of 18 | 2 % → 0 % | 26, 3 → 32, 13 mm | 0.55 → 0.79 m/s |
| Foot, slack and friction half way to their limits | **16 of 24** | **0 of 24** | 54 % → 4 % | 19, 0 → 25, 3 mm | 0.38 → 0.52 m/s |
| All, drawn by chance | **12 of 48** | **2 of 48** | 10 % → 2 % | 25, 1 → 30, 8 mm | 0.60 → 0.82 m/s |

- **Elsewhere it does nothing.** In 42 walks with drop foot on the other grounds, and in 18 of healthy people on stairs, all numbers stayed the same, but for up to 8° more
  on stairs, where healthy toes are higher anyway.
- **It cannot save the first step.** With foot, slack and friction at their limits, 3 of 6 of the other people still fell with 32 mm, instead of 6 of 6.
- **The ball lands harder,** because the toes come from higher up.
- A distance sensor that is stuck, blind or off by 1 cm made as many people fall as without this.
- **MyoAssist:** it never lifted the toes higher before a fall. But the lift itself, without this, made healthy walkers fall in 4 of 18 walks of 40 s, and a push alone in none. They
  had learned to walk with a push only. An earlier check with 3 walks had missed that.

### The lift leaves a healthy shin alone

In MyoAssist, healthy walkers fell in 4 of 18 walks of 40 s with the lift, and in none of 18 with a push only. A healthy shin already brakes the foot after the heel has landed,
with about 20 N·m, and the lift added up to 10 N·m to that. It also held the toes about 5° higher before the heel landed. No single part of it was to blame:

| Lift, healthy walkers | Falls |
| --- | --- |
| None, push only | 0 of 18 |
| All of it | 4 of 18 |
| Not in the first 0.25 s in the air | 2 of 18 |
| Not after that, until the foot lands | 3 of 18 |
| Not once the foot has landed | 10 of 18 |
| **Only as far as the toes hang (`need`)** | **0 of 18** |

`need` looks at the angle of the ankle while the leg swings forward, on average over a swing. Below 12° down, it takes all of the lift, and above 4° down none.

- **It needs one swing to notice.** In MyoAssist, the shin gets weak all of a sudden at 5 s, and all 9 walkers fell in that swing. For somebody who is known to have drop foot, the last
  number of `NEED` has to be 1. Then 4 of 9 fell, and 6 of 9 without `need`. So a shin with a tenth of its strength is still not solved there.
- Healthy people going down stairs still got a third of the lift at times, because there the toes point down on purpose.
- The motor could also feel what the shin does itself, from how the foot speeds up (correlation 0.87 in MyoAssist). With 0.75 N·m of friction in the motor, that did not work any more.
- After some minutes without hanging toes, the lift is gone, and the toes hang once more before it comes back. No walk here was long enough to show that.

### Where a right angle is

The device took the pose at 1.6 s for a right angle at the ankle. But the people of `course` stand with bent knees then, with the ankle bent by about 19°. So every angle was off
by 19°: the lift held the toes that much too high, and the push stayed too far back. In MyoAssist, people stand straight, and nothing was wrong.
`stand_square` takes the right angle from the encoder instead, which the builder measures once. It is the default of `course/exos.py` now, and `square=None` is the old way.

Healthy people 0 to 2 without errors, 3 walks each:

| Share of the intended push that arrives | Level | Stairs up | Stairs down | Uphill |
| --- | --- | --- | --- | --- |
| Pose as the right angle | 0.55 | 0.63 | 0.60 | 0.69 |
| **Encoder as the right angle** | **0.80** | **0.87** | **0.89** | **0.98** |

- The calf worked 6 to 10 % less than before.
- **The sections above this one were measured with the pose.** On stairs up, the lift only did so well there because the toes were 19° higher than intended by accident.
  With the right zero and 5° for the toes, 3 of 3 people with drop foot fell on stairs up. So the angles were chosen anew, see the next section.
- The encoder has to know its zero after the power was off, and the cuffs must not slip against the leg.

### A small lidar that sees what is ahead

`clearance` cannot help on the first stair. A lidar on the shank can: `look` in `Smooth` lifts the toes before a step up that it sees. December 30, 2026.

**Sensors.** Numbers of the makers, unless it says *estimate*. The first three are of laser class 1, and it was not checked for the other two.

| | ST VL53L9CX | ams-OSRAM TMF8829 | ST VL53L8CX | Benewake TF-Luna | SLAMTEC C1 (it turns) |
| --- | --- | --- | --- | --- | --- |
| Zones, view | 54 x 42 or 24 x 20, 55° x 42° | up to 48 x 32, 80° across | 8 x 8 or 4 x 4, 45° x 45° | 1, 2° | one line, all around |
| Pictures per second | up to 100 | not found | 15 (8 x 8), 60 (4 x 4) | up to 250 | 10 |
| Nearest, furthest | 5 cm, 8.8 m | 1 cm, 11 m | 2 cm, 4 m | 20 cm, 8 m | 5 cm |
| Error below 1 m | < 8 mm | not found | ±12 mm or 5 % | ±60 mm | not found |
| In daylight | 6 to 7 m in the sun, but then only from 45 cm on | not found | 1.1 m on grey at 5 klx, which is a cloudy day | not found | not found |
| Size | 12.8 x 6.1 x 4.6 mm | 5.7 x 2.9 x 1.5 mm | 6.4 x 3.0 x 1.75 mm, a board with 0.7 g | 35 x 21 x 13 mm, < 5 g | 110 g |
| Power | 145 mW (24 x 20) to 420 mW (100 pictures) | not found | 215 mW | 350 mW | 1.2 W |
| Bus | I²C, I3C, MIPI | SPI, I3C | SPI, I²C | I²C, UART | UART |
| Price | chip not found, trial board 75 to 100 $ | not found | board 30 $ | not checked | not checked |

Sources: [VL53L9CX](https://www.st.com/resource/en/datasheet/vl53l9cx.pdf), [TMF8829](https://look.ams-osram.com/m/1e92e77b52993a7e/original/TMF8829-Time-of-flight-sensor.pdf),
[VL53L8CX](https://www.st.com/resource/en/datasheet/vl53l8cx.pdf), [its board](https://www.pololu.com/product/3419/specs),
[TF-Luna](https://files.waveshare.com/upload/c/c3/SJ-GU-TF-Luna_A05_Datasheet.pdf), [C1](https://files.waveshare.com/wiki/RPLIDAR-C1/SLAMTEC_rplidar_datasheet_C1_v1.0_en.pdf).
The VL53L9CX fits best: enough zones to see a step, small, and little power. The VL53L8CX is the cheap one to try first.
An ESP32-S3 has neither I3C nor MIPI, so it would read 24 x 20 zones over I²C. *Estimate:* 10 to 15 ms for each picture at 1 MHz.

**Where it sits** (drop foot on stairs up, by casting rays). The foot lands two steps higher, about as high as a lidar on the shank.

| Place | The step where the foot lands | The step before it | Own foot |
| --- | --- | --- | --- |
| Shank, 38 cm above the ankle, 45° down | only in the last 0.1 s, but on the first stair also 1.3 s before | the whole last 1.2 s | not in view |
| The same, 60° down | the same | the same | in 90 % of the pictures |
| Foot, on the toes | in the last 0.1 s | | no |
| Belt | from 1.4 s before, with a short gap | from 1.8 to 0.4 s before | no |

So a lidar on the shank says that there is a step up and how high, and not how much room the toes will have. That is enough. With the foot in view and its shape known, the
angle of the ankle comes out to ±1° in each picture. That could check encoder and IMUs, but nothing uses it yet.

**What it finds.** The simulated lidar has 24 x 20 zones, 30 pictures per second that come 34 ms late, 8 mm of noise and 5 % of zones without an answer. The board only uses its own
sensors, and learns while the person stands how the lidar sits. It sees the first stair 1.3 s before the toes get there. On level ground, downhill and on stairs down, it saw
no false step, and uphill for 2 % of the time.

**What that changes.** Drop foot, people 0 to 2, with `clearance`, `need` and the encoder as the right angle. The angles were chosen on people 3 to 5:

| Toes are held at | 24°, no lidar | 34°, no lidar | 10°, and up to 34° more before a step that the lidar sees |
| --- | --- | --- | --- |
| Falls, stairs up, no errors | 0 of 6 | 0 of 6 | 0 of 6 |
| Falls, foot, slack and friction half way to their limits | 0 of 9 | 0 of 9 | 0 of 9 |
| Falls, the same at their limits | **8 of 12** | 0 of 12 | **0 of 12** |
| Falls, all errors drawn by chance | 4 of 48 | 1 of 48 | 0 of 48 |
| Toes slap down, stairs up | 0.6 m/s | 1.1 m/s | 1.5 m/s |
| Toes slap down, level | 0.8 m/s | 1.0 m/s | 0.6 m/s |
| Toes slap down, stairs down | 2.1 m/s | **5.9 m/s** | 1.9 m/s |

- **Going up stairs, holding the toes at 34° all the time does as well as the lidar.** The lidar is worth it because the toes need not be that high everywhere else.
- **Going up stairs, the toes land harder** with the lidar, because they come from higher up.
- With only 20° more before a step, 5 of 9 walks still ended in a fall with the errors at their limits. More torque did not help, a higher angle did.
- On all grounds with errors drawn by chance, 0 of 24 fell with the lidar and 0 of 24 without it.
- Before logs, the toes go higher, too.
- **A worse sensor** (measured with the pose as the right angle and 20°, people 3 to 5, errors at the limits, 6 walks each, 3 falls without a lidar): with 15 pictures per second, 80 ms late, or with half of the zones blind and twice the noise,
  nobody fell. With twice the noise, it saw false steps of 2 to 3 cm for 21 % of the time on level ground. 8 x 8 zones like those of a VL53L8CX also made nobody fall, but one gap was
  0.3 mm. With pictures that come late, it saw steps of up to 15 cm uphill that are not there. A blind lidar is as good as none.
- A wall, a box or the leg of a table can look like a step, and then the toes only go higher. It does not look for holes or steps down.
- 60° down, its own toes look like a step for up to 73 % of the time on fast walks. The board would have to leave out the foot by the angle of the encoder first.

**What is not simulated:** zones that see two distances at once and mix them, which happens at every edge, blur while the leg swings, sun, glass, water, shiny edges of stairs, dirt, and trousers. A lidar
below the knee has to look past the trouser leg, so it has to sit outside of it.

### The lidar in place of the distance sensor

December 30, 2026. The device has no sensor below the foot any more. [`floor`](../crates/outrigger/src/floor.rs) keeps a map of what the lidar has seen and follows the foot
over it, and [`seeing`](../crates/outrigger/src/seeing.rs) is the whole controller. In Python, `with_lidar` of `checks/draws.py` gives its settings, and `python -m checks` uses
them. The distance sensor stays as the yardstick.

| Drop foot or healthy, errors drawn by chance, people 0 to 2 | Falls, distance sensor | Falls, lidar | Shape of the push | Size of the push |
| --- | --- | --- | --- | --- |
| Healthy, all grounds | 0 of 42 | 0 of 42 | 0.93 → 0.89 | 0.88 → 0.83 |
| Drop foot, all grounds | 0 of 42 | 0 of 42 | 0.92 → 0.89 | 0.88 → 0.83 |
| Drop foot, stairs up | 0 of 48 | 0 of 48 | 0.95 → 0.95 | 0.93 → 0.93 |
| Drop foot, stairs up, foot, slack and friction at their limits | 0 of 12 | 0 of 12 | 0.95 → 0.95 | 0.89 → 0.89 |

- The lidar slips by up to 2° on the leg here, comes up to 20 ms later than usual, and loses up to three times as many zones.
- **MyoAssist:** healthy walkers fell in 2 of 18 walks with the lidar and in 1 of 18 with the distance sensor, and those with a weak shin in 5 of 27 and 13 of 27. The lift was not
  quite the same: 10° for the toes with the lidar, and 5° with the distance sensor. The lidar only sees a flat floor there.
- **The IMUs alone are not enough.** On 21 recorded walks, the shape falls from 0.98 to 0.81 without pictures, and on stairs only half of the push arrives.
- **The weakest ground is stairs down,** with a shape of 0.87. The floor where the foot lands is in view only for a moment.
- **It is no ruler for the toes.** On the floor, the gap is right to some mm, but in the middle of a swing it is off by about 40 mm. So `clearance` is not used with it. (Since [the fix](#standing-with-bent-knees-is-fine-now), it is about 5 mm.)
- `clearance` changed nothing any more once the lidar saw the steps. That is one part less.
- A foot that is held still less than 4 cm above the floor counts as standing on it.

MyoAssist begins in the middle of a step. The sensors used to jump there from standing, and the map could not know where the foot went. Now they see one second in which the body moves
smoothly into that pose, and the motors begin softly within 1.7 s, for both sensors alike. MyoAssist itself was not changed. So the numbers for MyoAssist in the sections above
differ a little from these.

### The lidar on the side, looking down

December 30, 2026. **The lidar went to the outside of the bar, 28 cm above the axis of the actuator, and looked 55° down.** Now it is at 22 cm and 44°, see the next section. The IMUs sit on the bar and on the plate, not on the leg.
[`crates/ankle`](../crates/ankle) says where everything is, and the simulation takes it from there. `FRONT` in `course/lidar.py` is the mount from before. The sections above
used that one, with the IMUs on the leg.

**Straight down is best for the gap, and useless for the first stair.** The gap comes from 21 recorded walks of the simulated people, played back. The falls are with drop foot on
stairs up, with foot, slack and friction at their limits (people 3 to 5, 12 walks each):

| Mount | Half of the errors of the gap in the air are above | First stair seems | Falls on stairs up |
| --- | --- | --- | --- |
| In front, 45° down | 45 mm | 80 mm | 0 of 12 |
| **Side, 28 cm up, 55° down** | **34 mm** | **53 mm** | **0 of 12** |
| Side, 28 cm up, 65° down | | | 0 of 12 |
| Side, 28 cm up, 70° down | | | 12 of 12 |
| Side, 28 cm up, straight down | 6 mm | 4 mm | 12 of 12 |
| Side, 20 cm up, 45° down | 33 mm | 62 mm | 0 of 12 |
| Side, 20 cm up, 55° down | | | 12 of 12 |

*First stair seems* is how high the lidar of the same leg thinks that stair is when the toes leave the floor, on average. In truth it is higher. From the side, it was often in view of one
leg only: one saw 109 mm and the other nothing. **So each leg now tells the other one which step it sees.** Then both know of 110 mm or more. The 12 walks above also went well without that.

People 0 to 2, who were not used to choose anything:

| Errors drawn by chance | Falls, front | Falls, side | Shape of the push | Size of the push |
| --- | --- | --- | --- | --- |
| Healthy, all grounds | 0 of 42 | 0 of 42 | 0.89 → 0.89 | 0.82 → 0.82 |
| Drop foot, all grounds | 1 of 42 | 0 of 42 | 0.89 → 0.88 | 0.85 → 0.83 |
| Drop foot, stairs up | 0 of 48 | 0 of 48 | 0.95 → 0.95 | 0.93 → 0.93 |
| Drop foot, stairs up, errors at their limits | 0 of 12 | 0 of 12 | 0.95 → 0.95 | 0.89 → 0.89 |
| Stairs down without errors, healthy | 0 of 3 | 0 of 3 | 0.86 → 0.90 | 0.77 → 0.82 |
| Stairs down without errors, drop foot | 0 of 3 | 0 of 3 | 0.84 → 0.88 | 0.72 → 0.78 |

So the side is about as good as the front, and better on stairs down. What speaks for it most is not simulated: neither a trouser leg nor the own foot is in view.

**MyoAssist:** 5 of 27 walks with a weak shin fell, as many as with the front mount, and 0 of 18 healthy ones (2 with the front mount). The trust stayed at 0.98 or more.

**What did not work: tuning the map for the new mount.** Other numbers in `floor.rs` brought the error of the gap from 34 down to 15 mm, and the stairs still went well. But then 11 of 18 walks in
MyoAssist fell, and the trust sank to 0.85, with the front mount as well. So the numbers are those from before. A smaller gap error is no goal in itself.

**What this cannot show:**

- **The floor beside the foot is not the floor below it.** Here both are the same. On a curb that runs along the way, or with the foot on an edge, they differ.
- **The leg only moves in a plane.** A leg that leans sideways moves the lidar's view.
- **Both IMUs and the encoder are on the device.** They cannot tell how far the leg moves in the cuff.

### The height of the lidar, from geometry

December 30, 2026. **The lidar sits at 22 cm and looks 44° down.** The cuff slides on the bar to fit the wearer, so the lidar is below it on the part that stays, as low as it can be. Why
that is 22 cm is in [`crates/ankle`](../crates/ankle/README.md#why-the-lidar-is-there).

**The rule was written down before the walks.** Drop foot with foot, slack and friction at their limits, 12 walks each. The stairs were 15 cm high, or 19.6 cm, the highest in a home.

1. The first rule only knew the first step, with an upright leg. It was right for 12 of 14 pairs of mount and stairs. Two low mounts (15 cm at 40°, 12 cm at 35°) saw the first stair, and all 24 walks
   fell. In the 12 of them that were looked at, that was on the fourth stair or later.
2. The shank leans forward by 28 to 36° on stairs, so the lidar is lower and looks down more. The second rule knows that. Its limit of 16 cm was chosen on these 14 pairs.
3. Then came six new mounts and the chosen one, with people 0 to 2, who had no part in the rule:

| Mount | 15 cm stairs: rule, falls | 19.6 cm stairs: rule, falls |
| --- | --- | --- |
| **22 cm, 44°** | good, 0 of 12 | good, 0 of 12 |
| 21 cm, 43° | good, 0 | good, 0 |
| 25 cm, 48° | good, 0 | good, 0 |
| 28 cm, 60° | good, 0 | good, 0 |
| 19 cm, 41° | good, 0 | bad, 1 |
| 17 cm, 36° | good, 0 | bad, 1 |
| 21 cm, 48° | good, 0 | bad, 0 |
| 25 cm, 60° | good, 0 | bad, 0 |

**No mount that the rule calls good let anybody fall. It is careful:** what it calls bad mostly went well with these people, too, who are taller on average than those before.

**The lower place costs nothing.** People 0 to 2, 28 cm and 55° → 22 cm and 44°:

| Errors drawn by chance | Falls | Shape of the push | Size of the push |
| --- | --- | --- | --- |
| Healthy, all grounds | 0 → 0 of 42 | 0.89 → 0.89 | 0.82 → 0.82 |
| Drop foot, all grounds | 0 → 0 of 42 | 0.88 → 0.89 | 0.83 → 0.84 |
| Drop foot, stairs up | 0 → 0 of 48 | 0.95 → 0.94 | 0.93 → 0.93 |
| Drop foot, stairs up, errors at their limits | 0 → 0 of 12 | 0.95 → 0.95 | 0.89 → 0.89 |
| Drop foot, stairs down, without errors | 0 → 0 of 3 | 0.88 → 0.89 | 0.78 → 0.79 |
| MyoAssist, healthy | 0 → 0 of 18 | | |
| MyoAssist, weak shin | 5 → 7 of 27 | | |

Half of the errors of the gap in the air are above 35 mm, and it was 34. With so few walks, 5 and 7 falls are no difference that one can be sure of.

### Standing with bent knees is fine now

December 31, 2026. **The lidar was believed to lean by as much as the knees were bent while the person stood to calibrate.** The people of `course` stand with the ankle bent by about 17°, so in all
sections above, the board turned each picture by 17° too much. It did not show in the falls, so nobody noticed. It came to light when the controller was written a
second time from the equations of the paper. A test in `recordings/tests/seeing.rs` guards it now.

Everything with a lidar was run again, with the sensors where [`crates/ankle`](../crates/ankle/README.md) has them. People 0 to 2, before → after:

| Errors drawn by chance | Falls | Shape of the push | Size of the push |
| --- | --- | --- | --- |
| Healthy, all grounds | 0 → 0 of 42 | 0.89 → 0.89 | 0.82 → 0.81 |
| Drop foot, all grounds | 0 → 0 of 42 | 0.89 → 0.90 | 0.84 → 0.85 |
| Drop foot, stairs up | 0 → 0 of 48 | 0.94 → 0.93 | 0.93 → 0.91 |
| Drop foot, stairs up, errors at their limits | 0 → 0 of 12 | 0.95 → 0.94 | 0.89 → 0.87 |

Without errors, 3 walks each, healthy / drop foot. Nobody fell:

| Ground | Shape of the push | Size of the push | Ball lands, m/s |
| --- | --- | --- | --- |
| Level | 0.92 / 0.93 | 0.75 / 0.83 | 0.6 / 0.6 |
| Level, fast | 0.88 / 0.89 | 0.72 / 0.76 | 0.6 / 0.7 |
| Uphill | 0.88 / 0.90 | 0.88 / 0.95 | 0.8 / 0.9 |
| Downhill | 0.89 / 0.88 | 0.78 / 0.84 | 0.7 / 1.3 |
| Stairs up | 0.92 / 0.93 | 0.85 / 0.90 | 0.5 / 1.7 |
| Stairs down | 0.93 / 0.94 | 0.86 / 0.87 | 0.6 / 1.9 |
| Logs | 0.87 / 0.86 | 0.93 / 1.01 | 0.6 / 1.5 |

In MyoAssist, nothing changed (0 of 18, and 7 of 27 with a weak shin), because that person stands straight.

**The gap in the air is far better.** Played back on the 21 recorded walks, half of the errors in the swing are above 5 mm now, and 45 → 9 mm with the front mount of before. But the map takes the ball
to be on the floor in 8 % of the moments in which it is more than 2 cm up (front mount: 2 → 5 %).

**The rule for the height of the lidar still holds.** All mounts were walked again, 12 walks each. The mounts of the table [above](#the-height-of-the-lidar-from-geometry) let nobody fall any more, not even
those that the rule calls bad. The 14 pairs that its limit was chosen on, with people 3 to 5:

| Mount | 15 cm stairs: rule, falls | 19.6 cm stairs: rule, falls |
| --- | --- | --- |
| 28 cm, 55° | good, 0 | good, 0 |
| 21 cm, 43° | good, 0 | good, 0 |
| 21 cm, 52° | good, 0 | bad, 3 |
| 15 cm, 40° | bad, 2 | bad, 12 |
| 21 cm, 60° | bad, 12 | bad, 12 |
| 12 cm, 35° | bad, 9 | bad, 12 |
| 12 cm, 40° | bad, 12 | bad, 12 |

### Which filter is best for the angles, and the check of the encoder

December 31, 2026. There are two different questions: how foot and shank are turned **against each other**, and how the foot is turned **against gravity**.

**Every filter got the same chance.** 400 random settings for each (200 for the slow ones in 3D), chosen on 14 legs: one person of `course` on all grounds. The table is for 126 other
ones, with other people and other errors of the sensors. The person with muscles had no part in the choice at all. The errors: gyroscopes off by 0.01 rad/s and 0.5 %, accelerometers off by 0.2 m/s², IMUs crooked by 1° and 5 mm from where they should be. Each number is the RMS, then
the worst moment of all, in °. The time is for one step on a computer.

| Between foot and shank | `course` | With muscles | Time |
| --- | --- | --- | --- |
| Two filters that wait for calm moments, as `JointAngle` does, with their best settings | 4.3, 17 | 5.4, 16 | 0.1 µs |
| Same push at the joint, complementary filter | 0.70, 3.5 | 0.94, 3.9 | 0.6 µs |
| **The same, and odd readings count less. That is [`joint`](../crates/outrigger/src/joint.rs)** | 0.64, 2.9 | 0.47, 2.4 | 0.6 µs |
| Same push, Kalman filter for angle and offset | 0.48, 2.2 | 0.68, 3.3 | 0.7 µs |
| The same, and odd readings count less | 0.38, 1.7 | 1.03, 5.2 | 0.6 µs |
| Same push, error-state Kalman filter in 3D, 12 errors | 0.54, 2.6 | 0.81, 3.1 | 12 µs |
| The same, and odd readings count less | 0.43, 1.8 | 0.44, 2.8 | 8 µs |

- **What gets compared matters much more than the kind of filter.** The push at the joint makes it 7 to 11 times better. After that, all filters are within some tenths of a °.
- **Kalman filters are not worth it here.** The best one is 0.2° better at most, and takes over ten times as long. For a single hinge, an error-state filter and a plain Kalman filter are
  the same thing, because angles around one axis just add up. The difference only shows in 3D.

| Foot against gravity | `course` | With muscles |
| --- | --- | --- |
| Waits for calm moments, as `JointAngle` does | 1.2, 5.4 | 1.3, 4.6 |
| The same with the best settings of this search | 0.58, 3.3 | 0.98, 4.3 |
| Kalman filter with gravity | 0.66, 7.4 | 0.47, 1.9 |
| **Error-state filter with gravity, and the ball stands still while the lidar says so. That is [`tilt`](../crates/outrigger/src/tilt.rs)** | 0.23, 1.3 | 0.35, 1.2 |

- **An error-state filter knows the tilt of the foot 4 to 5 times better,** if it uses both the standing foot and gravity. Its settings are round numbers. Three times more or less of any
  of them hardly changes anything.
- **Gravity is what keeps it safe.** If the lidar says that the foot stands all the time, or never, or stops in the middle, the worst error is 5°. Without gravity, it was up to 85°.
- An error-state filter in 3D with both IMUs and gravity, but without the floor, did not settle within the walks with muscles (20° off). Nothing was tuned on those, so that is no last word.

**In the controller, it is part of a circle:** the tilt makes the map of the floor, and the map says when the foot stands. A wrong tilt can make a wrong map, which keeps the tilt wrong. In the first
version, 0.3 s without the accelerometer were enough for an error of 34° that stayed for seconds. Three things end that:

- The filter that waits for calm moments still runs beside it, because it needs no floor. The new one starts from it, also after more than 10 ms without a reading.
- If both are 20° apart, the trust ends until they agree again. A smaller limit does not work: with nothing broken, the calm one was up to 13° off in MyoAssist.
- A ball that seems much faster than it should be slides, and then counts less. Before, a foot that slid by 60 cm looked tilted by up to 17°. Now it is up to 7°. But that is
  sensitive: with a check that is 20 % weaker, it was 23° once. Walking itself does not depend on it.

This is the error inside the whole controller, with its own map of the floor, on 21 recorded walks of `course` and 10 with muscles:

| RMS, worst, in ° | Only calm moments | With the floor |
| --- | --- | --- |
| `course`, with the errors of real sensors | 1.19, 4.5 | 0.30, 1.0 |
| With muscles, without the constant part of up to 1°, because a heel bone has no exact 0 | 0.31, 2.3 | 0.07, 0.3 |
| 3 s after 0.3 s without the accelerometer of the foot | 4.5 at worst | 0.9 at worst |
| 3 s after 0.3 s without any reading of that IMU | 4.3 at worst | 2.2 at worst |
| 3 s after 0.2 s in which the board stood still | 4.3 at worst | 4.4 at worst |
| The gyroscope suddenly reads 3°/s too much | 13 at worst | 4.7 at worst |

Before, the fourth line was 34° at worst, some of it with full trust. That came from an old mistake: nobody counted the time without readings, so the angle missed what the foot turned in it. Now it counts.

**What it changes for the person: little.** With the exact tilt, played back on 7 recorded walks, the torque changed by only 0.12 N·m (RMS). And nobody walks measurably better or worse:

| Falls | Only calm moments | With the floor |
| --- | --- | --- |
| `course`, random errors: healthy and drop foot on all grounds, drop foot on stairs up | 0 of 132 | 0 of 132 |
| `course`, errors at their limits, stairs up | 0 of 12 | 0 of 12 |
| With muscles, drop foot | 4 of 48 | 4 of 48 |
| With muscles, healthy | 0 of 48 | 0 of 48 |
| With muscles on ramps, bumps and a step, healthy and not used to the device (8 of 48 without help) | 24 of 48 | 19 of 48 |
| The same, but used to it (15 of 48 without help) | 17 of 48 | 13 of 48 |
| MyoAssist, healthy | 0 of 72 | 0 of 72 |
| MyoAssist, weak shin | 35 of 108 | 30 of 108 |

All of these differences are small enough to be luck. The numbers for MyoAssist are with the corrected accelerometer, see below, and with the same seeds for both. Those of `course` and of the walks with muscles are from just before
theirs was corrected.

**An error in all of our simulated accelerometers, corrected on December 31, 2026.** MuJoCo works out accelerations before it damps the joints. For the light ankle in MyoAssist, that is about four times too much. In `course`, they were
also still those of the last torques. So the IMUs felt pushes that never happened. Now each simulator takes how the speeds really changed in the last step. The walks without a device stay the same to the last digit.

| | Before | Now |
| --- | --- | --- |
| MyoAssist: how far the summed-up speed of the foot is off within any 0.4 s, at most | 0.9 m/s | 0.03 m/s |
| `course`, level ground: the same | 0.3 m/s | 0.06 m/s |
| With muscles: the same, but after each swing | 0.1 to 0.16 m/s | below 0.01 m/s |
| MyoAssist: gap below the ball, middle error | 4 mm | 2 mm |
| With muscles: the same, and 90 of 100 are below | 4, 13 mm | 2, 7 mm |
| `course`: the same, in the air, with the errors of real sensors | 6.6 mm | 5.7 mm |

**The same controller after that.** Nothing important changes:

- **`course`:** 1 of 42 walks with drop foot, random errors and mixed grounds ended in a fall (uphill), and it was 0 before. That one stands on the edge: with ten kinds of noise, the same errors end in 2 falls now and in 1 with the
  old sensor. The other 102 walks, with random errors or with errors at their limits, had no fall.
- **With muscles:** 5 of 48 with drop foot fell (4 before), 0 of 48 healthy ones, 20 of 48 who are not used to the device on ramps, bumps and a step (19), and 13 of 48 who are (13).
- **One limit stays, and it is real:** such an IMU can only read 16 g. In MyoAssist, hard kicks reach 31 g for a moment, and in `course`, the foot goes beyond 16 g over logs. The first line of the table is without that limit. With it, the summed-up speed
  is off by up to 0.7 m/s after a kick, and by 0.8 m/s after a log. An IMU for 32 g would cover the kicks, if they are real.

All numbers in this file from before December 31, 2026 are from the old sensors.

**The check.** The controller compares the encoder with the angle at the joint. It begins to trust less from 4° on, and lets go at 6°. Before, it only saw 19°. An encoder that slips by 8° is noticed within
0.1 s, and an IMU that slips by 12° within 3 s. In healthy walks, the largest difference was 1.3° in `course` (14 walks with errors by chance) and 2.1° with muscles (10 walks, all cuffs, ramps and a step).

**What it needs:** both IMUs on stiff parts, and their places to about a cm. In reality, the bar and the plate bend a little, which nobody has measured. Look at the difference on the bench before trusting
the 6°.

### With a real motor

December 31, 2026. Before, the simulated motors did at once what they were told to, but for 4 ms of delay and 0.75 N·m of friction. Now all three simulators have the motor of [`crates/ankle`](../crates/ankle/README.md#the-motor).
Its rotor is twice as hard to turn as we had thought, its friction grows with the load, a new torque needs about 10 ms, and it gets warm. Nobody has measured ours, so `checks` also draws motors that are 15 % weaker or 10 % stronger than their datasheet.

**The controller does as well as before.** Nothing in it was changed.

| Falls | Old motor | Real motor |
| --- | --- | --- |
| `course`: drop foot, errors by chance, all grounds | 1 of 42 | 0 of 42 |
| `course`: healthy, the same | 0 of 42 | 0 of 42 |
| `course`: drop foot, stairs up, errors by chance | 0 of 48 | 0 of 48 |
| `course`: drop foot, stairs up, errors at their limits | 0 of 12 | 0 of 12 |
| MyoAssist: healthy, used to the device | 0 of 72 | 0 of 72 |
| MyoAssist: weak shin, and learned to walk with it | 9 of 36 | 11 of 36 |
| [With muscles](../sim/README.md#the-motor): drop foot, healthy | 5, 0 of 48 | 1, 0 of 48 |

- **What reaches the leg** in `course`: 0.83 of what it should without errors, and it was 0.82. The similarity is 0.855, and it was 0.866. With errors by chance, it is 0.80 and 0.872.
- **The walkers of MyoAssist had to learn anew, and that matters more than the motor.** One that had learned with the older controller `smooth` and the real motor fell after 2.5 s with the lidar controller, in 36 of 36 walks. After it had
  learned with the lidar controller, it fell in none of 36.
- **Whoever learned with healthy shins mostly falls when one gets weak all of a sudden:** 61 of 72 with the real motor. The same learning with the old motor gives 63 of 72. The older walkers fell in 21 of 72. So this test says more about
  the walker than about the device.
- **How warm it gets** is in [`crates/ankle`](../crates/ankle/README.md#the-motor).

### When the motor is hot

December 31, 2026. The controller now pushes less before the winding gets too hot, see [`crates/ankle`](../crates/ankle/README.md#it-pushes-less-before-it-gets-too-hot). In the simulations it reads a thermistor once per second, which is off by up to 3 K.
Nothing changes as long as the motor is cool: all walks of `course` have the same numbers as before. These began with a motor right at its limits, in air of 40 °C (`Exo(air=40, hot=(105, 80))`):

| Falls | Cool | At its limits |
| --- | --- | --- |
| `course`: drop foot, errors by chance, all grounds | 0 of 42 | 0 of 42 |
| `course`: healthy, the same | 0 of 42 | 0 of 42 |
| `course`: drop foot, stairs up, errors by chance | 0 of 48 | 0 of 48 |
| `course`: drop foot, stairs up, errors at their limits | 0 of 12 | 0 of 12 |
| MyoAssist: healthy, used to the device | 0 of 24 | 2 of 24 |
| MyoAssist: weak shin, and learned to walk with it | 3 of 12 | 2 of 12 |
| [With muscles](../sim/README.md#when-the-motor-is-hot): drop foot, healthy | 1, 0 of 48 | 9, 0 of 48 |

The push is 5 to 10 % smaller then, and for healthy people 12 %. The people of `course` follow a planned walk, so they cannot show how much somebody relies on the push. Those with muscles can.

### A stronger push

January 1, 2027. With the lidar, the push is now 0.3 N·m per kg on level ground (`PUSH`), and it was 0.17. Setups without a lidar keep the old one (`SHARE`), because people with drop foot fell on stairs with more. "At its limits" is a motor
that begins at 105 and 80 °C, in air of 40 °C.

| Falls | 0.17 N·m per kg | 0.3, cool | 0.3, at its limits |
| --- | --- | --- | --- |
| `course`: drop foot, errors by chance, all grounds | 0 of 42 | 0 of 42 | 0 of 42 |
| `course`: healthy, the same | 0 of 42 | 0 of 42 | 0 of 42 |
| `course`: drop foot, stairs up, errors by chance | 0 of 48 | 0 of 48 | 0 of 48 |
| `course`: drop foot, stairs up, errors at their limits | 0 of 12 | 0 of 12 | 0 of 12 |
| MyoAssist: healthy, learned with this push | 0 of 24 | 1 of 24 | 14 of 24 |
| MyoAssist: weak shin, learned with this push | 3 of 12 | 10 of 12 | 5 of 12 |
| [With muscles](../sim/README.md#a-stronger-push): drop foot | 1 of 48 | 21 of 48 | 14 of 48 |
| With muscles: healthy | 0 of 48 | 0 of 48 | 0 of 48 |

- **With drop foot, the stronger push makes people fall** in both simulations where they have to keep their balance. In `course`, they follow a planned walk and cannot show that.
- **So whoever needs the lift gets less.** The controller measures how much somebody needs the lift, and the push goes from 0.3 to 0.2 N·m per kg (`WEAK_PUSH`) with that, smoothly. Healthy people keep all of it. With that:

  | Falls with drop foot, 0.2 N·m per kg | Cool | At its limits |
  | --- | --- | --- |
  | `course`, all three groups | 0 of 102 | 0 of 102 |
  | MyoAssist, learned with 0.17 | 3 of 12 | 0 of 12 |
  | [With muscles](../sim/README.md#a-stronger-push) | 0 of 48 | 1 of 48 |

- **The devices tell each other how much their leg needs the lift.** With a hot motor, the healthy leg keeps its push as long as the weak one then. Before, 7 of 48 fell with muscles.
- **Why they fall with more push** is in [`sim`](../sim/README.md#why-people-with-drop-foot-fall), and what MyoAssist says differently.
- In all three simulators, only the right shin is weak. Nobody has tried a person with two weak shins yet.
- 12 of the 14 healthy falls with a hot motor are one walker, `used_strong_2`. It falls after 1.5 s each time, as soon as the push is weaker than what it learned with.
- **What reaches the motor** looks as much like the push of the ankle as before (similarity 0.89 to 0.95). Of its size, 75 to 86 % arrive, and it was 78 to 90 %.
- **What the heat does to it** is in [`crates/ankle`](../crates/ankle/README.md#how-hard-it-pushes).

### An insole that feels the calf

January 2, 2027. The [insole](../crates/ankle/README.md#the-insole) (FSR-12 of FSRTEK) lies between foot and plate, and `outrigger::calf` makes the torque of the calf of it. In `course`, 21 walks of three healthy people on seven grounds, after a
walk of 9 s on level ground in which it found its scales. Here the insole also steers the motor.

| Insole | How far off the torque of the ankle is | Calf, compared to no motor | Torque of the motor (RMS) |
| --- | --- | --- | --- |
| None. Load and push point come from the geometry | 0.29 N·m per kg | 66 % | 10.7 N·m |
| None, with more push | 0.28 | 64 % | 11.4 N·m |
| Rows spread evenly | **0.16** | 61 % | 11.6 N·m |
| Rows at heel, arch, ball and toes | 0.18 | 61 % | 11.8 N·m |
| Evenly, but it lies 1 cm further forward or back than thought | 0.15, 0.19 | 63, 60 % | 11.1, 12.1 N·m |
| Evenly, and flesh and shoe spread the force by 1 cm in place of 2 | 0.28 | 66 % | 10.4 N·m |
| The row at the ball of one foot dies after 5 s | 0.19 | 63 % | 11.2 N·m |
| The row at the toes of one foot dies after 5 s | 0.26 | 67 % | 10.4 N·m |

"Calf" is the square of its torque on average, because that is about how tired it gets.

- **It measures well.** The error is about half, and 0.11 to 0.16 uphill, on stairs and over logs.
- **But steering with it is not good yet.** In `course`, people follow a planned walk, so they cannot show that. Where they have to keep their balance, they fall more often:

  | Falls | Without | Rows spread evenly | Rows at heel, arch, ball and toes |
  | --- | --- | --- | --- |
  | MyoAssist, two healthy walkers that learned with this push | 1 of 16 | 9 of 16 | 11 of 16 |
  | MyoAssist, a healthy one that learned with less push | 5 of 8 | 8 of 8 | 8 of 8 |
  | MyoAssist, weak shin | 3 of 8 | 1 of 8 | 1 of 8 |
  | [With muscles](../sim/README.md#the-insole), healthy | 0 of 48 | 7 of 48 | 0 of 48 |
  | With muscles, drop foot | 0 of 48 | 1 of 48 | 3 of 48 |

- **It is not the strength of the push, but that it follows the calf.** With a push of 0.4 N·m per kg from the geometry, the motor made 10.7 N·m, and 2 of 16 fell. With 0.2 from the insole, it made 4.5 N·m, and 5 of 16 fell. With the insole counting for half, it was 6 of 16.
  The reflexes of these walkers follow the force in the calf themselves. Whether that is the reason is not tested.
- **It saves little as well:** 61 % in place of 64 % with about the same torque of the motor.
- **So the insole only measures** unless somebody calls `feel_calf`. That is what is needed to learn how a calf answers to the motor.
- **A weak leg never gets its push from the insole.** With muscles, 15 of 48 people with drop foot fell with that, because what the insole says pushes longer.
- **Nobody knows where the cells of the real insole are.** Its maker shows that only in a picture.
