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
python -m unittest test_module test_course
```

| Command | What it does | How long on two cores |
| --- | --- | --- |
| `python -m course.compare` | Three people on eight grounds, with each controller | 20 minutes |
| `python -m course.broken` | Breaks one sensor after another | 5 minutes |
| `python -m course.learn` | Learns the correction of the torque from three other people | 10 minutes |
| `MUJOCO_GL=egl python -m course.film walk.mp4` | A video. It also needs FFmpeg, Pillow and Matplotlib | 5 minutes |

### What came out so far

On December 29, 2026, with motors on both legs. *Shape* says how much the torque of the motor looks like what the ankle has to hold: 1 is the
same shape. *Effort* is the average of the squared torque of the calf, compared to walking without help. Nobody fell.

| Ground | PJMC | Timed push | Reactive | All-knowing |
| --- | --- | --- | --- | --- |
| Level | 0.93, -26 % | 0.34, -7 % | 0.94, -26 % | 0.98, -30 % |
| Level, fast | 0.90, -28 % | 0.32, -7 % | 0.91, -28 % | 0.98, -33 % |
| 6° up | 0.96, -23 % | 0.58, -14 % | 0.97, -25 % | 0.99, -27 % |
| 6° down | 0.95, -27 % | 0.30, -6 % | 0.96, -27 % | 0.99, -29 % |
| Stairs up | 0.97, -24 % | 0.59, -15 % | 0.98, -26 % | 0.99, -27 % |
| Stairs down | 0.94, -23 % | 0.47, -11 % | 0.95, -25 % | 0.98, -27 % |
| Over logs | 0.97, -25 % | 0.50, -14 % | 0.97, -27 % | 0.99, -28 % |
| Stop and go | 0.93, -24 % | 0.26, -4 % | 0.95, -26 % | 0.99, -29 % |

- **PJMC** (proportional joint moment control, as in OpenExo) multiplies the push of the toes with a number. That is hard to beat here. The reactive
  controller is as good or slightly better on every ground, and needs no setpoint that fits the person.
- **The all-knowing** one gets the true torque of the ankle and has no limit on how fast it changes. So it is what better sensors and a faster
  motor could still bring: 1 to 5 % less effort.
- **Being late costs most.** With a motor that may only change by 500 N·m/s instead of 1500, the shape on fast level ground was 0.85.
- **The correction that was learned is hardly worth it.** It makes the error of the torque 4 to 17 % smaller on people and grounds that it has never seen.
  In the table, that changes nothing.

It lets go when a sensor breaks. This is for one sensor of the right leg, on all grounds and people:

| Broken | Noticed | After, in the middle and at most |
| --- | --- | --- |
| Nothing | 0 % | no false alarm in 24 walks |
| Insole unplugged | 100 % | at once |
| Encoder stuck, or slipped by 15° | 100 % | 0.1 s, 0.3 s |
| Foot IMU stuck | 100 % | 0.3 s, 0.8 s |
| Insole reads 0 | 100 % | 0.4 s, 1.2 s |
| Insole stuck | 100 % | 0.8 s, 1.1 s |
| Toe cells dead | 100 % | 0.8 s, 5.5 s |
| Insole reads double | 100 % | 0.8 s, 4.3 s |
| Insole reads half | 100 % | 2.0 s, 6.7 s |
| Shank IMU slipped by 25° | 100 % | 3.9 s, 5.7 s |
| **Foot IMU slipped by 25°** | **79 %** | 5.8 s, 7.3 s |
| **Heel cells dead** | **0 %** | never |

The fit check (`course.fit`) found the slack of the cuff within 0.1°, its stiffness within 3 %, and the friction within 0.15 N·m. The cuff in the
simulation is as simple as the check thinks it is. A real one is not.

### What it can and cannot show

- **It shows** whether the estimate of the torque holds on ground that nobody tuned it for, and whether it notices broken sensors.
- **It does not show that people save effort.** This person makes exactly the torque that is left, 50 ms later. A real one may not.
- The person follows a plan and has no muscles. A small aid holds the balance: a force of up to 8 % of the weight on the trunk, and a moment.
- The torque of its ankle jumps more than that of people, above all when the other foot lands. On stairs down, the heaviest person hits the floor with 8
  times the weight for a moment.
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
| PJMC, 0.26 N·m/kg | -21 %, -24 % | -11 %, -15 % | 4.9, 4.9 N·m | 0.95, 0.97 |

- How the walker got used to it changes as much as which controller it was. So this does not show which one is better.
- Energy shaping was trained on the torques of this very walker, and pushes harder.
- **When the insole was unplugged,** the right motor let go within 12 ms, and the left one 0.6 to 0.8 s later. One walker went on. The other one fell 6 to
  13 s later, each of three times. Losing the help all at once is a danger of its own.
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
