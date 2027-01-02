# outrigger-sim

A simulated person with muscles and reflexes who wears an exoskeleton on each ankle. The physics engine [MuJoCo](https://mujoco.org) computes
bones, joints and the floor. For computers.

The person is the walker of [MyoAssist](https://github.com/neumovelab/myoassist) with 22 muscles, written again in Rust. New are tendons that
stretch, flesh under the cuff, other grounds, and somebody who gets used to the motors while walking.

> **It is a model.** It says whether a controller makes this person stumble. It does not say how much a real person gains.

```rust,no_run
use outrigger_sim::{exo::Off, ground::Ground, nerves::Nerves, walker::{Muscles, Numbers, Person, Settings, Walker}};

let person = Person::new(Ground::level(), Muscles::ELASTIC)?;
let settings = Settings { nerves: Nerves::STURDY, plumb: true, ..Settings::default() };
let mut walker = Walker::new(&person, &Numbers::read("walkers/sturdy.txt")?, &settings)?;
let walk = walker.walk(&mut Off, 20.0)?;
assert!(walk.fell.is_none());
# Ok::<(), outrigger_sim::world::Error>(())
```

## Get MuJoCo

It needs version 3.17.0. The library comes with MuJoCo's Python package:

```sh
pip download mujoco==3.17.0 --no-deps -d wheel
unzip -j wheel/*.whl 'mujoco/libmujoco*' -d mujoco
ln -s libmujoco.so.3.17.0 mujoco/libmujoco.so
export MUJOCO_DYNAMIC_LINK_DIR=$PWD/mujoco LD_LIBRARY_PATH=$PWD/mujoco
```

Or use the feature `download`, which takes a build of the people who make the bindings `mujoco-rs`.

## Programs

| Command, after `cargo run --release --bin` | What it does |
| --- | --- |
| `walk -- walkers/level.txt --exo shaping:0.15 --after 5` | Walks, and says how it went |
| `tune -- walkers/level.txt new.txt --tilt 2 --grow tilt` | Learns to walk under other conditions, in small steps |
| `walk -- walkers/looks.txt --ground step:0.05 --run-ups 40` | Says how many of 40 run-ups manage that step |
| `sturdy -- walkers/sturdy.txt --like sturdy --shake 0.01 --exam 3000` | Says how many of 80 trials a walker passes, with four kinds of tendons |
| `sturdy -- walkers/ground.txt --like sturdy --shake 0.01 --on ground --tread 0.7` | The same for steps, stairs, ramps and bumps |
| `harden -- walkers/sturdy.txt new.txt --like sturdy --shake 0.01 --minutes 20` | Makes a walker sturdier, with new trials in each round |
| `flesh -- walkers/sturdy.txt --like sturdy --strap snug --exo pjmc:0.26 --after 20` | Says what the flesh under the cuff does to the help |
| `tendon -- senses walkers/level.txt` | Says what tendons that stretch do to the reflexes |
| `ankle -- walkers/sturdy.txt --like sturdy --strap snug --exo lidar:0.26 --after 20 --ramp 10 --seconds 60 --walks 6` | Runs the ankle device with its lidar, and says how well it knows the gap and how much it helps. `--drop 0.1` makes the right shin weak after 5 s |
| `measure -- walkers/sturdy.txt --like sturdy --strap snug --exo lidar:0.26 --after 5 --ramp 5 --seconds 40` | Says how well the sensor between actuator and bar and the IMU on the cuff measure what the leg gets |
| `adapt -- walkers/tutorial.txt --device tutorial --exo reactive:0.15 --after 20 --ramp 40 --learn 10 --seconds 120` | Compares getting used to a motor with not doing so |

Each one prints its options if it gets a wrong one.

## Where things are

| File | What |
| --- | --- |
| `world.rs` | The wrapper around MuJoCo |
| `reflex.rs` | The reflexes, after Song and Geyer (2015) |
| `walker.rs` | The person: puts everything together |
| `muscle.rs` | Muscles with tendons that stretch |
| `cuff.rs` | Slack, strap, flesh and drag between the motor and the leg. The flesh gets firmer when the muscles work |
| `ground.rs` | Slopes, stairs, single steps, logs and uneven ground |
| `look.rs` | Where to put the feet, and how the gait shifts with the grade |
| `nerves.rs` | How often the reflexes answer, and how late they feel |
| `trial.rs` | Pushes, slopes, bumps, long walks, steps, stairs and ramps to judge walkers by |
| `sensors.rs`, `exo.rs` | IMUs, insole, encoder, distance sensor and lidar, and the controllers of `outrigger`. The ankle device has its sensors where [`crates/ankle`](../crates/ankle) says |
| `sheet.rs` | The insole between foot and plate |
| `tune.rs` | The search for the numbers of a walker (CMA-ES) |
| `stride.rs`, `adapt.rs` | Getting used to a motor from stride to stride |

## What came out so far

On December 29, 2026.

**It moves like the one in Python.** With MuJoCo 3.17.0 in both, the positions of all joints are the same to 2·10⁻⁸ after 20 s of walking, for
three walkers. `tools/record.py` makes the recordings that the tests compare with.

**It is faster.** 20 s of walking take 0.5 s on one core, about 38 times real time, and 0.8 s with all sensors. Python walks at about 9 times real
time, and 3.5 with sensors. A walker learned to go 2° uphill in 35 s on two cores.

**Tendons that stretch need another walker.** With them, all old walkers fall within 10 s. After some minutes of tuning, `elastic` walks for 70 s
and then falls. The tendons of its calf take up about 10 J in each step. With an Achilles tendon that gives 8 % and not 10 %, it falls after 3 s.

**Getting used to a motor while walking works for one walker of three.** Falls in 10 walks of 120 s, without and with learning, where the motors
start after about 20 s and get stronger for 40 s:

| Controller | `tutorial` | `level` | `slow` |
| --- | --- | --- | --- |
| Energy shaping, 15 % | 10, **2** | 10, 10 | 5, 8 |
| Reactive, 15 % | 10, **3** | 10, 9 | 7, 6 |
| IMUs only, 15 % | 10, **1** | 10, 5 | 8, 10 |
| PJMC, 0.26 N·m/kg | 9, **1** | 10, 9 | 4, 8 |
| Timed push, 20 N·m | 10, 9 | 10, 10 | 8, 10 |
| **All** | 49, **16** of 50 | 50, 43 | 32, 42 |

In the walks without a fall, the total torque of the ankle came back to 0.98 to 1.00 of what it was, as it does in people, and the effort of the calf
went down to 0.56 to 0.77. Without learning, these were 1.07 to 1.14 and 0.93 to 0.96. The ten walks differ in the noise of the sensors and in when
the motors start. They are not ten people. For `slow`, learning made it worse.

### The sturdy walker

On December 30, 2026. **Use this one,** with `--like sturdy`. The results above are from those before it.

Since then, relaxed elastic muscles pull half as hard as in MuJoCo, unless somebody asks for `--traits passive:1`. `elastic` was tuned and measured with that.

All walkers above walk on a narrow path. Four ideas were tried against that ([plan](../docs/plans/sim-balance.md)). Each walker gets 160 trials that no search has seen: pushes
up to 30 N·s, slopes up to 3°, bumps up to 3 cm, and walks of 40 s. In each trial, all numbers of the walker are changed by up to 1 %, because
single files can be lucky.

| Walker | Tendons | Passed | Push | Slope | Bumps | Long |
| --- | --- | --- | --- | --- | --- | --- |
| `elastic`, before | 8, 10, 12 % | 3, 4, 5 % | 4, 4, 5 | 0, 0, 1 | 0, 2, 2 | 1, 0, 0 of 40 |
| **`sturdy`** | 8, 10, 12 % | **62, 59, 62 %** | 34, 34, 33 | 19, 17, 18 | 6, 3, 8 | 40, 40, 40 of 40 |
| `level`, before | stiff | 25 % | 18 | 4 | 3 | 15 of 40 |
| `level --nerves 2:12 --plumb yes` | stiff | 44 % | 21 | 11 | 5 | 34 of 40 |

What did it, for elastic tendons, on 80 other trials:

| Step | 8, 10, 12 % |
| --- | --- |
| `elastic` as it was | 2, 5, 10 % |
| The reflexes answer every 2 ms with a steady delay of 10 ms, and not every 20 ms | 41, 40, 39 % |
| and half the passive pull of the muscles | 56, 55, 54 % |
| and 25 minutes of `harden` | 62, 65, 56 % |

**Getting used to a motor works now.** 10 walks of 120 s for each controller, with help that grows over 40 s: with learning, nobody fell with energy shaping, reactive,
PJMC or the timed push, and without it, 1 of 40 did. The total torque of the ankle came back to 0.99 to 1.00 of what it was (1.09 to 1.12 without learning), and the effort of the calf
went down to 0.71 to 0.75. Nobody fell either when the help stopped at once (24 walks), came without a slow start (8), or through a cuff (6).

**It gets up a step of 5 cm without looking** in 25 of 40 run-ups, and `elastic` did in 2. Down 5 cm: 2. With the look of `looks.txt`, which was not tuned for it: 23 up and 23 down.
Stairs of 5 cm: still none.

**What is a choice, and not a finding:** half the passive pull was picked because it scored best, and is what elastic muscles have at first. The curve that Thelen (2003) gives for young adults is weaker still for most
muscles, so it goes the right way. The delay of 10 ms is the same for all senses. In people, it is longer for the ankle than for the hip.

### Flesh under the cuff

On December 30, 2026. **Use `--strap snug` for data of the exoskeleton.** `--cuff yes` is the simple one from before, and what was measured with it stays the same to the last bit.

With `--strap`, the shin and the calf are two springs that a strap squeezes. They get firmer and thicker when the muscles under them work, and the IMU of the shank sits on the frame,
which moves against the leg. [`cuff.rs`](src/cuff.rs) says which numbers were measured on people and which are guesses.

`sturdy`, 6 walks of 90 s for each line, measured from 50 s on, with learning. *Snug* is 30 mmHg.

| Controller | Fit | Motor's peak | At the ankle | Shank moves in the cuff | Ankle gets in each push-off | Effort of the calf |
| --- | --- | --- | --- | --- | --- | --- |
| PJMC, 0.26 N·m/kg | rigid | 18.8 N·m | 18.8 N·m | 0 mm | 6.7 J | 0.0345 |
| | loose | 19.0 | **23.5** | 26 mm | 6.1 J | 0.0346 |
| | snug | 18.9 | 18.1 | 12 mm | 6.2 J | 0.0348 |
| Reactive, 15 % | rigid, snug | 18.8, 18.2 | 18.8, 17.6 | 0, 12 mm | 7.5, 6.4 J | 0.0335, 0.0337 |
| IMUs only, 15 % | rigid, snug | 19.7, 20.5 | 19.7, 19.1 | 0, 12 mm | 8.4, 7.5 J | 0.0346, 0.0351 |
| **Energy shaping, 15 %** | rigid, snug | 22.0, **17.4** | 22.0, 16.9 | 0, 12 mm | 6.5, **4.4 J** | 0.0338, 0.0361 |
| Timed push, 20 N·m | rigid, snug | 19.9, 19.9 | 19.9, 19.8 | 0, 13 mm | 4.0, 3.4 J | 0.0347, 0.0358 (2 of 6 fell) |

Without a motor, the calf's effort is 0.0469.

- **Slack is worst.** The rotor runs through it and hits the leg, so the ankle feels a jolt of 23.5 N·m where the motor makes 19.
- **Tighter than snug does not help.** In walks of 60 s with PJMC, 80 mmHg moved as much as 30 (12 mm), and the pressure on the skin doubled from 59 to 119 mmHg.
- **Energy shaping goes by the angle of the shank,** and the frame leans up to 2.4° over it. With the IMU on the bone, its peak is 20.4 N·m and not 17.4.
- **The activation of the muscles changes the pressure, and hardly the torque.** 4 to 7 mmHg more on shin and calf. The motor pushes through the flesh, so its torque arrives however firm that is.
- **The guesses matter for motion, and not for torque.** With flesh half or twice as stiff, the shank moves 19 or 7 mm and the ankle gets 17.6 or 18.5 N·m.

A rigid cuff has the drag of the motor as well, but no rotor. So these differences are not the flesh alone.

**The controllers with a distance sensor cope well with flesh.** `smooth` and `seeing` should do 15 % of what the ankle holds. 6 walks of 90 s for each number, with learning, measured from 50 s on while the
foot is on the floor. Nobody fell.

| Fit | `smooth`: gives on average | off by (RMS, of 9 N·m) | `seeing`: gives | off by |
| --- | --- | --- | --- | --- |
| Rigid | 84 % of what it should | 2.2 N·m | 91 % | 2.2 N·m |
| Tight, 80 mmHg | 83 % | 2.3 | 90 % | 2.4 |
| Snug, 30 mmHg | 81 % | 2.4 | 88 % | 2.5 |
| Snug, flesh half as stiff | 80 % | 2.5 | 88 % | 2.5 |
| Loose | 77 % | 2.6 | 84 % | 2.8 |

So most of what is missing is missing with a rigid cuff, too.

### The ankle device with its lidar

On December 30, 2026. The program `ankle`, with `--like sturdy --strap snug` and 15 % of the ankle's torque. Both IMUs sit on the device, and the lidar outside of the bar, 55° down.

**The lidar does as well as a distance sensor, with flesh under the cuff, too.** The middle error of the gap is 3 to 5 mm, and 9 of 10 are below 13 to 21 mm. It is right about contact in 97 to 98 % of
all moments. The shape of the push is 0.97 to 0.99, and 73 to 82 % of its size arrives, up to 14 N·m.

**With drop foot, it keeps this person up.** `sturdy`, 12 walks of 40 s, where the right shin gets 10 % of its nerve signal from 5 s on:

| Help | Fell | Most push and lift |
| --- | --- | --- |
| None | 10 of 12 | |
| **Push and lift, finds out by itself** | **1 of 12** | 13.8 and 10.6 N·m |
| Push and lift, knows it from the start | 1 of 12 | 13.8 and 11.4 N·m |
| Lift only | 5 of 12 | 1.5 and 11.0 N·m |
| Push and lift, healthy shin | 0 of 12 | 13.7 and 0 N·m |

**On ramps and bumps, a person who has not got used to the motor falls more often with it.** `ground`, 12 walks for each number. *At once* starts the motors after 1 s, right before the ground
changes. *Used to it* has 90 m of level ground first, with learning:

| Ground | At once: no help, lidar, distance sensor | Used to it: no help, lidar, distance sensor |
| --- | --- | --- |
| Uphill 2.4° | 4, 10, 8 | 2, 2, 3 |
| Downhill 2.4° | 0, 5, 2 | 2, 0, 2 |
| Bumps of 1 cm | 4, 10, 8 | 8, 11, 6 |
| Step of 5 cm | 0, 1, 2 | 3, 4, 3 |
| **All, of 48** | **8, 26, 20** | **15, 17, 14** |

So nobody should start on a ramp. Once used to it, no difference can be seen with so few walks. This walker falls on bumps without any help, too.

**How high the cuff is does not matter for the controller.** The lidar was at 28 cm for the tables above. Now it is at 22 cm, 44° down, below a cuff that slides. December 31, 2026, after the
[fix for bent knees](../python/README.md#standing-with-bent-knees-is-fine-now), with the filter for the tilt of the foot, the corrected accelerations and the [real motor](#the-motor). `sturdy`, 12 walks of 40 s each:

| Middle of the cuff above the ankle (`--strap snug:HEIGHT`) | Drop foot, fell | Healthy, fell | Shape, size of the push, healthy |
| --- | --- | --- | --- |
| 27 cm | 0 | 0 | 0.99, 0.74 |
| 30 cm | 0 | 0 | 0.99, 0.74 |
| 33 cm | 1 | 0 | 0.99, 0.74 |
| 36 cm | 0 | 0 | 0.99, 0.74 |

Without help, all 12 with drop foot fell. The middle error of the gap is 2 mm in all of them, and 9 of 10 are below 7 mm. A low cuff has to press harder on the leg for the same torque.

On other grounds, falls in 12 walks each, with the lidar at 22 cm:

| Ground | At once: no help, with it | Used to it: no help, with it |
| --- | --- | --- |
| Uphill 2.4° | 2, 10 | 3, 1 |
| Downhill 2.4° | 0, 1 | 1, 3 |
| Bumps of 1 cm | 7, 7 | 8, 9 |
| Step of 5 cm | 0, 2 | 3, 4 |
| **All, of 48** | **9, 20** | **15, 17** |

### The motor

Since December 31, 2026, the motor is the one of [`crates/ankle`](../crates/ankle/README.md#the-motor), here and in the two Python simulators. Before, it was a perfect one with 0.75 N·m of friction, and its
rotor was half as heavy and only there with a cuff.

- **The controller does as well as before.** With the old motor, 5 of 48 with drop foot and 0 of 48 healthy ones fell, and on other grounds 20 and 13 of 48. Such small differences are luck.
- **The heavier ankle throws off the finely tuned walkers.** `slow` and `up` fall within 5 s, and `soft` was not steady before. `level`, `looks`, `sturdy` and `ground` walk on. A device without a
  rotor (`Device { rotor: 0.0, .. }`) has the old motor.
- **It brakes the foot when that slaps the floor.** These walkers bring the foot down with up to 30 rad/s, much faster than people do. That is as fast as the battery can turn the motor. So it
  holds against it for about 10 ms, with up to 20 N·m, even if the controller wants nothing. In the program `ankle`, that shows up as a lift of healthy people.

### A stronger push

January 1, 2027. `PUSH` went from 0.17 to 0.3 N·m per kg, see [`crates/ankle`](../crates/ankle/README.md#how-hard-it-pushes). `sturdy` with drop foot, a cool motor, and the cuff at 27 to 36 cm, 48 walks each:

| Push, N·m per kg (`--exo lidar:`) | Fell |
| --- | --- |
| 0.17 (0.15) | 1 |
| 0.20 (0.17) | 0 |
| 0.23 (0.20) | 5 |
| 0.27 (0.23) | 14 |
| 0.30 (0.26) | 21 |
| 0.30, and it gets there within 15 s in place of 2 | 21 |

- **Healthy people do not mind on this floor:** 0 of 48 fell with 0.3 N·m per kg. On [another kind of level floor](#the-stronger-push-on-other-grounds), 38 of 48 did.
- **With drop foot, 0.2 N·m per kg is the most that is safe here.** So the controller goes down to that by itself, the more somebody needs the lift (`WEAK_SHARE`). With `--exo lidar:0.26`, none of 48 fall now, though it is not
  told that they have drop foot, and 7 of 48 with a motor at its limits, until both legs counted as needed (1 of 48 since then). The table above was made before that. This walker never got used to a device, and those of MyoAssist that did are [here](../python/README.md#a-stronger-push).
- **Healthy people with a motor at its limits** (`--warm 40:105:80`) do not fall either (0 of 48).

### Why people with drop foot fall

January 1, 2027. `sturdy`, 48 walks each, 0.3 N·m per kg and a cool motor if nothing else is said. Each time, only one thing was changed.

| What | Fell |
| --- | --- |
| 0.3 N·m per kg on both legs | 21 |
| 0.3 on the healthy leg, 0.2 on the weak one | **0** |
| 0.2 on the healthy leg, 0.3 on the weak one | **27** |
| The weak leg gets 0.3 only while the ankle bends, or only while it pushes off | 5, 12 |
| The shin is weak only in the air, or only on the floor | 4, 15 |
| The shin is weak only in the first 0.12 s after the landing | 8 |
| The shin is weak all the time but then | **0** |

- **Only the push on the weak leg makes them fall.** So it is right that this leg gets 0.2, and the healthy one may keep 0.3.
- **Nobody trips.** In the air, the toes stay 3 cm above the floor on average, at their lowest point. The trunk tips forward over the weak leg, by 36° with two healthy legs, 39° with a weak shin, and 41° with a strong push on top, until the walker cannot catch
  it anymore. The walker leans forward much more than people do, so it has little left before that.
- **Here, the shin is missed most right after the landing.** It holds against the floor then, and the motor lets go at that moment.
- **But a motor that does that is no solution.** With a brake after the landing, 10 of 48 fell here instead of 21. In MyoAssist, more fell: 9 of 12 instead of 3 with a walker that knows drop foot, and 22 of 24 instead of 20 with walkers that do not.
  There, a shin that is only strong right after the landing did not help anybody (7 and 8 of 8 fell), and one that is only weak then did little harm (1 and 3 of 8). So this was tried, and is not in the controller. Where the two
  simulations disagree, only people can tell.

**With a hot motor, it was something else.** The push on the *healthy* leg fell from 22 to 7 N·m within 8 steps, while the weak leg kept its own. With a cool motor and only the healthy leg at a third of its push, 12 of 48 fell. Whoever has one weak leg depends on
both devices. So they tell each other now, and with `--warm 40:105:80`, 1 of 48 falls instead of 7.

### The stronger push on other grounds

January 2, 2027. `--exo lidar:0.26`, which is 0.3 N·m per kg, and `lidar:0.15`, which is 0.17, with `--like sturdy --strap snug` and a healthy shin.

**With the stronger push, it matters how MuJoCo computes level ground, so "nobody healthy falls" is not certain.** `Ground::level` is an endless plane. The level ground in front of a step down or a ramp down is a box with the
same height. Here the step down is 99 m away, and nobody gets there. `sturdy`, 48 walks of 40 s, motors from 1 s on:

| Level ground | No push | 0.17 | 0.3 N·m per kg |
| --- | --- | --- | --- |
| Plane | 0 fell | 0 fell | 0 fell |
| Box (`--ground step:-0.05 --run-up 99`) | 0 fell | 4 fell | **38 fell** |

- With the toes down by 17°, the model's toes touch the plane at 4 points, and the box at 2. That is the likely reason, and nobody has tried to change only that.
- Neither of them is a real floor under a real shoe. But a push that is only safe on one of them has little to spare. All tables with level ground here are from the plane.

**On ramps and steps, more people fall, too.** `ground`, 24 walks of 15 s, motors from 1 s on, as in the lines "at once" [above](#the-ankle-device-with-its-lidar):

| Ground | No push | 0.17 | 0.3 N·m per kg |
| --- | --- | --- | --- |
| Level, plane | 0 | 0 | 0 |
| Level, box | 0 | 0 | 9 |
| Uphill 2.4° | 5 | 16 | 24 |
| Downhill 2.4° | 0 | 2 | 6 |
| Bumps of 1 cm | 14 | 15 | 18 |
| Step up of 5 cm | 0 | 0 | 8 |

- **Uphill is worse than the box alone.** Downhill and behind the step, it may all be the box.
- With 90 m of level ground to get used to it, 5, 4 and 23 of 24 fell uphill. Downhill, 18 of the 19 falls with the strong push came before the ramp, on the box.

### When the motor is hot

This was with a push of 0.17 N·m per kg.


`--warm 40:105:80` starts with air of 40 °C, a winding of 105 °C and a housing of 80 °C, which is right at the limits of the [controller](../crates/ankle/README.md#it-pushes-less-before-it-gets-too-hot). `sturdy`, 48 walks each,
with the cuff at 27 to 36 cm:

| Motor | Drop foot, fell | Healthy, fell | Size of the push: drop foot, healthy |
| --- | --- | --- | --- |
| Cool | 1 | 0 | 0.73, 0.74 |
| At its limits | 9 | 0 | 0.65, 0.66 |

- **People with drop foot need the push, too.** With a cool motor and another share of the push in place of 15 %, 2 of 6 fell with 10 %, 5 of 6 with 5 %, and 6 of 6 with none, though the toes were held up each time. This walker
  never learned to do without.
- **So it must not take more than it has to.** A first version was twice as careful with what it was unsure about. It took most of the push right after the board was switched on with a warm motor, and 12 of 12 fell.
- **The best protection is a break before that.** The shares fall slowly, long before the limits.

### The insole

January 2, 2027. `--insole yes` puts an insole between foot and plate ([`sheet.rs`](src/sheet.rs)), and lets it steer the motor. `--insole -0.04:0.04:0.12:0.18` says where its rows are. `sturdy`, 48 walks of 40 s each, a push of 0.3 N·m per kg:

| Insole | How far off the torque of the ankle is: right, left | Healthy, fell | Drop foot, fell |
| --- | --- | --- | --- |
| None | 14.5, 15.9 N·m | 0 | 0 |
| Rows spread evenly | 13.3, 16.0 N·m | **7** | 1 |
| Rows at heel, arch, ball and toes | 11.8, 14.2 N·m | 0 | 3 |
| The same, and a motor at its limits | | | 1 |

- **In this model, the floor pushes on two points,** at the heel and at the ball. Each has 37 % of the force. Spread evenly, the ball is right between two rows, and both read too little. A real foot is wider than a point, so this is the worst case.
- **The walker bobs more than people do.** In 100 ms, its weight is off by 45 % on average, and that of people by about 18 %. A first version of the insole took that for a fault. Now it compares both feet: what bobs is the same for both, and a
  dead cell is not.
- **That first version also gave a row a negative scale,** to explain the bobbing. That made the torque twice as wrong, and it was sure of it. Now each scale has to stay within half and double of the others.
- **The load sensors of the model miss a third of the weight,** because the plate of the device and some contacts are not in them. The insole takes the contacts themselves. Force times distance then fits to the torque of the ankle.

### How the IMUs feel

MuJoCo works out accelerations before it damps the joints. Until December 31, 2026, the IMUs and the sensor at the joint used those, and were off by 0.1 to 0.16 m/s after each swing. Now
[`World::peek`](src/world.rs) takes how the speeds really changed in the last step. The tables above that name no newer date are from before. Nobody walks differently without a device.

### The sensor at the joint and the IMU on the cuff

On December 31, 2026, with the corrected accelerations, see [above](#how-the-imus-feel), and the [real motor](#the-motor). The program `measure`, `sturdy`, 6 walks of 40 s for each line, graded from 12 s on. The sensor is an SRI M3535E between actuator and bar. The board believes that the cuff is at 30 cm.
Errors are the middle one, and what 95 of 100 are below.

**The sensor is about twelve times better than the current of the motor, except around jolts.** After calibration on the device, each axis is off by up to 0.5 % here, leaks into the others by up to
0.5 % of the range, and its zero is off by up to 0.3 %. These are guesses. With the 1 and 3 % from the catalog, the middle error is 0.10 N·m.

| Torque at the ankle, N·m off | Snug | Loose | Tight | Cuff at 27 cm | At 36 cm |
| --- | --- | --- | --- | --- | --- |
| By the current of the motor | 0.96, 3.8 | 0.85, 3.7 | 0.96, 3.8 | 0.96, 3.8 | 0.96, 3.8 |
| **By the sensor** | **0.08**, 2.3 | 0.11, 4.5 | 0.07, 2.6 | 0.14, 2.2 | 0.32, 4.6 |

What a single device finds, with 8 different sets of errors at each height (still with the old motor, whose friction does not grow with the load):

| The cuff is at | Height by the sensor | Friction by the sensor (0.75 N·m in truth) |
| --- | --- | --- |
| 27 cm | 26.2 to 27.7 cm | 0.62 to 0.67 N·m |
| 30 cm | 29.1 to 30.9 cm | 0.66 to 0.71 N·m |
| 36 cm | 34.7 to 37.1 cm | 0.74 to 0.80 N·m |

- **Around a jolt it is worse than the current,** for about 15 ms after the heel lands. The sensor is beyond its range for about 1 % of the time then. The bar has no weight in the simulation, so real
  jolts should be smaller.
- **It finds the friction of the motor.** If the motor makes up for 0.7 N·m of it (`--friction 0.7`), the leg gets what it should to 0.30 N·m and not 0.83. Jolts stay as they were. With all
  friction and the rotor known exactly, the current alone is good to 0.19 N·m, and with a third less friction than there is, to 0.41. Real friction also changes with warmth and wear, and the one here does not.
- **Walking is enough to measure the motor.** From 6 walks of 40 s, it found 0.64 N·m of friction and 7.2 % for the load, where 0.75 N·m and 8.8 % are in the simulation, and 0.0063 kg·m² of the rotor's 0.0079.
  With the cuff at 36 cm, it mixes up the two parts of the friction (0.89 N·m and 2.6 %). A bench is better for that.
- **Feeding the sensor back to the motor helps, but is not ready** (tried with the old motor). With `--feeds 1`, where the motor makes up for all that is missing, the middle error of what the leg gets falls from 0.67 to 0.38 N·m, and
  0 of 6 fell. But what 95 of 100 are below grows from 2.2 to 2.4 N·m. When the readings were not cut off at the range of the sensor, 5 of 6 fell with it. So it hangs on the jolts, which are not
  known well here. Making up for the friction does more, and nothing can start to swing.
- **Strain gauges at 7 and 15 cm on the bar** were tried first. The middle error was 0.15 N·m, because two of them have to be compared.

**The IMU on the fabric tells a loose cuff from a snug one, and not a snug one from a tight one.**

| How far the leg moves in the cuff in each second | Loose | Snug | Tight |
| --- | --- | --- | --- |
| In truth | 6.3° | 2.9° | 3.2° |
| By the two gyroscopes | 4.7° | 2.2° | 2.4° |

It shows a quarter less than there is, because the fabric turns with the bar by a fifth here. That share is a guess. If it were
half, a loose cuff would show 3.0°, hardly more than a snug one whose fabric only follows the leg (2.7°). So compare a cuff with itself, as when somebody tightens it.

### Ramps, steps and stairs

On December 30, 2026. **Use `walkers/ground.txt` for them,** with `--like sturdy`. It is `sturdy` with two additions: 19 numbers for edges, as `looks` has, and 102 that
shift the reflexes with the grade that one sees ahead, 51 uphill and 51 downhill. On level ground, both walk the same to the last bit.

**It is twice as good, and still not good.** 280 trials that no search has seen, for each kind of tendon (8, 10 and 12 %). The hardest are 15 cm and 12°, and each walker is changed by up to 1 %.
Out of 40:

| Walker | Passed | Step up | Step down | Stairs up | Stairs down | Ramp up | Ramp down | Bumps |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `sturdy` | 10, 10, 8 % | 12, 11, 11 | 7, 4, 2 | 0, 0, 0 | 0, 0, 0 | 0, 2, 2 | 0, 0, 0 | 8, 10, 6 |
| **`ground`** | **22, 21, 21 %** | 15, 13, 16 | 13, 14, 14 | 2, 2, 2 | 2, 0, 0 | 13, 10, 10 | 9, 7, 10 | 9, 14, 6 |

It gets up 21 of 24 steps of 6 cm, and up 24 of 24 ramps of 2.4° and 9 of 24 of 4.8°. The trials for `sturdy` on nearly level ground come out the same: 61 % and 59 %, where only the bumps differ.

**Stairs still do not work.** These are 0.7 m deep, one for each step (`--tread 0.7`). In a house they are 0.3 m deep. This walker takes steps of 0.7 m, so it would climb two at a time. Even stairs of 1 cm
trip it, so the climb is not all that is wrong. Its feet come down on the edges. Real stairs need a gait with short, slow steps and feet that land where they aim.

**Getting used to a motor matters more here than on level ground.** 90 m of level ground come first, where the help grows for 40 s. Then comes one of 70 trials. So many were passed:

| Controller | with learning | without |
| --- | --- | --- |
| No motor | 18 | |
| PJMC, 0.26 N·m/kg | 13 | 3 |
| Reactive, 15 % | 13 | 3 |
| IMUs only, 15 % | 13 | 2 |
| Energy shaping, 15 % | 10 | 0 |
| Timed push, 20 N·m | 7 | 2 |
| **All** | **56 of 350** | **10 of 350** |

Those who did not learn fell on the hard ground and not before: on 72 s of level ground, 1 of 30 did. **No controller made anybody sturdier.** Even with learning, all are at or below the walks without a motor.
With 70 trials each, the controllers cannot be told apart, except perhaps the timed push.

### Steps and stairs, before the sturdy walker

**It gets over low steps, and falls on stairs.** `looks` is `level` with 19 more numbers, for somebody who looks where to step (`look.rs`). Of 40
run-ups between 4.5 and 5.5 m, so many managed the ground and 2 m more:

| Ground | `level` | `looks` |
| --- | --- | --- |
| Step up, 2, 3, **5**, 7, 10 cm | 28, 11, **0**, 0, 0 | 34, 33, **29**, 11, 1 |
| Step down, **2**, 3, 5, 7, 10 cm | **5**, 0, 3, 0, 0 | **31**, 19, 7, 12, 1 |
| 8 stairs of 2 cm, up, down | 0, 0 | 3, 2 |
| 8 stairs of 5 or 15 cm, up or down | 0 | 0 |
| Uneven, up to 2 cm | 2 | 2 |

The foot gets over the edge. The fall comes a few steps later, because the trunk pitches forward by 20 to 27°. The person sees the ground
perfectly, and nothing shows yet that real people step like that.

## What does not work

- **Bumps and stairs.** `sturdy` and `ground` pass 6 to 14 of 40 trials with bumps, and `ground` 8 of 240 with stairs.
- **Up to a push of 30 N·s and a slope of 3°.** That is what was tried. A real person takes much more.
- **All walkers but `sturdy` walk on a narrow path.** In 16 walks of 30 s with small changes (0.5 to 1° of slope, steps of 2 to 3 cm, another device, a motor),
  `level` stayed up in 6, `tutorial` in 4 and `elastic` in 2. 
- **What did not help on stairs and ramps:** 24 minutes of search with all numbers at once, a gait that was tuned on a steady slope of 6.5° (it only works from its own start), extra
  pull of the vasti and the gluteus in the higher leg, and aiming the feet up to six times as hard.
- **What did not make them sturdier:** the rule of the inverted pendulum for where the feet land (it makes them fall), reflexes that hold the trunk harder (the muscles of
  the hip are too slow for that), and 20 minutes of `harden` for `level`.
- **Two earlier ways did not help either.** Trying each walk with other tendons, slopes and drag in the search did not make
  an elastic walker stay up more often.
  `--balance yes` lets the nerves feel how fast the trunk leans over, which MyoAssist reads about the wrong axis and so never feels. The search
  hardly used it, and 5 of 16 stayed up.
- **If the help stops at once,** `tutorial`, who had got used to energy shaping, fell within 8 s in 4 of 5 walks. `sturdy` does not.
- **A cuff of more than 1000 N·m/rad** is an error, because the light foot would shake in the air.
- It moves in a plane, has no arms and no fatigue.
- The walkers of `python/bench` for other speeds and slopes were found with MuJoCo 3.4, and fall with 3.17. Those in `walkers` were tuned again.

## Licenses

`reflex.rs` and `walker.rs` follow the code of MyoAssist, the model in `models` comes from its packages `myo_sim` and `assist_sim`, and
`walkers/tutorial.txt` is its walker. Those are under the [Apache License 2.0](../LICENSE-APACHE) alone. [`NOTICE.md`](models/walker/NOTICE.md) says who made the model. Everything
else is under that or the [MIT license](../LICENSE-MIT), as you like.
