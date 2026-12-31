# outrigger-sim

A simulated person with muscles and reflexes who wears an exoskeleton on each ankle. The physics engine [MuJoCo](https://mujoco.org) computes
bones, joints and the floor. For computers.

The person is the walker of [MyoAssist](https://github.com/neumovelab/myoassist) with 22 muscles, written again in Rust. New are tendons that
stretch, flesh under the cuff, other grounds, and somebody who gets used to the motors while walking.

> **It is a model, and a wobbly one.** It says whether a controller makes this person stumble. It does not say how much a real person gains.

```rust,no_run
use outrigger_sim::{exo::Off, ground::Ground, walker::{Muscles, Numbers, Person, Settings, Walker}};

let person = Person::new(Ground::level(), Muscles::ELASTIC)?;
let mut walker = Walker::new(&person, &Numbers::read("walkers/elastic.txt")?, &Settings::default())?;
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
| `adapt -- walkers/tutorial.txt --device tutorial --exo reactive:0.15 --after 20 --ramp 40 --learn 10 --seconds 120` | Compares getting used to a motor with not doing so |

Each one prints its options if it gets a wrong one.

## Where things are

| File | What |
| --- | --- |
| `world.rs` | The wrapper around MuJoCo |
| `reflex.rs` | The reflexes, after Song and Geyer (2015) |
| `walker.rs` | The person: puts everything together |
| `muscle.rs` | Muscles with tendons that stretch |
| `cuff.rs` | Slack, flesh and drag between the motor and the leg |
| `ground.rs` | Slopes, stairs, single steps, logs and uneven ground |
| `look.rs` | Where to put the feet |
| `sensors.rs`, `exo.rs` | IMUs, insole, encoder and distance sensor, and the controllers of `outrigger` |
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

- **All walkers walk on a narrow path.** In 16 walks of 30 s with small changes (0.5 to 1° of slope, steps of 2 to 3 cm, another device, a motor),
  `level` stayed up in 6, `tutorial` in 4 and `elastic` in 2. This limits everything else in here most.
- **Two ways to make them sturdier did not help.** Trying each walk with other tendons, slopes and drag in the search did not make
  an elastic walker stay up more often.
  `--balance yes` lets the nerves feel how fast the trunk leans over, which MyoAssist reads about the wrong axis and so never feels. The search
  hardly used it, and 5 of 16 stayed up.
- **If the help stops at once,** a person who got used to energy shaping fell within 8 s in 4 of 5 walks.
- **A cuff of more than 1000 N·m/rad** is an error, because the light foot would shake in the air.
- It moves in a plane, has no arms, no fatigue and no delays of the nerves.
- The walkers of `python/bench` for other speeds and slopes were found with MuJoCo 3.4, and fall with 3.17. Those in `walkers` were tuned again.

## Licenses

`reflex.rs` and `walker.rs` follow the code of MyoAssist, the model in `models` comes from its packages `myo_sim` and `assist_sim`, and
`walkers/tutorial.txt` is its walker. Those are under the [Apache License 2.0](../LICENSE-APACHE) alone. [`NOTICE.md`](models/walker/NOTICE.md) says who made the model. Everything
else is under that or the [MIT license](../LICENSE-MIT), as you like.
