# outrigger for Python

The controllers of `outrigger` as a Python module, and a bench that puts them on a simulated person in
[MyoAssist](https://github.com/neumovelab/myoassist). Python calls the same Rust code that a chip runs. MyoAssist stays as it is.

## Set it up

You need Rust, Python 3.11, and a copy of MyoAssist next to this repository. Install MyoAssist as its README says, in an environment of its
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
| `python -m bench.compare` | Walks with each controller on both legs, and prints a table | 1 minute |
| `python -m bench.compare --used` | The same for walkers that got used to each controller | 1 minute |
| `python -m bench.record ../data/simulated` | Records walks at three speeds, uphill and downhill, for `steps` and `shape` | 1 minute |
| `MUJOCO_GL=egl python -m bench.film walk.mp4` | A video of two walks next to each other | 4 minutes |
| `python -m bench.tune walker.txt` | Lets the person learn to walk with another device, speed or slope, or with help | 5 to 15 minutes |

Both legs carry the first device: a guess of 1.5 kg on each, with friction in the motor and a delay of 4 ms. The files in `bench/walkers` are
walkers that learned to walk with it.

## What came out so far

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

## Train the energy shaping

`bench/shaping.txt` has the numbers of the [energy shaping](../crates/outrigger/src/shaping.rs), first those for the stance, then those for the
swing. To find new ones, record walks, and then in the main folder:

```sh
cargo run --release --bin shape -- data/simulated python/bench/shaping.txt
```

`bench/insole.txt` has two more lines, for the force terms that need an insole. For those, add `--insole`.

They are only right for this simulated person. For real people, the same command works on the recordings that [`tools`](../tools) converts.

## What it can and cannot show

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
```
