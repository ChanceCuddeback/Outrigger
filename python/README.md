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
```

| Command | What it does | How long |
| --- | --- | --- |
| `python -m bench.compare` | Walks with each controller, and prints a table | 3 minutes |
| `python -m bench.record ../data/simulated` | Records a walk that `cargo run --bin steps` can read | 10 seconds |
| `python -m bench.tune walker.txt` | Lets the person learn to walk with another device's weight | 5 minutes to an hour |

`bench.compare` takes a file of `bench.tune` as well. `bench/ankle.txt` is one for the first device: a guess of 1.5 kg on the right leg, with
friction and a delay of 4 ms.

## What it can and cannot show

- **It shows** whether a controller makes this walker stumble, whether it pushes at the wrong time, and what torque and heat the motor sees.
- **It does not show** how much a person would gain. The muscles follow fixed reflexes and do not learn to use the help.
- The walker is not very human. It hits the floor with 4.6 times its weight, where people reach about 1.2, and bends its knees too far.
- It falls easily if anything about it changes, such as the weight on its legs. `bench.tune` is for that.
- `Device` in `bench/walker.py` has guesses for weight, friction and delay. Replace them once the device exists.

## In your own simulation

```python
import outrigger_python as outrigger

fit = outrigger.Fitting()
# For about 10 s of walking: fit.add(foot, shank), each with 6 numbers in rad/s and m/s²
exo = outrigger.Exo(fit.hinge(), "profile", [10, 0.5, 0.85, 0.95], [25, 10, 20, 500])
torque = exo.step(foot, shank, 0.002)  # N·m that push the toes down
```
