# A simulated person in Rust

Approved on December 29, 2026. What the crate `sim` is for, and what was decided.

## Why

Controllers are tried on a person with muscles and reflexes from MyoAssist, which sits on MyoSuite and MuJoCo. That person walks on level
ground, with tendons that do not stretch, and only gets used to an exoskeleton in a search of its own. We want ground with slopes, stairs and
logs, tendons and flesh that give, and a person who adapts while walking. That is easier in code that we own, and Rust makes a search faster.

## Decisions

- **MuJoCo stays** for bones, joints, contacts and time. We write the wrapper, the reflexes, the muscles, the sensors and the search.
- **Only what we use gets ported.** That is the walker with 22 muscles in a plane, and its reflexes without delays, as `python/bench` uses them.
  Hands, games, other legs and training of neural networks stay in MyoSuite.
- **MuJoCo 3.17.0,** like `trimline-sim`. MyoAssist asks for 3.4. The walkers `fast`, `up` and `down` of `python/bench` fall over on 3.17, in
  Python too, so they have to be tuned again. `tutorial`, `level` and `slow` walk.
- **Python is the reference** for the port: `tools/record.py` runs MyoAssist on 3.17 and records senses, stimulation and states.
- **A crate of its own workspace,** because nothing that runs on a chip may link to MuJoCo.
- **License.** What follows MyoAssist's code (`reflex.rs`, `walker.rs`) and its model stay under the Apache License 2.0 alone.

## Approaches that lost

- *Our own physics.* Skeg has the dynamics of bodies, but no solver for contacts. Much work, and errors would be hard to tell apart.
- *All of MyoSuite.* 144 000 lines, nearly all of it for things that we do not do.

## What comes in which order

1. The walker, compared with Python.
2. Tendons that stretch, then flesh under the cuff.
3. Slopes, stairs and logs, with a person who looks where to step.
4. A person who changes the reflexes from stride to stride when a motor helps.

## What it will not show

The person is a model. It moves in a plane, and how it adapts is our guess of how people do. Nothing in here says how much a real person gains.
