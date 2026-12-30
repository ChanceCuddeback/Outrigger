# Plan: a sturdier person

**Why.** All walkers walk on a narrow path. That limits steps, elastic tendons and getting used to a motor most.

**How we judge.** `sturdy` gives each walker 80 trials: pushes up to 30 N·s, slopes up to 3°, bumps up to 3 cm, and walks of 40 s. It does so with stiff muscles, and
with an Achilles tendon that stretches by 8, 10 and 12 %. On December 29, 2026, with `--exam 1000`:

| Walker | stiff | 0.08 | 0.10 | 0.12 |
| --- | --- | --- | --- | --- |
| `level` | 41 % | 0 % | 0 % | 0 % |
| `tutorial` | 36 % | 0 % | 0 % | 0 % |
| `elastic` | 0 % | 10 % | 14 % | 6 % |

**Rules**
- One idea for each branch, with a switch that is off at first. With the switch off, every walk stays the same to the last bit.
- Search with seeds below 1000. Decide with `--exam 1000`. Report once with `--exam 2000 --each 8`, and do not change anything after that.
- 80 trials are off by about 5 % by chance (one standard deviation), and 160 by 4 %. Less than 10 % is not a result.
- An idea that does not help is a result, too. Say so, with its numbers.

**Ideas**
1. *Where the feet land.* The walkers move the landing foot by about 6° for each m/s. An inverted pendulum needs about 19° (capture point).
2. *How fast the nerves are.* The reflexes answer only every 20 ms, and feel the floor in steps of 20 ms.
3. *The trunk.* MyoAssist never feels how fast the trunk leans over. With 20 to 27°, it pitches forward before most falls behind a step.
4. *Muscles and tendons.* What makes the elastic walkers frail, and which numbers have to change with the tendon?
