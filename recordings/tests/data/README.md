# `simulated.csv`

25 s of a **simulated** person who walks with 1.3 m/s, 125 rows per second. `python/bench/record.py` made it with
[MyoAssist](https://github.com/neumovelab/myoassist) at commit `0a6166a` (Apache 2.0) and its tutorial's reflexes, on December 29, 2026.

The IMUs have noise, an offset, a range of 16 g, and sit crooked. `stride` and `since_toe_off` come from when the floor pushes with more
than 20 N. The person hits the floor much harder than people do.
