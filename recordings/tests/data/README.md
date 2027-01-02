# `simulated.csv`

25 s of a **simulated** person who walks with 1.3 m/s, 125 rows per second. `python/bench/record.py` made it with
[MyoAssist](https://github.com/neumovelab/myoassist) at commit `0a6166a` (Apache 2.0) and its tutorial's reflexes, on December 29, 2026.

The IMUs have noise, an offset, a range of 16 g, and sit crooked. `stride` and `since_toe_off` come from when the floor pushes with more
than 20 N. The person hits the floor much harder than people do.

# `ab06.csv`

30 s of a **real** person: AB06, who walks with 1.2 m/s on a treadmill, 200 rows per second. It is the time from 119 to 149 s of
`treadmill_07_01`, as `tools/prepare.py` converts it. That turns the gyroscope of the shank around, which has the wrong sign in this trial.
Numbers are rounded to 5 digits, and the time starts with 0.

# `ab06_stairs.csv`

The whole trial `stair_2_r_01_02` of the same person, 11.7 s up and down stairs, converted and rounded in the same way.

# Credit for both

From J. Camargo, A. Ramanathan, W. Flanagan, A. Young: *A comprehensive, open-source dataset of lower limb biomechanics in multiple conditions of
stairs, ramps, and level-ground ambulation and transitions*, Journal of Biomechanics 119 (2021) 110320,
[doi:10.17632/fcgm3chfff.2](https://doi.org/10.17632/fcgm3chfff.2), licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
