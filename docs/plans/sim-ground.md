# Plan: uneven ground and stairs

**Why.** The exoskeleton has to work where people walk, and `sturdy` only walks on level ground.

**How we judge.** `sturdy --on ground`: steps and stairs up to 15 cm, ramps up to 12°, and bumps up to 3 cm. The rules are those of [the plan for balance](sim-balance.md): search with seeds
below 1000, decide with 1000, report once. Seeds 2000 to 5000 are used up.

## What came out

On December 30, 2026. The tables are in the [README of `sim`](../../sim/README.md#ramps-steps-and-stairs).

1. **Tuning only the look: a little.** 13 % became 21 % (100 trials, before there were ramps), most of it on single steps.
2. **Why it stopped there.** The level gait climbs 2° and not 3°. Stairs of 4 cm that are 0.7 m deep are 3.3° already.
3. **A gait that shifts with the grade: yes, on ramps.** From 1 and 1 of 20 up and down to 5 and 6. It cannot make the level gait worse, because nothing changes there.
4. **Stairs: no.** 8 of 240.
5. **Motors:** who does not get used to them falls on such ground, although only 1 of 30 falls on level ground.

**Next**
- *A gait for stairs of its own:* steps of 0.3 m at about 0.5 m/s, tuned slowly on level ground first, and only then on stairs.
- *Feet that land where they aim.* On stairs of 0.3 m, there are 3 cm to spare.
- *More computing.* Two cores try one walker in a second, and a search with 50 numbers wants about 10,000.
- *Nerves with a delay for each joint,* which is longer for the ankle than for the hip.
