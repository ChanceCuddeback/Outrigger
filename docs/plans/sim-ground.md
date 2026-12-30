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

## A gait for stairs

Also on December 30, 2026. The idea was a gait with steps of 0.3 m at 0.5 m/s, tuned on level ground first (`tune --grow gait --pace`).

1. **These reflexes do not walk that slowly.** `sturdy` walks 1.39 m/s with steps of 0.75 m. Three searches ended at 0.88 to 0.91 m/s and 0.53 to 0.54 m, whether they asked for slow walks, short
   steps or both, and those walkers were frail: 1 to 5 of 10 stayed up if their numbers changed by 1 %. The model that they come from goes down to 0.8 m/s
   ([Song and Geyer, 2015](https://pmc.ncbi.nlm.nih.gov/articles/PMC4560581)).
2. **Shorter steps did not help on stairs.** 6 of 96 low stairs, and 21 of 96 with `ground`.
3. **Stairs up are possible with this kind of reflexes.** That paper climbs stairs of 10 cm that are 40 cm deep, with numbers of their own: the reflexes for swing had to change too, above all how hard the hip
   pulls the leg forward, and the lean of the trunk. It took 16 tries in each of 400 rounds, and often several such searches in a row. It found nothing for stairs down.
4. **The same did not work here in 20 minutes.** 200 rounds with all 81 numbers and those for edges, from a level run-up, got nowhere even with stairs of 1.25 cm.

**Next**
- *Begin on the stairs,* already climbing, as in the paper, and learn the way there from level ground later.
- *Much more computing:* a night on a computer with many cores.
- *Stairs down* need other reflexes for the leg that stands.
- *Nerves with a delay for each joint,* which is longer for the ankle than for the hip.
