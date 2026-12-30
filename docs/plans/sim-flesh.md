# Plan: flesh under the cuff

**Why.** The exoskeleton pushes on flesh, and its sensors sit on a frame that moves against the leg. Without that, data from the simulation are too clean.

**What came out** is in the [README of `sim`](../../sim/README.md#flesh-under-the-cuff). How it works is in [`cuff.rs`](../../sim/src/cuff.rs).

## What was measured on people

| Source | What we took |
| --- | --- |
| [Indentation of thigh and shank, relaxed and contracted (2022)](https://pubmed.ncbi.nlm.nih.gov/35305512/) | Active flesh is about twice as stiff, at both places |
| Vannah and Childress (1996), *J Rehabil Res Dev* 33(3), 239-252 | Calf, 48 % stiffer with muscle activity. Up to 7 N, less than 10 % hysteresis |
| [Zheng and Mak (1999)](https://core.ac.uk/download/61011631.pdf) | Forearm, 14.0 and 58.8 kPa, and 11 to 26 % thicker |
| [Elastography of the calf (2022)](https://www.frontiersin.org/journals/bioengineering-and-biotechnology/articles/10.3389/fbioe.2022.913423/full) | Stiffness at 0, 40 and 80 % of the highest force: close to a straight line |
| [Langlois and others (2020)](https://cris.vub.be/ws/files/54925842/TMRB2020_Langlois_final.pdf) | Stiffness against the pressure of the strap, on the upper arm. People liked 80 mmHg best |
| [Yandell and others (2017)](https://pmc.ncbi.nlm.nih.gov/articles/PMC5437613) | A soft exosuit put 3.9 J into its interface at the shank with 42 N·m. One person |
| [Stiffness of shank and thigh in motion (2022)](https://pubmed.ncbi.nlm.nih.gov/35158112/) | 1.4 kN/m for the shank, with a spread of 2.0 |
| [Circumference while walking (2023)](https://ieeexplore.ieee.org/document/10341496/) | The calf changes by about 3 mm |
| [Tamez-Duque and others (2015)](https://doi.org/10.3390/s150204550) | 25 and 40 mmHg on the shins of somebody healthy |
| [Silver-Thorn (1999)](https://epublications.marquette.edu/bioengin_fac/347) | 55 to 95 % of the force goes away with time. The opposite of Vannah and Childress |

Of some of them, only the abstract could be read.

**What a correction of the shank's angle needs**

The frame leans by about torque / stiffness, so a controller could take that away again. Tried in a throwaway copy on December 30, 2026, with energy shaping and learning, 6 walks each:

- *It helps, and need not be exact.* Peak of the motor: 17.4 N·m without it, 20.4 with the IMU on the bone, and 19.4 to 21.3 with a stiffness between 270 and 740 N·m/rad. At 180, it was 24.4:
  **too soft is the dangerous side,** because more torque then looks like more lean, which asks for more torque.
- *One number is not enough for everybody.* With 370 N·m/rad, flesh half as stiff and a loose strap got back about half.
- *Foot IMU, frame IMU and encoder cannot measure it.* All three only know the foot against the frame, and none sees the bone. The fast part of the encoder gave 119 to 226 N·m/rad with a wiggle of
  3 N·m, where 198 to 567 were right, because the ankle gives as well.
- **`outrigger::fit` has the same problem.** It compares the IMUs with the encoder. That needs a shank IMU on the leg. On the frame, both read the same and it finds nothing.
- *With a third IMU on the shin, it can be learned while walking.* A line through lean and torque that forgets over about three strides was within 10 % after 10 s, with a loose, snug and tight
  strap. The skin was taken to wobble by 0.5°, which is a guess.

**An IMU on the fabric between cuff and leg,** which is what the device can have. Fabric follows the leg only in part, and the calf tilts it when it swells. Both numbers are
unknown, so this was tried with made-up ones (PJMC, snug strap):

| Fabric follows the leg by | Muscle tilts it by, at full activation | Learned stiffness / true one |
| --- | --- | --- |
| 100, 70, 50, 30 % | 0° | 1.0, 1.4, 2.0, 3.3 |
| 100, 70, 50 % | 2° one way | 0.75, 0.97, 1.2 |
| 100, 70, 50 % | 2° the other way | 1.5, 2.7, 6.1 |

So it mostly finds a cuff that is too stiff. That is the safe side: the correction gets smaller, and not too large. Changing the help from time to time did not tell the muscle from the cuff.

**The distance sensor** (`seeing`) looks from the foot at the floor, so it does not see the cuff either. On level ground, with a snug strap, `seeing` and `rolling` push 18.9 and 19.1 N·m at the ankle, and
lose 4 and 11 % of their push-off work against a rigid cuff. Energy shaping loses 32 %. **So the correction matters for energy shaping, and little for the others.**

**Next**
- *An IMU on the fabric* in the simulation, high in front on the bone and away from the calf, and an estimator of slack and stiffness for each leg in `outrigger`, with limits, and with a stiff guess until it is sure.
- *Measure the real device* with it: relaxed, and standing on the toes.
- *Slip along the leg,* and a strap that gives.
