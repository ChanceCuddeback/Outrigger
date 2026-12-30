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

**Next**
- *Measure the real device.* `outrigger::fit` already turns the frame slowly and gives slack and stiffness. Once relaxed and once standing on the toes, that gives `soft` and `firmer` for one
  person, and no guess is left there.
- *Tell the controllers.* The frame leans by about torque / stiffness. A controller that adds that to the angle of its shank should get back most of what energy shaping loses.
- *Slip along the leg,* and a strap that gives.
