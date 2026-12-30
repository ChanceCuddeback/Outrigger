# Where this model comes from

`walker.xml` and `meshes` are under the [Apache License 2.0](../../../LICENSE-APACHE), and not under the MIT license.

- **Bones, muscles and head:** the models of legs, torso and head of [myo_sim](https://github.com/MyoHub/myo_sim) 0.3.0. Their files say:
  Copyright 2020 Vikash Kumar, Vittorio Caggiano, Huawei Wang. Authors: Vikash Kumar, Vittorio Caggiano, Huawei Wang, (Charlie) Li, Cheryl Wang, Calder
  Robbins.
- **The legs go back to** the OpenSim models gait2392 and gait9dof18 by Ajay Seth, after Delp and others (1990), which their files name as CC-BY 3.0. The knee is
  after Yamaguchi and Zajac (1989), muscle strengths by Carmichael Ong, and the adaptation by Chun Kwang Tan and Calder Robbins.
- **The exoskeleton** `Tutorial_L1`: [assist_sim](https://github.com/neumovelab/assist_sim) 1.1.0, by Calder Robbins and others.

**What was changed:** MyoAssist's `compose_env_model` put the parts together into one file. `tools/export.py` then changed the paths of the meshes, and put
`tutorial_` in front of the names of those of the exoskeleton. Shapes and numbers are as they were.

`../../walkers/tutorial.txt` is a walker of [MyoAssist](https://github.com/neumovelab/myoassist)'s tutorial, under the same license, with another name. The others were tuned from it.
