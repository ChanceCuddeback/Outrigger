"""How muscles get tired, and recover.

This is the model with three compartments of Frey-Law and others (2012, https://doi.org/10.1016/j.jbiomech.2012.04.018), with the faster recovery at
rest of Looft and others (2018). Each part of a muscle either works, rests, or is tired. Working parts get tired, and tired ones recover slowly.
MyoSuite has the same model in `CumulativeFatigue`. There, a second delay comes before the one that MuJoCo's muscles already have, and a walker with
reflexes does not cope with that even when it is fresh. So here, the part that works is the activity that MuJoCo has worked out.

A tired muscle still does all that it gets asked for, until nothing in it rests any more. So fatigue only takes away the highest activity. Real ones
also get slower and shake, which is not simulated.
"""

import numpy as np

# How much of the working part gets tired each second, and how much of the tired part recovers. Table 1 of Frey-Law and others. They were measured
# while people held still against a load, and not while they walked. There are none for the hip, so it has those for all joints together.
ANKLE, KNEE, HIP = (0.00589, 0.00058), (0.01500, 0.00149), (0.00970, 0.00091)
JOINTS = {
    **dict.fromkeys(("soleus", "gastroc", "tibant", "edl", "fdl"), ANKLE),
    **dict.fromkeys(("vasti", "rectfem", "bifemsh"), KNEE),
    **dict.fromkeys(("glutmax", "iliopsoas", "hamstrings"), HIP),
}
# At rest, muscles recover this many times faster. The same as in MyoSuite.
RESTS = 15.0
# It rests if it is asked for less than this, or for this much less than what it still does. MyoAssist never asks for less than 0.01.
IDLE, LESS = 0.02, 0.01


class Fatigue:
    """The tired share of some muscles, from 0 to 1."""

    def __init__(self, names, tired=0.0):
        """`names` are like `soleus_r`. `tired` is the share at the beginning, one for all or one for each."""
        self.tires, self.recovers = np.array([JOINTS[name.rsplit("_", 1)[0]] for name in names]).T
        self.tired = np.broadcast_to(np.asarray(tired, float), len(names)).copy()
        if not np.all((self.tired >= 0) & (self.tired <= 1)):
            raise ValueError("the tired share goes from 0 to 1")

    def allow(self, asked):
        """What is left of the activity that the nerves ask for."""
        return np.minimum(asked, 1 - self.tired)

    def work(self, asked, active, seconds):
        """`active` is what the muscles did for that time, and `asked` what they should have done, both from 0 to 1."""
        rests = (asked < IDLE) | (active > asked + LESS)
        recovers = self.recovers * np.where(rests, RESTS, 1.0)
        self.tired = np.clip(self.tired + (self.tires * active - recovers * self.tired) * seconds, 0, 1)
