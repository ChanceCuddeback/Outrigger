"""Writes the walker of MyoAssist as one file with its meshes next to it, so that nothing of Python is needed to simulate it.

    MYOASSIST=../../myoassist python tools/export.py models/walker

Its bones and muscles come from myo_sim and its exoskeleton from assist_sim. Both are under the Apache License 2.0.
"""

import os
import pathlib
import re
import shutil
import sys

sys.path.insert(0, str(pathlib.Path(os.environ["MYOASSIST"]).resolve()))
from myoassist_utils.compose import compose_env_model

out = pathlib.Path(sys.argv[1])
(out / "meshes").mkdir(parents=True, exist_ok=True)
text = compose_env_model("myolegs22", "Tutorial_L1", terrain=None, planar_root=True)


def local(found):
    path = pathlib.Path(found[1])
    # The files of the tutorial's exoskeleton have names that could mean anything.
    name = path.name if "myo_sim" in found[1] else f"tutorial_{path.name}"
    shutil.copyfile(path, out / "meshes" / name)
    return f'file="{name}"'


text = re.sub(r'file="([^"]+)"', local, text)
text = text.replace('<compiler angle="radian" />', '<compiler angle="radian" meshdir="meshes" />', 1)
NOTICE = "<!-- From myo_sim (Copyright 2020 Vikash Kumar, Vittorio Caggiano, Huawei Wang) and assist_sim, Apache License 2.0. Composed and changed, see NOTICE.md. -->\n"
(out / "walker.xml").write_text(NOTICE + text, encoding="utf8")
