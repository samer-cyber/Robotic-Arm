"""Open the simulated arm in MuJoCo's viewer and play with it.

    simulation/.venv/Scripts/python simulation/view.py

Starts in the Ready pose. In the viewer: the right-hand panel's *Control*
section has a slider per joint (J1-J6) and one for the gripper; *Keyframe*
jumps back to `zero` or `ready`. Double-click a part to select it, then
Ctrl + right-drag to push it. Space pauses.

To drive the sim from the control panel, the twin or the Quest pages instead:

    simulation/.venv/Scripts/python software/control.py --simulate mujoco
"""
from pathlib import Path

import mujoco
import mujoco.viewer

m = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("arm.xml")))
d = mujoco.MjData(m)
mujoco.mj_resetDataKeyframe(m, d, m.key("ready").id)
mujoco.viewer.launch(m, d)
