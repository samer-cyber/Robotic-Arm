"""Pick up the green cube in the simulation, through armlink, the way a
program would drive the real arm.

    simulation/.venv/Scripts/python simulation/demo_pick.py              # with the viewer
    simulation/.venv/Scripts/python simulation/demo_pick.py --headless   # exit 1 if the cube is not lifted

Every command below goes through the firmware protocol (armlink -> the
simulated controller), so this is also the test that the MuJoCo backend
behaves like the arm. Grasping uses the placeholder gripper, not the real hand.
"""
from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "software"))
sys.path.insert(0, str(HERE))
from armlink.arm import Arm  # noqa: E402
from armlink.kinematics import ArmModel  # noqa: E402
from armlink.link import ArmLink  # noqa: E402
from mujoco_serial import MujocoSerial  # noqa: E402

DOWN = np.diag([-1.0, 1.0, -1.0])       # tool pointing straight down


def main() -> int:
    headless = "--headless" in sys.argv
    sim = MujocoSerial(viewer=not headless)
    arm = Arm(ArmLink("sim", transport=sim))
    km = ArmModel()
    cube = sim.d.body("cube_green")
    c = cube.xpos * 1000.0                                  # mm
    z0 = cube.xpos[2]

    def go(target_mm, seed=None, feed=0.6):
        sol = km.ik(target_mm, DOWN, seed=seed, tol_mm=1.5, tol_deg=3.0)   # a slight tilt is fine
        if not sol:
            raise SystemExit(f"no IK solution for {np.round(target_mm)}: {sol.reason}")
        fw = km.to_firmware(sol.q)
        arm.goto([fw[n] for n in km.names], feed=feed)
        arm.wait_idle(timeout=30)
        time.sleep(0.3)                                     # let the physics settle
        return sol.q

    arm.enable(True)
    arm.grip_open()
    q = go(c + [0, 0, 60])                                  # above the cube
    q = go(c + [0, 0, 5], seed=q, feed=0.3)                 # fingers around it
    arm.grip_close()
    time.sleep(1.6)
    go(c + [0, 0, 90], seed=q, feed=0.3)                    # lift
    lifted = (cube.xpos[2] - z0) * 1000.0
    cmd = km.to_model([arm.state().by_name()[n] for n in km.names])
    sag = "  ".join(f"{n} {sim.physical_angles()[n] - v:+.2f}" for n, v in zip(km.names, cmd))
    print(f"cube lifted {lifted:.0f} mm; real minus commanded angle (deg): {sag}")
    ok = lifted > 50
    print("PASS" if ok else "FAIL", "pick and lift")
    if not headless:
        print("close the viewer window to quit")
        while sim.viewer is not None:
            time.sleep(0.2)
    arm.close()
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
