"""A simulated controller with MuJoCo physics behind it.

It speaks the firmware protocol (it is armlink.fake.FakeSerial underneath), so
control.py, the twin, the Quest pages and anything else built on armlink drive
it exactly as they drive the real arm:

    simulation/.venv/Scripts/python software/control.py --simulate mujoco

The firmware's own motion ramps are the commands: each joint's actuator
follows where the firmware thinks that joint is, and MuJoCo adds what the
firmware cannot see: gravity, inertia, the cubes on the table, the cameras.

Like the real arm today, `state` reports where the step counters are (the
command), not where the joint really is, because there are no output encoders
yet. The viewer window shows where the arm really is. With motors off, the
simulated arm simply holds still; a real unpowered arm can sag.
"""
from __future__ import annotations

import math
import sys
import threading
import time
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "software"))
sys.path.insert(0, str(HERE))
from armlink.fake import FakeSerial  # noqa: E402
from armlink.kinematics import ArmModel  # noqa: E402
from build_mjcf import FINGER_CLOSED, FINGER_OPEN  # noqa: E402

MODEL = HERE / "arm.xml"


def _ramp_pos(x) -> float:
    """Where the firmware thinks a joint is, computed without touching it
    (FakeSerial's own update() mutates state and runs on the request threads)."""
    if x.dur <= 0:
        return x.pos
    frac = min(1.0, (time.time() - x.t0) / x.dur)
    return x.start_pos + (x.target - x.start_pos) * frac


class MujocoSerial(FakeSerial):
    def __init__(self, viewer: bool = True, realtime: bool = True):
        super().__init__()
        self.km = ArmModel()
        self.m = mujoco.MjModel.from_xml_path(str(MODEL))
        self.d = mujoco.MjData(self.m)
        mujoco.mj_resetDataKeyframe(self.m, self.d, self.m.key("zero").id)
        self._set_ctrl()
        self.d.qpos[:6] = self.d.ctrl[:6]           # start exactly where the counters say
        mujoco.mj_forward(self.m, self.d)
        self.realtime = realtime
        self.viewer = None
        if viewer:
            from mujoco import viewer as mj_viewer  # only when a window is wanted
            self.viewer = mj_viewer.launch_passive(self.m, self.d)
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="mujoco", daemon=True)
        self._thread.start()

    # -- physics ----------------------------------------------------------------
    def _set_ctrl(self) -> None:
        fw = [_ramp_pos(x) for x in self.j[:6]]
        q = np.radians(self.km.to_model(fw))
        self.d.ctrl[:6] = q
        wind = min(100.0, max(0.0, _ramp_pos(self.j[-1]))) / 100.0
        self.d.ctrl[6] = FINGER_OPEN - (FINGER_OPEN - FINGER_CLOSED) * wind

    def _loop(self) -> None:
        dt = self.m.opt.timestep
        t0, steps = time.perf_counter(), 0
        while self._running:
            due = int((time.perf_counter() - t0) / dt) if self.realtime else steps + 20
            n = min(due - steps, 50)               # never more than 50 ms behind
            if n > 0:
                lock = self.viewer.lock() if self.viewer else _NoLock()
                with lock:
                    for _ in range(n):
                        self._set_ctrl()
                        mujoco.mj_step(self.m, self.d)
                steps += n
                if due - steps > 0:                # fell behind: drop, do not catch up
                    t0 += (due - steps) * dt
                    steps = due
            if self.viewer:
                if not self.viewer.is_running():
                    self.viewer = None
                else:
                    self.viewer.sync()
            time.sleep(0.002)

    def physical_angles(self) -> dict:
        """Model degrees MuJoCo says each joint is at (what encoders would read)."""
        return {n: round(math.degrees(self.d.joint(n).qpos[0]), 3) for n in self.km.names}

    def close(self):
        self._running = False
        if self.viewer:
            self.viewer.close()


class _NoLock:
    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False
