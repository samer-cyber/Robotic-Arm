"""Check the MuJoCo model against the arm's own kinematics, and that it holds.

    simulation/.venv/Scripts/python simulation/check.py            # checks, exit 1 on failure
    simulation/.venv/Scripts/python simulation/check.py --render   # + camera images in simulation/outputs/

1. Tool point: for random joint angles, MuJoCo's tcp site and
   software/armlink/kinematics.py (what the IK, twin and teleop use) must
   agree. Both read description/arm.json, so any gap is a bug.
2. Holding: from the Ready pose under gravity, every joint stays near its
   command and nothing blows up.
"""
from __future__ import annotations

import math
import struct
import sys
import zlib
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "software"))
from armlink.kinematics import ArmModel  # noqa: E402

MODEL = HERE / "arm.xml"


def load():
    m = mujoco.MjModel.from_xml_path(str(MODEL))
    return m, mujoco.MjData(m)


def check_tool_point(n: int = 300, tol_mm: float = 0.5) -> bool:
    m, d = load()
    km = ArmModel()
    rng = np.random.default_rng(0)
    worst = 0.0
    for _ in range(n):
        q = rng.uniform(km.lo, km.hi)                       # model degrees
        for name, v in zip(km.names, q):
            d.joint(name).qpos[0] = math.radians(v)
        mujoco.mj_kinematics(m, d)
        err = float(np.linalg.norm(d.site("tcp").xpos * 1000.0 - km.fk(q).tcp_pos))
        worst = max(worst, err)
    ok = worst <= tol_mm
    print(f"{'PASS' if ok else 'FAIL'}  tool point vs armlink FK: worst {worst:.4f} mm over {n} poses (limit {tol_mm} mm)")
    return ok


def check_holding(seconds: float = 2.0, tol_deg: float = 1.0) -> bool:
    m, d = load()
    mujoco.mj_resetDataKeyframe(m, d, m.key("ready").id)
    mujoco.mj_forward(m, d)
    tcp0 = d.site("tcp").xpos.copy()
    names = [f"J{i}" for i in range(1, 7)]
    for _ in range(int(seconds / m.opt.timestep)):
        mujoco.mj_step(m, d)
    if not np.all(np.isfinite(d.qpos)):
        print("FAIL  holding: simulation went unstable")
        return False
    sag = {n: math.degrees(d.joint(n).qpos[0] - d.actuator(n).ctrl[0]) for n in names}
    worst = max(abs(v) for v in sag.values())
    drop = (tcp0 - d.site("tcp").xpos) * 1000.0
    ok = worst <= tol_deg
    print(f"{'PASS' if ok else 'FAIL'}  holding Ready for {seconds:g} s: worst joint error {worst:.3f} deg "
          f"({', '.join(f'{k} {v:+.3f}' for k, v in sag.items())}); tool point moved {np.linalg.norm(drop):.2f} mm")
    return ok


def write_png(path: Path, rgb: np.ndarray) -> None:
    h, w, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[y].tobytes() for y in range(h))
    def chunk(t, data):
        return struct.pack(">I", len(data)) + t + data + struct.pack(">I", zlib.crc32(t + data) & 0xFFFFFFFF)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
    png += chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b"")
    path.write_bytes(png)


def pose_over(target_mm, km: ArmModel) -> list:
    """Model angles that put the tool point at target_mm, pointing straight down."""
    down = np.diag([-1.0, 1.0, -1.0])                    # tool z (up at zero pose) -> -z
    sol = km.ik(target_mm, down)
    if not sol:
        raise RuntimeError(f"no IK solution for {target_mm}: {sol.reason}")
    return sol.q


def render() -> None:
    """Camera images of two poses: Ready, and the tool 6 cm over the green cube."""
    m, d = load()
    km = ArmModel()
    out = HERE / "outputs"
    out.mkdir(exist_ok=True)
    cube = d.body("cube_green")
    mujoco.mj_resetDataKeyframe(m, d, m.key("ready").id)
    mujoco.mj_forward(m, d)
    over = pose_over(cube.xpos * 1000.0 + [0.0, 0.0, 60.0], km)
    poses = {"ready": None, "over-cube": over}
    with mujoco.Renderer(m, 600, 800) as r:
        for name, q in poses.items():
            mujoco.mj_resetDataKeyframe(m, d, m.key("ready").id)
            if q is not None:
                for j, v in zip(km.names, q):
                    d.joint(j).qpos[0] = math.radians(v)
            mujoco.mj_forward(m, d)
            for cam in ("scene", "overhead", "wrist"):
                r.update_scene(d, camera=cam)
                p = out / f"{name}-{cam}.png"
                write_png(p, r.render())
                print("wrote", p.relative_to(ROOT))


if __name__ == "__main__":
    ok = check_tool_point() & check_holding()
    if "--render" in sys.argv:
        render()
    raise SystemExit(0 if ok else 1)
