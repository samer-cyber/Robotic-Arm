#!/usr/bin/env python3
"""Cycloidal discs as STL, straight from the maths: no Fusion needed.

The profile clearance is the one fit you cannot change in Fusion without
re-running the generator, and it is the one that depends most on the printer.
So the discs can be made here instead:

    python discs.py                          write every disc to ../stl/
    python discs.py J3                       only J3's two discs
    python discs.py J3 --clearance 0.05 --out test/      a trial set
    python discs.py --check                  do the STLs match ../as-built.json?
                                             (exit 1 if not)

Clearances come from ../as-built.json: the numbers that fitted on the printer
the arm was built with. Clearance is the gap between disc and rollers in the
model. Negative means the disc is drawn slightly larger than the ideal profile
to make up for what the printer takes off; it is not an interference you should
expect to feel.

Needs numpy only.
"""
from __future__ import annotations

import argparse
import json
import math
import struct
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "CycloidalJoint"))
from cyclo_core import Spec, disc_profile, plan  # noqa: E402

AS_BUILT = HERE.parent / "as-built.json"
STL_DIR = HERE.parent / "stl"
SEGMENTS = 96               # per hole
PTS_PER_LOBE = 40           # outline: chord error under 0.005 mm
FILLET_STEPS = 6


# ---------------------------------------------------------------- triangles --
def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def triangulate(outer: np.ndarray, holes: list) -> np.ndarray:
    """Triangles (index triples) of a polygon with holes, by ear clipping.
    Indices refer to np.concatenate([outer, *holes]). `outer` runs
    counter-clockwise and the holes clockwise."""
    pts = np.concatenate([outer, *holes])
    poly = list(range(len(outer)))
    start = len(outer)
    rings = []
    for h in holes:
        rings.append(list(range(start, start + len(h))))
        start += len(h)

    # Cut a zero-width bridge to each hole, right-most hole first.
    for ring in sorted(rings, key=lambda r: -pts[r][:, 0].max()):
        k = max(range(len(ring)), key=lambda i: pts[ring[i]][0])
        m = pts[ring[k]]
        best, at = math.inf, None                       # nearest edge to the right of m
        for i, a in enumerate(poly):
            p, q = pts[a], pts[poly[(i + 1) % len(poly)]]
            if (p[1] <= m[1] < q[1]) or (q[1] <= m[1] < p[1]):
                x = p[0] + (m[1] - p[1]) * (q[0] - p[0]) / (q[1] - p[1])
                if m[0] <= x < best:
                    best, at = x, i if p[0] > q[0] else (i + 1) % len(poly)
        hit = np.array([best, m[1]])
        v = pts[poly[at]]
        # any vertex inside the triangle (m, hit, v) would block the bridge
        tri = [m, hit, v] if _cross(m, hit, v) > 0 else [m, v, hit]
        score = (abs(v[1] - m[1]) / max(v[0] - m[0], 1e-9), 0.0)
        for i, a in enumerate(poly):
            p = pts[a]
            if i != at and p[0] >= m[0] and all(_cross(tri[j], tri[(j + 1) % 3], p) >= -1e-12 for j in range(3)):
                s = (abs(p[1] - m[1]) / max(p[0] - m[0], 1e-9), p[0] - m[0])
                if s < score:
                    score, at = s, i
        poly = poly[:at + 1] + ring[k:] + ring[:k + 1] + poly[at:]

    tris = []
    while len(poly) > 3:
        P = pts[poly]
        prev, nxt = np.roll(P, 1, axis=0), np.roll(P, -1, axis=0)
        turn = (P[:, 0] - prev[:, 0]) * (nxt[:, 1] - prev[:, 1]) - (P[:, 1] - prev[:, 1]) * (nxt[:, 0] - prev[:, 0])
        reflex = P[turn <= 1e-12]
        # clip the ear with the shortest closing edge: keeps the triangles fat
        for i in np.argsort(((nxt - prev) ** 2).sum(1)):
            if turn[i] <= 1e-12:
                continue
            a, b, c = prev[i], P[i], nxt[i]
            inside = np.ones(len(reflex), bool)
            for u, w in ((a, b), (b, c), (c, a)):
                inside &= (w[0] - u[0]) * (reflex[:, 1] - u[1]) - (w[1] - u[1]) * (reflex[:, 0] - u[0]) > 1e-12
            if not inside.any():
                tris.append((poly[i - 1], poly[i], poly[(i + 1) % len(poly)]))
                poly.pop(i)
                break
        else:
            raise RuntimeError("outline crosses itself: check the clearance")
    tris.append(tuple(poly))
    return np.array(tris)


def _circle(x, y, r, n=SEGMENTS):
    t = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.c_[x + r * np.cos(t), y + r * np.sin(t)]


def _wall(lower, z0, upper, z1, outward=True):
    """Quads between two rings with matching points."""
    a = np.c_[lower, np.full(len(lower), z0)]
    b = np.c_[upper, np.full(len(upper), z1)]
    a2, b2 = np.roll(a, -1, axis=0), np.roll(b, -1, axis=0)
    t = np.concatenate([np.stack([a, a2, b2], 1), np.stack([a, b2, b], 1)])
    return t if outward else t[:, ::-1]


# --------------------------------------------------------------------- disc --
def disc(joint: dict, fits: dict, which: str, clearance: float | None = None) -> np.ndarray:
    """Triangles (n, 3, 3) of one disc, where it sits in the assembled gearbox."""
    c0 = joint["profile_clearance"] if clearance is None else clearance
    phase = 0.0 if which == "a" else math.pi

    def outline(offset):
        # Offsetting the cycloid inwards is the same as adding clearance, so
        # the rounded rim is a stack of slightly smaller outlines.
        p = plan(Spec(rollers=joint["rollers"], clearance=c0 + offset, pts_per_lobe=PTS_PER_LOBE))
        o = np.array(disc_profile(p, phase)[:-1])
        area = np.sum(o[:, 0] * np.roll(o[:, 1], -1) - np.roll(o[:, 0], -1) * o[:, 1])
        return (o if area > 0 else o[::-1]), p

    _, p = outline(0.0)
    width, cx = p.cam[2], p.E * math.cos(phase)
    z0 = joint["z"][which]
    z1 = z0 + width

    rf = joint["rim_fillet"]
    steps = [(rf * (1 - math.cos(a)), rf * (1 - math.sin(a)))           # (height, inset)
             for a in np.linspace(0, math.pi / 2, FILLET_STEPS + 1)]
    levels = [(z0 + h, d) for h, d in steps] + [(z1 - h, d) for h, d in reversed(steps)]
    rings = [(z, outline(d)[0]) for z, d in levels]
    out = [_wall(a, za, b, zb) for (za, a), (zb, b) in zip(rings, rings[1:])]

    # bore and output holes
    e2 = 2.0 * p.E
    tol = joint.get("out_hole", fits["out_hole"])
    r_bore = (p.cam[1] + fits["disc_bore"]) / 2.0
    r_hole = (joint["screw_shank"] + e2 + tol) / 2.0
    pocket = joint.get("head_pocket") if which == "a" else None
    screw_r = joint.get("screw_circle", 16.43 if joint["rollers"] == 16 else 16.915 if pocket else p.screw_r)
    centres = [(cx + screw_r * math.cos(k * math.pi / 3), screw_r * math.sin(k * math.pi / 3)) for k in range(6)]

    bottom, top = [_circle(cx, 0, r_bore)], [_circle(cx, 0, r_bore)]
    out.append(_wall(bottom[0], z0, top[0], z1, outward=False))
    for x, y in centres:
        hole = _circle(x, y, r_hole)
        if pocket:
            head = _circle(x, y, (pocket["screw_head"] + e2 + tol) / 2.0)
            zp = z0 + pocket["depth"]
            out += [_wall(head, z0, head, zp, outward=False),
                    _wall(head, zp, hole, zp, outward=False),           # the ledge the head sits under
                    _wall(hole, zp, hole, z1, outward=False)]
            bottom.append(head)
        else:
            out.append(_wall(hole, z0, hole, z1, outward=False))
            bottom.append(hole)
        top.append(hole)

    for ring, holes, z, up in ((rings[0][1], bottom, z0, False), (rings[-1][1], top, z1, True)):
        cw = [h[::-1] for h in holes]
        idx = triangulate(ring, cw)
        flat = np.concatenate([ring, *cw])[idx]
        t = np.concatenate([flat, np.full((*flat.shape[:2], 1), z)], axis=2)
        out.append(t if up else t[:, ::-1])
    return np.concatenate(out)


# ---------------------------------------------------------------------- STL --
def write_stl(path: Path, tris: np.ndarray) -> None:
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    rec = np.zeros(len(tris), np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    rec["n"], rec["v"] = np.divide(n, ln, out=np.zeros_like(n), where=ln > 0), tris
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(b"cycloidal disc, mm (discs.py)".ljust(80) + struct.pack("<I", len(tris)) + rec.tobytes())


def read_stl(path: Path) -> np.ndarray:
    data = path.read_bytes()
    n = struct.unpack("<I", data[80:84])[0]
    rec = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    return np.frombuffer(data, rec, count=n, offset=84)["v"].astype(float)


def measure(tris: np.ndarray, joint: dict) -> dict:
    """What an STL was really cut with: slice it at 3/4 height and measure."""
    lo, hi = tris[:, :, 2].min(), tris[:, :, 2].max()
    h = lo + 0.75 * (hi - lo) + 1e-4
    seg = []
    for t in tris[(tris[:, :, 2].min(1) < h) & (tris[:, :, 2].max(1) > h)]:
        ends = []
        for i in range(3):
            a, b = t[i], t[(i + 1) % 3]
            if (a[2] - h) * (b[2] - h) < 0:
                ends.append((a + (h - a[2]) / (b[2] - a[2]) * (b - a))[:2])
        seg.append(ends)
    pts = np.array(seg).reshape(-1, 2)
    p = plan(Spec(rollers=joint["rollers"], clearance=0.0))
    cx = p.E if abs(pts[:, 0].max() + pts[:, 0].min() - 2 * p.E) < abs(pts[:, 0].max() + pts[:, 0].min() + 2 * p.E) else -p.E
    r = np.hypot(pts[:, 0] - cx, pts[:, 1])
    rim, bore = r[r > 19.9 + p.E], r[r < 11.5]
    hole = pts[(np.abs(np.arctan2(pts[:, 1], pts[:, 0] - cx)) < 0.3) & (r > 12.5) & (r < 20.8)] - [cx, 0]
    return {"profile_clearance": round((p.R - p.rp + p.E) - rim.max(), 3),
            "bore": round(2 * bore.max(), 2),
            "out_hole": round(hole[:, 0].max() - hole[:, 0].min(), 2)}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("joints", nargs="*", help="J1 J2 J3 (default: all)")
    ap.add_argument("--clearance", type=float, help="try this profile clearance instead of the recorded one")
    ap.add_argument("--out", type=Path, help="write here instead of ../stl/")
    ap.add_argument("--check", action="store_true", help="measure the STLs on disk against as-built.json")
    a = ap.parse_args()
    spec = json.loads(AS_BUILT.read_text())
    bad = 0
    for name in a.joints or spec["discs"]:
        joint, fits = spec["discs"][name.upper()], spec["fits"]
        for which in "ab":
            path = (a.out or STL_DIR) / f"gearbox-{name.lower()}" / f"disc-{which}.stl"
            if not a.check:
                t = disc(joint, fits, which, a.clearance)
                write_stl(path, t)
                print(f"wrote {path}  ({len(t)} triangles)")
                continue
            got = measure(read_stl(path), joint)
            e2 = 2 * plan(Spec(rollers=joint["rollers"])).E
            want = {"profile_clearance": joint["profile_clearance"], "bore": 22.0 + fits["disc_bore"],
                    "out_hole": joint["screw_shank"] + e2 + joint.get("out_hole", fits["out_hole"])}
            wrong = [k for k in want if abs(got[k] - want[k]) > 0.015]
            bad += bool(wrong)
            print(f"{'FAIL' if wrong else 'PASS'}  {name} disc-{which}: clearance {got['profile_clearance']:+.2f}, "
                  f"bore {got['bore']:.2f}, output holes {got['out_hole']:.2f}"
                  + "".join(f"  <- {k} should be {want[k]:.2f}" for k in wrong))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
