#!/usr/bin/env python3
"""J1 anti-wobble collar: a second support for the base joint, no reprint.

The turret hangs on a single 6808 bearing, so it can tilt. The turret and the
tower of the base are both 58 mm round and flush with each other. This collar
clamps around the turret and reaches down over the tower, where three 608
bearings roll on it, 35 mm below the main bearing. Two halves, so it goes on
without taking the arm apart.

    pip install build123d
    python collar.py            writes ../stl/j1-collar/*.stl and collar.step

All lengths in mm, z = 0 under the base plate, +y = the side the upper arm
passes on.
"""
from pathlib import Path

from build123d import (Box, Cylinder, Plane, Polygon, Pos, RegularPolygon, Rot, SlotCenterToCenter,
                       export_step, export_stl, extrude)

OUT = Path(__file__).resolve().parents[1] / "stl" / "j1-collar"

# --- the arm, measured from the CAD ---
TOWER_R = 29.0                  # base tower and turret drum, both 58 mm
SEAM_Z = 55.25                  # where the turret starts
TOP_Z = 84.5                    # the round part of the turret ends just above
# --- the collar ---
GRIP_R = TOWER_R + 0.10         # clamps here once the screws are tight
FREE_R = TOWER_R + 0.80         # must not touch the tower
OUTER_R = 32.4
FLANGE_Z, FLANGE_T, FLANGE_R = 28.0, 5.5, 51.0
GAP = 0.6                       # between the halves, so the clamp can close
WINDOW_Z, WINDOW_DEG = 67.0, 33.0   # opening for the upper arm when J2 folds
EAR_X, EAR_R = 14.0, 45.0
# --- 608 bearings on M8x20 bolts ---
BEARING_R, BEARING_W = 11.0, 7.0
SLOT_FROM, SLOT_TO = TOWER_R + BEARING_R - 0.5, TOWER_R + BEARING_R + 1.5
BOLT_D = 8.4
ANGLES = (0, 120, 240)


def tube(r0, r1, z0, z1):
    h = z1 - z0
    return Pos(0, 0, z0 + h / 2) * (Cylinder(r1, h) - Cylinder(r0, h + 1))


def ear(side, z0, z1, screws):
    y0, y1 = OUTER_R - 1.5, EAR_R
    body = Pos(0, side * (y0 + y1) / 2, (z0 + z1) / 2) * Box(EAR_X, y1 - y0, z1 - z0)
    cuts = []
    for z in screws:                                        # M3x16 across the gap, nut trapped on one side
        at = Pos(0, side * 39.5, z)
        cuts.append(at * Rot(0, 90, 0) * Cylinder(1.7, EAR_X + 2))
        cuts.append(at * extrude(Plane.YZ.offset(EAR_X / 2 - 2.6) * RegularPolygon(5.8 / 2, 6, major_radius=False), 3))
    return body, cuts


def build():
    part = (tube(GRIP_R, OUTER_R, SEAM_Z, TOP_Z) + tube(FREE_R, OUTER_R, FLANGE_Z, SEAM_Z)
            + tube(FREE_R, FLANGE_R, FLANGE_Z, FLANGE_Z + FLANGE_T))
    back, c1 = ear(-1, FLANGE_Z, TOP_Z, (40.0, 60.0, 79.0))
    front, c2 = ear(+1, FLANGE_Z, WINDOW_Z - 3.0, (40.0, 58.0))
    part += back + front
    part -= Pos(0, 0, (SEAM_Z + 100) / 2) * Cylinder(GRIP_R, 100 - SEAM_Z)
    part -= Pos(0, 0, SEAM_Z / 2) * Cylinder(FREE_R, SEAM_Z)
    for c in c1 + c2:
        part -= c
    for a in ANGLES:
        slot = SlotCenterToCenter(SLOT_TO - SLOT_FROM, BOLT_D)
        part -= Rot(0, 0, a) * Pos((SLOT_FROM + SLOT_TO) / 2, 0, FLANGE_Z - 1) * extrude(slot, FLANGE_T + 2)
    # the upper arm passes here when J2 goes past 90 degrees
    from math import radians, sin, cos
    w = radians(WINDOW_DEG)
    wedge = Polygon((0, 0), (80 * sin(w), 80 * cos(w)), (-80 * sin(w), 80 * cos(w)), align=None)
    part -= Pos(0, 0, WINDOW_Z) * extrude(wedge, 40)
    # pilot-screw holes into the solid part of the turret, so it cannot creep round
    for a in (-35, 35 - 20, 180 + 35, 180 - 15):
        part -= Rot(0, 0, a) * Pos(OUTER_R - 2, 0, 81.5) * Rot(0, 90, 0) * Cylinder(1.7, 8)
    half = Box(200, 200, 200)
    right = part & (Pos(100 + GAP / 2, 0, 50) * half)
    left = part & (Pos(-100 - GAP / 2, 0, 50) * half)
    spacer = Cylinder(5.75, 1.0) - Cylinder(4.15, 2)
    return left, right, spacer


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    left, right, spacer = build()
    for name, s in (("collar-left", left), ("collar-right", right), ("spacer-6x", spacer)):
        export_stl(s, OUT / f"{name}.stl", tolerance=0.02, angular_tolerance=0.1)
        b = s.bounding_box().size
        print(f"{name:13s} {b.X:.1f} x {b.Y:.1f} x {b.Z:.1f} mm, {s.volume / 1000:.1f} cm3, solids {len(s.solids())}")
    export_step(left + right, OUT / "collar.step")
