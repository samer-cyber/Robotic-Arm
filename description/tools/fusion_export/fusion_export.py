"""Fusion 360 script: re-export the arm's link meshes for the description.

Run it from Fusion (Scripts and Add-Ins) with the full-arm design active, then:

    python description/tools/build_description.py

It writes each body in its own component frame plus the occurrence
transforms, because a body exported from an occurrence does NOT come out in
assembly coordinates. build_description.py applies them.

Edit PARTS if the assembly's occurrence or body names change.
"""
import json
import os
import re

import adsk.core
import adsk.fusion

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "cad-raw")

# mesh name used by arm.json -> (occurrence names it may have, body to export).
# Each link lists its old CAD name first, then its name after the Fusion
# cleanup ("Base", "Turret", ...). A body of None means the component's only
# body. Fusion reports a linked occurrence as "NEMA17 40mm v3:1" or as
# "NEMA17 40mm:1" depending on version, so names are compared without " vN".
PARTS = {
    "base":        (("Body 1 v3:1", "Base:1"), None),
    "turret":      (("Body 2:1", "Turret:1"), None),
    "upper_arm":   (("Body 3:1", "Upper arm:1"), None),
    "forearm":     (("Body 4:1", "Forearm:1"), None),
    "wrist_pitch": (("Body 5:1", "Wrist pitch:1"), None),
    "wrist_roll":  (("Body 6:1", "Wrist roll:1"), None),
    "tool_mount":  (("Body 7:1", "Tool mount:1"), None),
    "motor_j1":    (("NEMA17 40mm v3:1",), "NEMA17 body"),
    "motor_j2":    (("NEMA17 40mm v3:2",), "NEMA17 body"),
    "motor_j3":    (("NEMA17 40mm v3:3",), "NEMA17 body"),
}


def _plain(occ_name):
    """'NEMA17 40mm v3:1' -> 'nema17 40mm:1' (no version tag, any case)."""
    return re.sub(r" v\d+(?=:\d+$)", "", occ_name).lower()


LOOKUP = {_plain(o): (mesh, body) for mesh, (occs, body) in PARTS.items() for o in occs}


def run(context):
    app = adsk.core.Application.get()
    des = adsk.fusion.Design.cast(app.activeProduct)
    em = des.exportManager
    os.makedirs(OUT, exist_ok=True)
    xforms, done = {"_note": "written by tools/fusion_export.py; translation in mm"}, []
    for occ in des.rootComponent.occurrences:
        hit = LOOKUP.get(_plain(occ.name))
        if not hit:
            continue
        name, want = hit
        bodies = [b for b in occ.bRepBodies if want is None or b.name == want]
        if want is None and len(bodies) != 1:
            raise ValueError("%s has %d bodies; expected exactly one" % (occ.name, len(bodies)))
        for body in bodies:
            opt = em.createSTLExportOptions(body, os.path.join(OUT, name + ".stl"))
            opt.isBinaryFormat = True
            opt.unitType = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
            opt.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementLow
            em.execute(opt)
            a = occ.transform2.asArray()
            for k in (3, 7, 11):
                a[k] *= 10.0                        # cm -> mm
            xforms[name] = {"occurrence": occ.name, "matrix": [round(v, 6) for v in a]}
            done.append(name)
    with open(os.path.join(OUT, "transforms.json"), "w") as f:
        json.dump(xforms, f, indent=2)
    missing = sorted(set(PARTS) - set(done))
    app.userInterface.messageBox("Exported %d meshes to %s%s" % (
        len(done), os.path.abspath(OUT), ("\nMissing: " + ", ".join(missing)) if missing else ""))
