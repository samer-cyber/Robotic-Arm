# v1 release checklist

v1 is the arm as built: NEMA 17 steppers through printed cycloidal gearboxes on
J1-J3, hobby servos on the wrist. It is done when someone else could print,
wire and run it from this repo alone.

## 1. Clean up the CAD (in Fusion)

Work in `Full arm (no PCB)` (v28 on 3 Dec 2026). Save a version first
(**File > Save**, description "before v1 clean-up"), so any step can be undone
from the version history.

1. **Rename the gearbox designs.** Data Panel > project *Robotic Arm* > folder
   *Gearboxs* (rename it to *Gearboxes* while you are there). Right-click each
   design > **Rename**. The arm keeps its links to them:

   | Now | Rename to |
   |---|---|
   | 15:1 Gearbox | J1 gearbox 16-1 (1 bearing) |
   | 20:1 Gearbox | J2 gearbox 21-1 (2 bearings) |
   | 15:1 Gearbox (2 bearings) | J3 gearbox 16-1 (2 bearings) |

2. **Pull in the latest gearbox versions.** The arm still shows J2 at v8 (latest
   v9) and J3 at v3 (latest v4), so it does not show the discs you just
   printed. Right-click each out-of-date gearbox in the Browser > **Get Latest**
   (or use the out-of-date notice at the top). Then check that the arm looks
   the same and the timeline has no new red items.

3. **Rename the link components.** In the Browser, rename each occurrence;
   the component takes the same name. Give its one body the same name too.

   | Now | Rename to |
   |---|---|
   | Body 1 v3 | Base |
   | Body 2 | Turret |
   | Body 3 | Upper arm |
   | Body 4 | Forearm |
   | Body 5 | Wrist pitch |
   | Body 6 | Wrist roll |
   | Body 7 | Tool mount |

   `description/tools/fusion_export` already accepts both the old and the new
   names.

4. **Raise the wrist by 10 mm.** `Body 5` is drawn on the middle of the J4 servo,
   but it turns on the servo's shaft, 10 mm further out. In the Browser,
   Ctrl-click *Body 5*, *Body 6* and *Body 7* > press **M** (Move/Copy) > *Move
   Type* **Translate** > **Z Distance 10 mm** > **OK**, then **Capture
   Position** if Fusion asks. Check with Inspect > Measure: the J4 horn pocket
   should be at z = 388.65 and the J6 one at z = 498.65. The robot model already
   assumes this and stays right either way.

5. **Optional: fix the five timeline warnings.** `Sketch1`, `Sketch46` and
   `Sketch47` lost their sketch planes: right-click > **Redefine Sketch
   Plane** and pick the face again. `CopyPasteBodies15` and `16` lost their
   source body and now keep their shape from the cache. If the parts look
   right, leave them for v1: they only matter if you edit what comes before
   them in the timeline.

6. **Re-add the generator script.** It moved to
   `hardware/mechanical/gearbox-generator/CycloidalJoint`. **Utilities >
   Add-Ins > Scripts and Add-Ins**, **+** next to *My Scripts*, pick the new
   folder, and remove the old entry.

7. **Save** with the description "v1 release candidate", and say so.

## 2. Export (from that saved version)

- [ ] STEP of the whole arm: `hardware/mechanical/step/robotic-arm-v1.step`.
- [x] STL per printed part. The links match v29 and the discs match
      `as-built.json` (22 December 2026).
- [ ] `description/`: meshes and URDF regenerated from the same version
      (`fusion_export`, then `build_description.py`), so the twin and the
      simulation match v1.

## 3. Write it down

- [x] Bill of materials, fits and print orientation: [build-guide.md](build-guide.md).
- [ ] Slicer settings per part, next time they are printed.
- [x] Assembly guide, one section per joint. **Photos are still missing.**
- [ ] A short clip for the README: a compressed VR-teleop clip from
      `media/raw/`.

## 4. Release

- [ ] All checks in [testing.md](testing.md) pass.
- [ ] Commit, tag `v1.0`, and a GitHub release with the STEP file and a zip of
      the STLs attached.
