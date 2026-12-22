#!/usr/bin/env python3
"""Read a teleop recording and say where it goes wrong.

    python tools/teleop_report.py                      # newest file in software/logs/
    python tools/teleop_report.py logs/teleop-....jsonl
    python tools/teleop_report.py --timeline           # plus 1 line per second per stroke

control.py writes the recordings (one per run, unless --no-record). A stroke
is one clutch hold: from the pinch that anchors to the release.

What it can tell you
  * whether the hand data is sane: rate, jitter, gaps, pinch chatter
  * whether the mapping is: which way "forward" was, hand moved vs tool moved
  * whether the IK kept up: statuses, reach misses, per-sample steps
  * how far the step counters lag behind what was commanded

What it cannot: whether the PHYSICAL arm went where its step counters say.
No encoders. Wrong joint signs in description/arm.json, skipped steps and a
slipping coupling all look perfect in here; check those with your eyes
against the twin (docs/calibration.md step 2).
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

HOST = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HOST))
from armlink.kinematics import ArmModel      # noqa: E402

STEPPERS = ("J1", "J2", "J3")


def load(path: Path) -> list[dict]:
    recs = []
    for n, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        line = line.strip()
        if not line:
            continue
        try:
            recs.append(json.loads(line))
        except json.JSONDecodeError:
            print(f"  (line {n} unreadable, skipped)")
    return recs


def strokes(recs: list[dict]) -> list[list[dict]]:
    """Split into clutch holds. Each stroke keeps its samples and the arm
    state reads that happened during it."""
    out, cur = [], None
    for r in recs:
        if r.get("kind") == "sample" and r.get("engage"):
            cur = [r]
            out.append(cur)
        elif cur is not None:
            cur.append(r)
            if r.get("kind") == "sample" and r.get("status") in (
                    "released", "hand lost", "idle", "no hand") or str(r.get("status", "")).startswith("arm refused"):
                cur = None
    return out


def pct(n, d):
    return f"{100.0 * n / d:4.0f}%" if d else "   -"


def fmt(v, nd=0, w=6):
    return "(" + ", ".join(f"{x:+{w}.{nd}f}" for x in v) + ")"


def report_overall(recs: list[dict]) -> None:
    samples = [r for r in recs if r.get("kind") == "sample"]
    if not samples:
        print("no samples in this file")
        return
    t = np.array([r["t"] for r in samples])
    dur = t[-1] - t[0]
    gaps = np.diff(t)
    ms = np.array([r.get("ms", 0) for r in samples])
    tracked = [r for r in samples if r["raw"].get("pos") is not None]
    print(f"samples          {len(samples)} over {dur:.1f} s"
          f"  ({len(samples) / dur:.1f}/s)" if dur > 0 else "")
    if len(gaps):
        print(f"gap between      median {1000 * np.median(gaps):.0f} ms, p95 {1000 * np.percentile(gaps, 95):.0f} ms,"
              f" worst {1000 * gaps.max():.0f} ms")
    print(f"server time      median {np.median(ms):.0f} ms, p95 {np.percentile(ms, 95):.0f} ms per sample")
    print(f"hand tracked     {pct(len(tracked), len(samples))} of samples")
    clutch = [bool(r["raw"].get("clutch")) for r in samples]
    flips = sum(1 for a, b in zip(clutch, clutch[1:]) if a != b)
    print(f"clutch           held in {pct(sum(clutch), len(samples))} of samples, {flips} changes")
    st: dict = {}
    for r in samples:
        st[r.get("status", "?")] = st.get(r.get("status", "?"), 0) + 1
    print("statuses         " + ", ".join(f"{k} {pct(v, len(samples)).strip()}" for k, v in
                                           sorted(st.items(), key=lambda kv: -kv[1])))
    cfgs = [r for r in recs if r.get("kind") == "cfg"]
    if cfgs:
        c = cfgs[-1]["cfg"]
        print(f"settings (last)  scale {c.get('scale')}, stand yaw {c.get('yaw_deg')}, "
              f"rotation {'on' if c.get('orientation') else 'off'}, feed {c.get('feed')}")
    if tracked:
        P = np.array([r["raw"]["pos"] for r in tracked])
        print("hand xr range m  " + "  ".join(f"{a} {P[:, i].min():+.2f}..{P[:, i].max():+.2f}"
                                             for i, a in enumerate("xyz")))
        held = [r for r in tracked if r.get("status") == "holding"]
        if len(held) > 5:
            H = np.array([r["raw"]["pos"] for r in held])
            jit = np.median(np.linalg.norm(np.diff(H, axis=0), axis=1)) * 1000
            print(f"jitter at rest   {jit:.1f} mm median sample-to-sample")
        q = np.array([r["raw"].get("quat") or [0, 0, 0, 1] for r in tracked])
        bad = np.abs(np.linalg.norm(q, axis=1) - 1) > 0.01
        if bad.any():
            print(f"!! {bad.sum()} palm quaternions are not unit length")


def report_stroke(i: int, s: list[dict], model: ArmModel, timeline: bool) -> None:
    e = s[0]
    samples = [r for r in s if r.get("kind") == "sample"]
    states = [r for r in s if r.get("kind") == "state"]
    dur = samples[-1]["t"] - e["t"] if samples else 0
    print(f"\n--- stroke {i}  {dur:.1f} s, {len(samples)} samples, "
          f"{sum(1 for r in samples if r.get('sent'))} moves sent")
    yaw = e.get("yaw_deg")
    yaw_k = float(yaw) if yaw is not None else None
    if "lean_deg" in e:
        said = "J2 + leans " + {0.0: "away from you", 180.0: "towards you", 90.0: "to your right",
                                -90.0: "to your left"}.get(yaw_k, f"{yaw} deg")
        said += f"; model lean {e['lean_deg']} deg"
    else:                                     # before 2026-11-07 evening: the old question
        said = "old meaning: " + {0.0: "behind the arm", 180.0: "in front of it", 90.0: "at its right",
                                  -90.0: "at its left"}.get(yaw_k, f"{yaw} deg")
    print(f"  facing         heading {e.get('heading_deg')} deg in XR; stand setting {yaw} ({said})")
    q0 = np.array(e.get("q0"))
    print(f"  start pose     J {fmt(q0, 1)}  tool at {fmt(e.get('tcp0'), 0, 5)} mm"
          + (f"  reach {e['reach_mm'][0]:.0f}-{e['reach_mm'][1]:.0f} mm from the shoulder"
             if "reach_mm" in e else ""))
    if abs(q0[2]) < 15:
        print("  !! started with the elbow (J3) nearly straight: it cannot go up or out, and\n"
              "     moving sideways first has to bend it. (Current code refuses this; use Ready pose.)")

    moving = [r for r in samples if "hand_delta_arm_mm" in r]
    if not moving:
        print("  (no movement samples)")
        return
    last = moving[-1]
    d_hand = np.array(last["hand_delta_arm_mm"])
    sent = [r for r in samples if r.get("sent")]
    if sent:
        fw_last = sent[-1]["sent"]
        q_last = model.to_model(fw_last)
        # joints that were not sent (not running) kept their start value
        for k, n in enumerate(model.names):
            if n not in fw_last:
                q_last[k] = q0[k]
        tool = model.fk(q_last).tcp[:3, 3] - np.array(e["tcp0"])
    else:
        tool = np.zeros(3)
    print(f"  hand moved     {fmt(d_hand)} mm in arm axes (x ahead, y left, z up)")
    print(f"  tool commanded {fmt(tool)} mm")
    nh, nt = np.linalg.norm(d_hand), np.linalg.norm(tool)
    if nh > 20:
        ang = math.degrees(math.acos(np.clip(d_hand @ tool / (nh * max(nt, 1e-9)), -1, 1))) if nt > 1 else 180
        verdict = ("follows" if ang < 15 and 0.7 < nt / nh < 1.3 else
                   "partly (reach or singularity)" if ang < 45 else "does NOT follow")
        print(f"  match          {nt / nh:.2f} of the distance, {ang:.0f} deg off in direction -> {verdict}")

    errs = [r.get("pos_err_mm") for r in moving if r.get("pos_err_mm") is not None]
    if errs:
        print(f"  tool vs target median {np.median(errs):.0f} mm, worst {max(errs):.0f} mm")
    cl = [r["clamped_mm"] for r in moving if r.get("clamped_mm") is not None]
    if cl:
        past = [v for v in cl if v > 3]
        print(f"  edge of reach  hand past the reach in {pct(len(past), len(cl)).strip()} of samples"
              + (f", by up to {max(past):.0f} mm" if past else ""))
    elif errs and np.median(errs) > 40:
        print("  !! the tool was far from the target most of the time: the hand went where\n"
              "     the arm cannot reach (old code did not keep the target in reach)")
    steps = [r.get("step_deg") for r in moving if r.get("step_deg") is not None]
    if steps:
        capped = sum(1 for v in steps if v >= 5.99)
        print(f"  joint step     median {np.median(steps):.2f} deg/sample, {capped} samples at the 6 deg cap")
    if any(r.get("use_rot") for r in moving):
        print("  rotation       ON - the wrist was being driven")

    if sent:
        Q = np.array([[r["sent"].get(n, np.nan) for n in model.names] for r in sent])
        rng = ", ".join(f"{n} {np.nanmin(Q[:, k]):+.0f}..{np.nanmax(Q[:, k]):+.0f}"
                        for k, n in enumerate(model.names) if not np.all(np.isnan(Q[:, k])))
        print(f"  joints sent    {rng}")
        for k, n in enumerate(model.names[:3]):
            col = Q[:, k][~np.isnan(Q[:, k])]
            if len(col) > 2:
                d = np.diff(col)
                # rocking: +a, -a, +a on three moves in a row, each over 1 deg.
                # A hand does not do that at 10 Hz; a tracker that cannot
                # settle does (2026-11-07: hundreds per stroke).
                rock = sum(1 for j in range(len(d) - 2)
                           if min(abs(d[j]), abs(d[j + 1]), abs(d[j + 2])) > 1
                           and d[j] * d[j + 1] < 0 and d[j + 1] * d[j + 2] < 0)
                d = d[np.abs(d) > 0.05]
                rev = int(np.sum(np.sign(d[1:]) != np.sign(d[:-1]))) if len(d) > 1 else 0
                if rev:
                    print(f"  {n} reversals   {rev} (each one is a UART direction write)"
                          + (f", {rock} of them rocking back and forth" if rock else ""))
    if states and sent:
        lags = {n: [] for n in STEPPERS}
        for st in states:
            before = [r for r in sent if r["t"] <= st["t"]]
            if not before:
                continue
            cmd = before[-1]["sent"]
            for n in STEPPERS:
                if n in cmd and n in st["fw"]:
                    lags[n].append(abs(cmd[n] - st["fw"][n]))
        parts = [f"{n} median {np.median(v):.1f} / worst {max(v):.1f} deg" for n, v in lags.items() if v]
        if parts:
            print("  counters lag   " + ";  ".join(parts))
            print("                 (how far the step counters were behind the newest target)")

    if timeline:
        print("  t(s)  clutch status        hand xr cm             hand moved mm         J1-J3 sent           J1-J3 counters")
        t0 = e["t"]
        nxt = 0.0
        for r in samples:
            if r["t"] - t0 < nxt:
                continue
            nxt += 1.0
            pos = r["raw"].get("pos")
            hand = fmt([100 * v for v in pos], 1) if pos else "(no hand)".ljust(24)
            dm = fmt(r["hand_delta_arm_mm"]) if "hand_delta_arm_mm" in r else "".ljust(22)
            sent_before = [x for x in sent if x["t"] <= r["t"]]
            js = fmt([sent_before[-1]["sent"].get(n, 0) for n in STEPPERS], 1) if sent_before else "".ljust(22)
            st_before = [x for x in states if x["t"] <= r["t"]]
            jc = fmt([st_before[-1]["fw"].get(n, 0) for n in STEPPERS], 1) if st_before else ""
            print(f"  {r['t'] - t0:4.1f}  {'yes' if r['raw'].get('clutch') else ' no'}    "
                  f"{r.get('status', ''):13s} {hand} {dm} {js} {jc}")


def report_still(recs: list[dict]) -> None:
    """Stretches of 1.5 s or more where the hand held still (within 10 mm)
    with the clutch on, and what the arm did meanwhile. A still hand should
    mean a still arm within a few tenths of a second; joints that keep going
    are catching up (lag) or chasing something the hand did not do."""
    S = [r for r in recs if r.get("kind") == "sample"]
    states = [r for r in recs if r.get("kind") == "state"]
    t0 = S[0]["t"] if S else 0.0
    rows, i = [], 0
    while i < len(S):
        r = S[i]
        if not (r["raw"].get("clutch") and r["raw"].get("pos")):
            i += 1
            continue
        p0, j = np.array(r["raw"]["pos"]), i
        while (j + 1 < len(S) and S[j + 1]["raw"].get("clutch") and S[j + 1]["raw"].get("pos")
               and np.linalg.norm(np.array(S[j + 1]["raw"]["pos"]) - p0) < 0.010):
            j += 1
        if S[j]["t"] - S[i]["t"] >= 1.5:
            sent = [x["sent"] for x in S[i:j + 1] if x.get("sent")]
            st = [x["fw"] for x in states if S[i]["t"] <= x["t"] <= S[j]["t"] + 0.3]
            span = lambda rows_: np.ptp(np.array([[x.get(n, 0.0) for n in STEPPERS] for x in rows_]), axis=0)
            rows.append((S[i]["t"] - t0, S[j]["t"] - S[i]["t"],
                         span(sent) if len(sent) > 1 else np.zeros(3),
                         span(st) if len(st) > 1 else None))
        i = j + 1
    if not rows:
        return
    print("\nhand held still (1.5 s or more, clutch on) - what J1-J3 did meanwhile:")
    span_fmt = lambda v: "(" + ", ".join(f"{x:5.1f}" for x in v) + ")"   # ranges: no sign
    for t, dur, d_t, d_c in rows:
        moved = "?" if d_c is None else span_fmt(d_c)
        flag = "" if d_c is None or d_c.max() < 5 else "   <- the arm kept going"
        print(f"  t={t:6.1f}s for {dur:4.1f}s  targets moved {span_fmt(d_t)}  counters moved {moved} deg{flag}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("file", nargs="?")
    ap.add_argument("--timeline", action="store_true", help="one line per second per stroke")
    args = ap.parse_args()
    if args.file:
        path = Path(args.file)
    else:
        logs = sorted((HOST / "logs").glob("teleop-*.jsonl"))
        if not logs:
            raise SystemExit("no recordings in software/logs/ yet - run control.py and use the Quest page")
        path = logs[-1]
    recs = load(path)
    print(f"{path.name}: {len(recs)} records\n")
    report_overall(recs)
    model = ArmModel()
    ss = strokes(recs)
    print(f"\n{len(ss)} strokes (clutch holds)")
    for i, s in enumerate(ss, 1):
        report_stroke(i, s, model, args.timeline)
    report_still(recs)
    print("\nNot visible in a recording: whether the real arm went where its counters say.\n"
          "If 'match' says follows but the arm did something else, check the joint signs\n"
          "against the twin (docs/calibration.md step 2) and look for skipped steps.")


if __name__ == "__main__":
    main()
