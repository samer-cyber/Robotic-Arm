"""Hand tracking -> arm: the maths half of the Quest 3 teleop.

The Quest page (web/quest.html) sends one palm as a position and an
orientation about 20 times a second, plus two switches: a clutch (a pinch on
the other hand, held) and a grip (a pinch on the tracked hand). This module
turns those samples into joint targets for `goto`. It never talks to the arm
or the network itself - control.py does that - so it can be tested with
nothing plugged in.

Relative, with a clutch. Nothing is registered between the headset's space
and the arm's. When the clutch closes, the palm pose and the tool-point pose
are both noted, and from then on the tool point moves by however much the
palm has moved since. Let go, move your hand somewhere comfortable, pinch
again, carry on - the way you lift a mouse off the desk to keep going. It
also means a lost hand or a released clutch can only ever stop the arm,
never send it somewhere.

Sampling. The headset tracks at 72-120 Hz; the page sends the newest sample
whenever the previous one has been answered (about 20 Hz), and everything in
between is dropped. Each sample becomes at most one `goto`, which the
firmware re-targets while moving, so the arm chases the newest target under
its own speed and acceleration limits. The joint targets come from a few
capped damped-least-squares steps (ArmModel.track), not a full IK search:
no joint target moves more than `max_step_deg` per sample, so a tracking
glitch or a singularity can slow the arm down but never fling it.

Frames
  XR  (WebXR 'local' space)     +x right, +y up, -z ahead, metres
  arm (description/arm.json)    +x forward, +y left, +z up, millimetres
"Ahead" is taken from the headset at the moment the clutch closes, so you
can turn around between strokes. `yaw_deg` says where you stand, by
something you can see: which way the arm leans when J2 goes positive on the
panel (J1 at 0). 0 = away from you, 180 = towards you, 90 = to your right,
-90 = to your left. That reads the same whether or not the joint signs in
arm.json are right yet (see lean_heading).

Reach. The arm is small: with the wrist held, the tool can only be 300-480 mm
from the shoulder. A hand that goes further moves a target the arm cannot
reach, so the target is kept inside what it can: above the floor, out of a
column around J1 (where J1 would have to spin), and inside that shell. The
status says "edge of reach" while that is happening.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import asdict, dataclass
from typing import Optional, Sequence

import numpy as np

from .kinematics import ArmModel, quat_to_matrix, rot_error

# XR axes -> arm axes, for someone standing behind the arm: ahead (-z) is the
# arm's +x, left (-x) is +y, up (+y) is +z.
XR_TO_ARM = np.array([[0.0, 0.0, -1.0],
                      [-1.0, 0.0, 0.0],
                      [0.0, 1.0, 0.0]])


def _rot_y(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def heading(head_quat: Sequence[float]) -> float:
    """Yaw of the headset about XR +y, in radians; 0 when it faces -z."""
    f = quat_to_matrix(head_quat) @ np.array([0.0, 0.0, -1.0])
    if math.hypot(f[0], f[2]) < 1e-6:          # looking straight up or down
        return 0.0
    return math.atan2(-f[0], -f[2])


def lean_heading(model: ArmModel) -> float:
    """Which way the MODEL thinks the tool goes when the firmware J2 angle
    rises from zero (J1 at 0), as a yaw in the arm's frame: 0 for +x.

    The stand setting is defined by what you see the real arm do. If the J2
    sign in arm.json is wrong, the model and the real arm lean opposite ways;
    the relative mapping then comes out mirrored twice, i.e. right, as long as
    the setting is measured against the model's lean rather than its +x. And
    once the sign is fixed, the same setting is still right."""
    zero = {n: 0.0 for n in model.names}
    a = model.fk(model.to_model(zero)).tcp[:3, 3]
    b = model.fk(model.to_model({**zero, "J2": 10.0})).tcp[:3, 3]
    return math.atan2(b[1] - a[1], b[0] - a[0])


def wrist_checked(model: ArmModel) -> bool:
    """Following the palm's rotation drives J4-J6, which is only sane once
    their signs and zeros have been checked on the real arm and marked
    `"checked": true` in arm.json's firmware_map. With guessed ones the wrist
    goes somewhere else, and at 22 cm long it drags the gripper 10 cm or more
    away from where the IK thinks it is - the third run on 2026-11-07 had
    rotation switched on and "did not imitate at all"."""
    fm = model.spec.get("firmware_map", {})
    return all(bool(fm.get(n, {}).get("checked")) for n in model.names[3:6])


# A start pose with room in every direction: elbow bent 90, tool about 300 mm
# out and 330 mm up, in the middle of the reach shell. Model degrees.
READY = (0.0, -15.0, 90.0, 0.0, 0.0, 0.0)


@dataclass
class TeleopConfig:
    scale: float = 1.0            # arm millimetres per hand millimetre
    yaw_deg: float = 0.0          # arm +x relative to the way you face
    # Follow the palm's rotation too. Off until J4-J6 are calibrated: with it
    # off the wrist holds still and only J1-J3 move, which is predictable even
    # when the servo zeros and directions are still guesses.
    orientation: bool = False
    feed: float = 0.6             # passed to goto; the firmware limits still apply
    max_step_deg: float = 6.0     # no joint target moves further than this per sample
    # The arm's joint speed at feed 1 (firmware `vel`). Targets never run
    # further ahead per sample than the arm can follow in that time, so when
    # the hand stops the arm stops soon after instead of catching up for a
    # second or two. 0 switches this off (the self-test, which has no clock).
    arm_speed_deg_s: float = 60.0
    rot_weight: float = 60.0      # mm of position error worth one radian of rotation
    min_move_mm: float = 1.0      # smaller changes are tracking jitter
    min_turn_deg: float = 1.0
    floor_mm: float = 40.0        # never aim the tool point lower than this
    axis_clear_mm: float = 90.0   # keep the target this far from the J1 axis
    edge_margin_mm: float = 5.0   # stay this far inside the reach shell
    bend_min_deg: float = 15.0    # J3 never straighter than this: a straight arm is stuck
    reach_slack_mm: float = 2.0   # close enough to stop refining
    reach_slack_deg: float = 2.0

    LIMITS = {"scale": (0.1, 3.0), "feed": (0.05, 1.0), "max_step_deg": (0.5, 20.0),
              "rot_weight": (0.0, 500.0), "yaw_deg": (-360.0, 360.0), "floor_mm": (0.0, 400.0),
              "axis_clear_mm": (0.0, 200.0), "edge_margin_mm": (0.0, 50.0),
              "bend_min_deg": (5.0, 60.0), "arm_speed_deg_s": (0.0, 720.0)}

    # Joint ranges for teleop, narrower than the firmware's: the elbow stays
    # bent to the side it started on (no flipping through straight), the
    # shoulder stays above horizontal, the base does not wind its cables up.
    # For an elbow bent the other way J2 and J3 are mirrored.
    J1_RANGE = (-150.0, 150.0)
    J2_RANGE = (-60.0, 90.0)
    J3_MAX = 125.0

    def update(self, d: dict) -> None:
        for k, v in (d or {}).items():
            if k not in self.__dataclass_fields__:
                continue
            cur = getattr(self, k)
            if isinstance(cur, bool):
                v = v if isinstance(v, bool) else str(v).lower() in ("1", "true", "yes", "on")
            else:
                v = float(v)
                lo, hi = self.LIMITS.get(k, (-1e9, 1e9))
                v = min(max(v, lo), hi)
            setattr(self, k, v)


@dataclass
class Step:
    """What control.py should do with one sample."""
    status: str
    q: Optional[list] = None          # model joint angles to send, or None: leave the arm alone
    grip: Optional[str] = None        # "close", "open" or None
    detail: str = ""
    target_mm: Optional[list] = None
    close: bool = False               # q puts the tool on the target
    _target: Optional[tuple] = None   # (p, R) to remember once the move is accepted


class Teleop:
    def __init__(self, cfg: Optional[TeleopConfig] = None):
        self.cfg = cfg or TeleopConfig()
        self.lock = threading.Lock()   # one sample at a time, whoever sends it
        self.engaged = False
        self.anchor: Optional[dict] = None
        self.q_cmd: Optional[np.ndarray] = None
        self.last_target: Optional[tuple] = None
        self.settled = True            # the last command reached its target
        self.last_pinch: Optional[bool] = None
        self.status, self.detail = "idle", ""
        self.samples = self.sent = 0
        self.t_last = 0.0
        self.clock = time.monotonic    # replaceable, for tests
        # Set by the caller when the arm refused a move (motors off, E-STOP).
        # Until the pinch / grab is let go, do not keep re-anchoring and
        # re-sending every sample - say why once and wait.
        self.blocked = False
        self._t_prev: Optional[float] = None
        self.last: dict = {}           # what the last step worked out, for the recorder

    # ---------------------------------------------------------------- state --
    def snapshot(self) -> dict:
        return {"engaged": self.engaged, "status": self.status, "detail": self.detail,
                "samples": self.samples, "sent": self.sent,
                "age_s": round(time.time() - self.t_last, 2) if self.t_last else None,
                "cfg": asdict(self.cfg)}

    def release(self, why: str = "released") -> None:
        self.engaged, self.anchor, self.last_pinch = False, None, None
        self.status, self.detail = why, ""

    def accepted(self, step: Step) -> None:
        """The arm took the move: it is the new reference for the next one."""
        self.q_cmd = np.asarray(step.q, float)
        self.last_target = step._target
        self.settled = step.close
        self.sent += 1

    # ----------------------------------------------------------------- step --
    def step(self, model: ArmModel, sample: dict, q_now: Optional[Sequence[float]],
             active: Sequence[bool], busy: bool = False) -> Step:
        """One tracking sample in; at most one move and one grip command out.

        q_now (model degrees) is only read when the clutch closes - the caller
        can pass None otherwise. `active` marks the joints that can move; the
        rest are held where they are. `busy`: the arm is still moving (say, to
        the ready pose), so do not anchor on a pose it is about to leave.
        """
        cfg = self.cfg
        self.samples += 1
        self.t_last = time.time()
        now = self.clock()
        dt = None if self._t_prev is None else now - self._t_prev
        self._t_prev = now
        self.last = {}
        pos, quat = sample.get("pos"), sample.get("quat")
        tracked = pos is not None and quat is not None
        clutch = bool(sample.get("clutch")) and tracked

        if not clutch:
            self.blocked = False
            if self.engaged:
                self.release("released" if tracked else "hand lost")
            else:
                self.status, self.detail = ("idle" if tracked else "no hand"), ""
            return Step(self.status)

        if self.blocked:
            return Step(self.status, detail=self.detail)
        active = np.asarray(active, bool)
        p_h = np.asarray(pos, float)
        R_h = quat_to_matrix(quat)
        pinch = bool(sample.get("pinch"))

        if not self.engaged:
            if q_now is None:
                return Step(self.status, detail="no arm pose to start from")
            q0 = np.clip(np.asarray(q_now, float), model.lo, model.hi)
            if busy:
                self.status, self.detail = "arm still moving", "pinch again once it stops"
                return Step(self.status, detail=self.detail)
            if abs(q0[2]) < cfg.bend_min_deg:
                # Straight (or nearly): it cannot go up or out, and every
                # sideways move has to start by bending it. Do not start here.
                self.status = "arm too straight"
                self.detail = "press Ready pose first, then pinch again"
                return Step(self.status, detail=self.detail)
            T0 = model.fk(q0).tcp
            psi = heading(sample["head"]) if sample.get("head") else 0.0
            phi = lean_heading(model)
            M = _rot_z(math.radians(cfg.yaw_deg) + phi) @ XR_TO_ARM @ _rot_y(-psi)
            lo, hi = self._ranges(model, q0)
            self.anchor = {"p_h": p_h, "R_h": R_h, "p_t": T0[:3, 3].copy(),
                           "R_t": T0[:3, :3].copy(), "M": M, "lo": lo, "hi": hi,
                           **self._reach(model, q0, lo, hi, T0[:3, 3])}
            self.q_cmd = q0
            self.last_target = (T0[:3, 3].copy(), T0[:3, :3].copy())
            self.settled = True
            self.last_pinch = pinch          # engaging while pinched is not a grip
            self.engaged = True
            self.status, self.detail = "engaged", ""
            a = self.anchor
            self.last = {"engage": True, "heading_deg": round(math.degrees(psi), 1),
                         "yaw_deg": cfg.yaw_deg, "lean_deg": round(math.degrees(phi), 1),
                         "M": M.round(4).tolist(),
                         "q0": q0.round(3).tolist(), "tcp0": T0[:3, 3].round(1).tolist(),
                         "reach_mm": [round(a["r_min"], 1), round(a["r_max"], 1)],
                         "lo": lo.round(1).tolist(), "hi": hi.round(1).tolist()}
            return Step("engaged", target_mm=T0[:3, 3].round(1).tolist())

        a = self.anchor
        d_arm = (a["M"] @ (p_h - a["p_h"])) * 1000.0 * cfg.scale
        wanted = a["p_t"] + d_arm
        p_t = self._clamp(wanted, a)
        clamped = float(np.linalg.norm(p_t - wanted))
        wrist_ok = wrist_checked(model)
        use_rot = cfg.orientation and bool(active.all()) and wrist_ok
        R_t = (a["M"] @ (R_h @ a["R_h"].T) @ a["M"].T) @ a["R_t"] if use_rot else None
        # Position only: the wrist holds still and J1-J3 place the tool.
        hold = ~active if use_rot else (~active | (np.arange(model.n) >= 3))
        self.last = {"hand_delta_arm_mm": d_arm.round(1).tolist(), "use_rot": use_rot,
                     "clamped_mm": round(clamped, 1)}
        if cfg.orientation and not wrist_ok:
            self.last["rot_ignored"] = True
        edge = clamped > 3.0
        edge_detail = f"hand {clamped:.0f} mm past what the arm can reach"
        # Per-sample budget: what the arm can actually turn in the time since
        # the last sample (plus a margin), never more than max_step_deg.
        cap = cfg.max_step_deg
        if cfg.arm_speed_deg_s > 0 and dt is not None:
            dt_c = min(max(dt, 0.02), 0.3)
            cap = min(cap, max(0.5, 1.3 * cfg.arm_speed_deg_s * cfg.feed * dt_c))

        grip = None
        if self.last_pinch is not None and pinch != self.last_pinch:
            grip = "close" if pinch else "open"
        self.last_pinch = pinch
        target = p_t.round(1).tolist()

        # The hand has not really moved and the arm is already there: hold.
        lp, lR = self.last_target
        moved = float(np.linalg.norm(p_t - lp))
        turned = math.degrees(float(np.linalg.norm(rot_error(R_t, lR)))) if R_t is not None else 0.0
        if self.settled and moved < cfg.min_move_mm and turned < cfg.min_turn_deg:
            self.status, self.detail = ("edge of reach", edge_detail) if edge else ("holding", "")
            if not self.detail and self.last.get("rot_ignored"):
                self.detail = "position only: rotation waits for J4-J6 to be checked"
            return Step(self.status, grip=grip, detail=self.detail, target_mm=target)

        q, pe, re = model.track(self.q_cmd, p_t, R_t, locked=hold,
                                max_change_deg=cap,
                                rot_weight_mm_per_rad=cfg.rot_weight,
                                limits=(a["lo"], a["hi"]))
        close = pe <= cfg.reach_slack_mm and (R_t is None or re <= cfg.reach_slack_deg)
        change = float(np.max(np.abs(q - self.q_cmd)))
        self.last.update(pos_err_mm=round(pe, 1), rot_err_deg=round(re, 1),
                         step_deg=round(change, 2))
        if change < 0.05:                   # nothing left to gain from here
            self.settled = True
            self.status = "edge of reach" if edge else "following" if close else "out of reach"
            self.detail = edge_detail if edge else "" if close else f"{pe:.0f} mm" + (
                f" / {re:.0f} deg" if R_t is not None else "") + " short"
            return Step(self.status, grip=grip, detail=self.detail, target_mm=target)

        self.status = "edge of reach" if edge else "following"
        self.detail = edge_detail if edge else ("" if close else "catching up")
        if not self.detail and self.last.get("rot_ignored"):
            self.detail = "position only: rotation waits for J4-J6 to be checked"
        return Step(self.status, q=[round(float(v), 3) for v in q], grip=grip,
                    target_mm=target, close=close,
                    _target=(p_t, R_t if R_t is not None else lR))

    # ------------------------------------------------------------- VR twin --
    def track_to(self, model: ArmModel, target_mm: Optional[Sequence[float]], grab: bool,
                 q_now: Optional[Sequence[float]], active: Sequence[bool],
                 busy: bool = False, hand_rot: Optional[Sequence[Sequence[float]]] = None) -> Step:
        """The VR twin (web/vr.html): the target is a point in the arm's own
        frame, in mm, dragged on a full-size 3D copy of the arm in the
        headset. Absolute, so there is no stand setting, heading or scale to
        get wrong. Same reach, joint-range and speed rules as the hand mode.
        `hand_rot` (3x3, the pinching hand's orientation in the arm frame)
        turns the tool by however much the hand has turned since the grab, so
        all six joints follow; without it, position only (J1-J3). `grab` False
        releases: the arm stays put. q_now is only read when a grab starts."""
        cfg = self.cfg
        self.samples += 1
        self.t_last = time.time()
        now = self.clock()
        dt = None if self._t_prev is None else now - self._t_prev
        self._t_prev = now
        self.last = {"mode": "twin"}
        if not grab or target_mm is None:
            self.blocked = False
            if self.engaged:
                self.release("released")
            else:
                self.status, self.detail = "idle", ""
            return Step(self.status)

        if self.blocked:
            return Step(self.status, detail=self.detail)
        active = np.asarray(active, bool)
        if not self.engaged:
            if q_now is None:
                return Step(self.status, detail="no arm pose to start from")
            q0 = np.clip(np.asarray(q_now, float), model.lo, model.hi)
            if busy:
                self.status, self.detail = "arm still moving", "grab again once it stops"
                return Step(self.status, detail=self.detail)
            if abs(q0[2]) < cfg.bend_min_deg:
                self.status = "arm too straight"
                self.detail = "press Ready pose first, then grab again"
                return Step(self.status, detail=self.detail)
            T0 = model.fk(q0).tcp
            lo, hi = self._ranges(model, q0)
            # Relative to the grab: the tool moves by however far the ball has
            # moved since it was picked up. The ball is drawn on the tool, so
            # this is the same thing when all is well - and when the ball is
            # not quite on the tool (a lagging twin, a misplaced ball), the
            # arm cannot jump to it.
            shift = T0[:3, 3] - np.asarray(target_mm, float)
            R_h0 = None if hand_rot is None else np.asarray(hand_rot, float).reshape(3, 3)
            self.anchor = {"p_t": T0[:3, 3].copy(), "R_t": T0[:3, :3].copy(), "lo": lo, "hi": hi,
                           "shift": shift, "R_h": R_h0,
                           **self._reach(model, q0, lo, hi, T0[:3, 3])}
            self.q_cmd = q0
            self.last_target = (T0[:3, 3].copy(), T0[:3, :3].copy())
            self.settled, self.engaged, self.last_pinch = True, True, None
            self.status, self.detail = "engaged", ""
            a = self.anchor
            self.last.update(engage=True, q0=q0.round(3).tolist(), tcp0=T0[:3, 3].round(1).tolist(),
                             ball_off_mm=round(float(np.linalg.norm(shift)), 1),
                             reach_mm=[round(a["r_min"], 1), round(a["r_max"], 1)],
                             lo=lo.round(1).tolist(), hi=hi.round(1).tolist())
            return Step("engaged", target_mm=T0[:3, 3].round(1).tolist())

        a = self.anchor
        wanted = np.asarray(target_mm, float) + a["shift"]
        p_t = self._clamp(wanted, a)
        clamped = float(np.linalg.norm(p_t - wanted))
        edge = clamped > 3.0
        edge_detail = f"target {clamped:.0f} mm past what the arm can reach"
        self.last.update(wanted_mm=wanted.round(1).tolist(), clamped_mm=round(clamped, 1))
        target = (p_t - a["shift"]).round(1).tolist()      # back in the ball's terms
        # Rotation: the hand's turn since the grab, applied to the tool. Needs
        # the wrist joints present; otherwise position only, wrist held.
        use_rot = (hand_rot is not None and a.get("R_h") is not None
                   and bool(active[3:6].all()))
        R_t = None
        if use_rot:
            R_h = np.asarray(hand_rot, float).reshape(3, 3)
            R_t = (R_h @ a["R_h"].T) @ a["R_t"]
        hold = ~active if use_rot else (~active | (np.arange(model.n) >= 3))
        self.last["use_rot"] = use_rot

        lp, lR = self.last_target
        turned = math.degrees(float(np.linalg.norm(rot_error(R_t, lR)))) if R_t is not None else 0.0
        if (self.settled and float(np.linalg.norm(p_t - lp)) < cfg.min_move_mm
                and turned < cfg.min_turn_deg):
            self.status, self.detail = ("edge of reach", edge_detail) if edge else ("holding", "")
            return Step(self.status, detail=self.detail, target_mm=target)

        cap = cfg.max_step_deg
        if cfg.arm_speed_deg_s > 0 and dt is not None:
            cap = min(cap, max(0.5, 1.3 * cfg.arm_speed_deg_s * cfg.feed * min(max(dt, 0.02), 0.3)))
        q, pe, re = model.track(self.q_cmd, p_t, R_t, locked=hold, max_change_deg=cap,
                                rot_weight_mm_per_rad=cfg.rot_weight,
                                limits=(a["lo"], a["hi"]))
        close = pe <= cfg.reach_slack_mm and (R_t is None or re <= cfg.reach_slack_deg)
        change = float(np.max(np.abs(q - self.q_cmd)))
        self.last.update(pos_err_mm=round(pe, 1), rot_err_deg=round(re, 1), step_deg=round(change, 2))
        if change < 0.05:
            self.settled = True
            self.status = "edge of reach" if edge else "following" if close else "out of reach"
            self.detail = edge_detail if edge else "" if close else f"{pe:.0f} mm" + (
                f" / {re:.0f} deg" if R_t is not None else "") + " short"
            return Step(self.status, detail=self.detail, target_mm=target)
        self.status = "edge of reach" if edge else "following"
        self.detail = edge_detail if edge else ("" if close else "catching up")
        return Step(self.status, q=[round(float(v), 3) for v in q], target_mm=target,
                    close=close, _target=(p_t, R_t if R_t is not None else lR))

    # ------------------------------------------------------------ the reach --
    def _ranges(self, model: ArmModel, q0: np.ndarray):
        """Teleop joint ranges for a stroke that starts at q0 (model degrees)."""
        c = self.cfg
        side = 1.0 if q0[2] >= 0 else -1.0       # which way the elbow is bent
        lo, hi = model.lo.copy(), model.hi.copy()
        lo[0], hi[0] = self.cfg.J1_RANGE
        j2 = sorted(side * v for v in c.J2_RANGE)
        j3 = sorted(side * v for v in (c.bend_min_deg, c.J3_MAX))
        lo[1], hi[1] = j2
        lo[2], hi[2] = j3
        lo, hi = np.maximum(lo, model.lo), np.minimum(hi, model.hi)
        # Where it already is stays allowed; it just cannot go further out.
        return np.minimum(lo, q0), np.maximum(hi, q0)

    def _reach(self, model: ArmModel, q0, lo, hi, p0) -> dict:
        """The shell the tool can reach with the wrist held as it is: distance
        from the shoulder (J2 sits on the J1 axis, so J1 and J2 turning do not
        change it - only J3 does)."""
        c = self.cfg
        S = model.pos0[1].copy()                  # shoulder point, zero pose
        rs = []
        for v in np.linspace(lo[2], hi[2], 25):
            q = np.array(q0, float)
            q[2] = v
            rs.append(float(np.linalg.norm(model.fk(q).tcp[:3, 3] - S)))
        r0 = float(np.linalg.norm(p0 - S))
        r_min = min(min(rs) + c.edge_margin_mm, r0)
        r_max = max(max(rs) - c.edge_margin_mm, r0)
        rxy0 = float(math.hypot(p0[0], p0[1]))
        u0 = p0[:2] / rxy0 if rxy0 > 1e-6 else np.array([1.0, 0.0])
        return {"S": S, "r_min": r_min, "r_max": r_max,
                "rxy_min": min(c.axis_clear_mm, 0.8 * rxy0), "u": u0}

    def _clamp(self, p: np.ndarray, a: dict) -> np.ndarray:
        """Nearest point the arm can reach: above the floor, on the arm's side
        of the J1 axis, inside the shell. Three passes settle the corners."""
        p = np.array(p, float)
        S, u = a["S"], a["u"]
        for _ in range(3):
            p[2] = max(p[2], self.cfg.floor_mm)
            # At least rxy_min in front of the J1 axis, measured along the way
            # the tool pointed when the clutch closed. Fixed for the stroke on
            # purpose (measured from the moving target it fed back on itself
            # and walked the arm round). Sideways stays free: about +-70 deg
            # of J1 per stroke, and pinching again carries on from there. What
            # it cannot do is pass over the axis, where J1 would spin.
            along = float(p[:2] @ u)
            if along < a["rxy_min"]:
                p[:2] = p[:2] + (a["rxy_min"] - along) * u
            v = p - S
            r = float(np.linalg.norm(v))
            if r > a["r_max"]:
                p = S + v * (a["r_max"] / r)
            elif 1e-6 < r < a["r_min"]:
                p = S + v * (a["r_min"] / r)
        p[2] = max(p[2], self.cfg.floor_mm)       # the floor wins any tie
        return p


def self_test() -> bool:
    """Hand forward -> tool forward, hand turned -> tool turned, clutch rules.
    python -m armlink.teleop"""
    model = ArmModel()
    # The rotation tests need a wrist marked as checked; arm.json's is not yet.
    for n in model.names[3:6]:
        model.spec.setdefault("firmware_map", {}).setdefault(n, {})["checked"] = True
    ok = True

    def T():
        t = Teleop()
        t.cfg.arm_speed_deg_s = 0.0        # no clock in here; tested on its own below
        return t
    active = [True] * model.n
    face = [0, 0, 0, 1]                       # headset facing -z

    def check(name, cond, info=""):
        nonlocal ok
        ok &= bool(cond)
        print(f"  {'ok ' if cond else 'BAD'} {name} {info}")

    def run(t, samples, active=active, repeat=1):
        """Feed samples, accepting every move the way control.py does."""
        biggest = 0.0
        for s in samples:
            for _ in range(repeat):
                st = t.step(model, s, None, active)
                if st.q is not None:
                    biggest = max(biggest, float(np.max(np.abs(np.asarray(st.q) - t.q_cmd))))
                    t.accepted(st)
        return biggest

    q_start = [0, 30, 60, 30, 30, 0]          # bent over, wrist away from its singularity
    hand0 = {"pos": [0.0, 1.2, -0.4], "quat": [0, 0, 0, 1], "head": face, "pinch": False}

    # Default (position only): all six joints running, but the wrist must not
    # move however the palm turns - only J1-J3 place the tool.
    t0 = T()
    t0.step(model, {**hand0, "clutch": True}, q_start, active)
    wobble = []
    for k in range(1, 9):
        a = math.radians(4 * k)
        wobble.append({**hand0, "clutch": True, "pos": [0.0, 1.2 + 0.004 * k, -0.4 - 0.002 * k],
                       "quat": [math.sin(a / 2), 0, 0, math.cos(a / 2)]})
    run(t0, wobble, repeat=3)
    d0 = model.fk(t0.q_cmd).tcp[:3, 3] - model.fk(q_start).tcp[:3, 3]
    check("default: wrist holds, J1-J3 move", np.allclose(t0.q_cmd[3:], q_start[3:]),
          str(np.round(t0.q_cmd, 1)))
    check("default: hand up 32 mm, ahead 16 -> tool too", abs(d0[2] - 32) < 3 and abs(d0[0] - 16) < 3,
          str(d0.round(1)))

    t = T()
    t.cfg.orientation = True
    s = t.step(model, {**hand0, "clutch": False}, q_start, active)
    check("no clutch, no move", s.q is None and not t.engaged, s.status)
    s = t.step(model, {**hand0, "clutch": True}, q_start, active)
    check("clutch anchors", t.engaged and s.q is None, s.status)
    T0 = model.fk(q_start).tcp
    p0, R0 = T0[:3, 3], T0[:3, :3]

    # 3 cm ahead. (Much further, holding this orientation, straightens the
    # elbow - the edge of the workspace - and the status says out of reach.)
    ahead = [{**hand0, "clutch": True, "pos": [0.0, 1.2, -0.4 - 0.01 * k]} for k in range(1, 4)]
    big = run(t, ahead + [ahead[-1]] * 10)
    T1 = model.fk(t.q_cmd).tcp
    d = T1[:3, 3] - p0
    check("hand 3 cm ahead -> tool +30 mm x", abs(d[0] - 30) < 2 and abs(d[1]) < 2 and abs(d[2]) < 2,
          str(d.round(1)))
    err = math.degrees(np.linalg.norm(rot_error(R0, T1[:3, :3])))
    check("orientation held", err < 2.5, f"{err:.1f} deg")
    check("no joint step over the cap", big <= t.cfg.max_step_deg + 1e-6, f"{big:.2f} deg")

    turns = []
    for k in range(1, 5):
        a = math.radians(5 * k)
        turns.append({**hand0, "clutch": True, "pos": [0.0, 1.2, -0.43],
                      "quat": [0, math.sin(a / 2), 0, math.cos(a / 2)]})
    run(t, turns + [turns[-1]] * 20)
    dR = model.fk(t.q_cmd).tcp[:3, :3] @ R0.T
    turn = math.degrees(math.atan2(dR[1, 0], dR[0, 0]))
    check("palm turned 20 -> tool yaw 20", abs(turn - 20) < 3, f"{turn:.1f} deg")

    s = t.step(model, {**turns[-1], "pinch": True}, None, active)
    check("pinch -> close", s.grip == "close", str(s.grip))
    s = t.step(model, {**turns[-1], "pinch": False}, None, active)
    check("release -> open", s.grip == "open", str(s.grip))
    s = t.step(model, {"pos": None, "quat": None, "clutch": True}, None, active)
    check("lost hand releases", not t.engaged and s.q is None, s.status)

    # Facing the other way: hand ahead (+z in XR now) still moves the tool
    # the way you face, which with yaw 0 is the arm's +x.
    t2 = T()
    h = {"pos": [0.0, 1.2, 0.4], "quat": [0, 0, 0, 1], "head": [0, 1, 0, 0], "clutch": True}
    t2.step(model, h, q_start, active)
    run(t2, [{**h, "pos": [0.0, 1.2, 0.4 + 0.01 * k]} for k in range(1, 7)], repeat=3)
    d2 = model.fk(t2.q_cmd).tcp[:3, 3] - p0
    check("heading follows the headset", abs(d2[0] - 60) < 3 and abs(d2[1]) < 3, str(d2.round(1)))

    # At the wrist singularity (J5 = 0) a turn the wrist cannot make must
    # not swing the elbow round: the cap holds every step.
    t4 = T()
    t4.cfg.orientation = True
    q_sing = [0, 30, 60, 30, 0, 0]
    t4.step(model, {**hand0, "clutch": True}, q_sing, active)
    big = run(t4, turns, repeat=3)
    check("singular wrist: no jumps", big <= t4.cfg.max_step_deg + 1e-6, f"max step {big:.2f} deg")

    # Wrist not running: position only, J4-J6 never move.
    t3 = T()
    act3 = [True, True, True, False, False, False]
    t3.step(model, {**hand0, "clutch": True}, q_start, act3)
    run(t3, [{**hand0, "clutch": True, "pos": [0.0, 1.2 + 0.01 * k, -0.4]} for k in range(1, 5)],
        active=act3, repeat=3)
    d3 = model.fk(t3.q_cmd).tcp[:3, 3] - p0
    check("locked wrist stays put", np.allclose(t3.q_cmd[3:], q_start[3:]), str(np.round(t3.q_cmd, 1)))
    check("hand up 4 cm -> tool +40 mm z", abs(d3[2] - 40) < 3, str(d3.round(1)))

    # Straight up: refuse to start rather than flail.
    t5 = T()
    s = t5.step(model, {**hand0, "clutch": True}, [0, 0, 0, 0, 0, 0], active)
    check("straight arm: will not start", not t5.engaged and "straight" in s.status, s.status)

    # The 15:02 recording: elbow bent 24, hand 15 cm back and 10 cm up, which
    # is past the top of the reach, then held still. Before: J2/J3 rocked 6
    # degrees every sample. Now: it goes to the edge and stays there.
    t6 = T()
    q6 = [0, 0, 24, 12, 0, 0]
    t6.step(model, {**hand0, "clutch": True}, q6, active)
    seq = []
    for k in range(1, 41):
        f = min(k, 5) / 5
        st = t6.step(model, {**hand0, "clutch": True,
                             "pos": [0.0, 1.2 + 0.10 * f, -0.4 + 0.15 * f]}, None, active)
        if st.q is not None:
            t6.accepted(st)
        seq.append(t6.q_cmd[1:3].copy())
    Q = np.array(seq[5:])                       # the hand is still from here on
    d = np.diff(Q, axis=0)
    flips = int(np.sum((d[1:] * d[:-1] < -1e-6) & (np.abs(d[1:]) > 0.05) & (np.abs(d[:-1]) > 0.05)))
    check("target out of reach: no rocking", flips == 0, f"{flips} reversals, ended {np.round(Q[-1], 1)}")
    check("... and it says so", t6.status == "edge of reach", f"{t6.status}: {t6.detail}")
    tip = model.fk(t6.q_cmd).tcp[:3, 3]
    check("... with the tool at the edge, not short of it",
          np.linalg.norm(tip - model.pos0[1]) > t6.anchor["r_max"] - 15,
          f"{np.linalg.norm(tip - model.pos0[1]):.0f} of {t6.anchor['r_max']:.0f} mm")

    # Hand pulled back over the base: J1 must not spin round.
    t7 = T()
    t7.step(model, {**hand0, "clutch": True}, list(READY), active)
    j1 = []
    for k in range(1, 30):
        st = t7.step(model, {**hand0, "clutch": True,
                             "pos": [0.0, 1.2, -0.4 + 0.02 * min(k, 20)]}, None, active)
        if st.q is not None:
            t7.accepted(st)
        j1.append(t7.q_cmd[0])
    check("hand back over the base: J1 stays", max(abs(v) for v in j1) < 5,
          f"J1 within {max(abs(v) for v in j1):.1f} deg")

    # Stand setting: 0 means "J2 + leans away from me", whatever the sign in
    # arm.json says. Flip the J2 sign: the model's lean turns round, and hand
    # ahead must follow the lean, not the model's +x.
    m2 = ArmModel()
    m2.sign[1] = -1.0
    check("J2 sign flipped -> lean 180", abs(abs(math.degrees(lean_heading(m2))) - 180) < 1,
          f"{math.degrees(lean_heading(m2)):.0f} deg")
    t8 = T()
    t8.step(m2, {**hand0, "clutch": True}, [0, -30, 60, 30, 30, 0], active)
    p8 = m2.fk(t8.q_cmd).tcp[:3, 3].copy()
    run8 = [{**hand0, "clutch": True, "pos": [0.0, 1.2, -0.4 - 0.01 * k]} for k in range(1, 4)]
    for s8 in run8 * 3:
        st = t8.step(m2, s8, None, active)
        if st.q is not None:
            t8.accepted(st)
    d8 = m2.fk(t8.q_cmd).tcp[:3, 3] - p8
    check("... hand ahead goes the way J2 + leans", d8[0] < -25, str(d8.round(1)))

    # Rotation asked for, wrist not checked: ignored, the wrist holds.
    m_raw = ArmModel()
    if not wrist_checked(m_raw):
        t9 = T()
        t9.cfg.orientation = True
        t9.step(m_raw, {**hand0, "clutch": True}, q_start, active)
        run9 = []
        for k in range(1, 5):
            a = math.radians(5 * k)
            run9.append({**hand0, "clutch": True, "pos": [0.0, 1.21, -0.4],
                         "quat": [0, math.sin(a / 2), 0, math.cos(a / 2)]})
        for s9 in run9 * 3:
            st = t9.step(m_raw, s9, None, active)
            if st.q is not None:
                t9.accepted(st)
        check("rotation on, wrist unchecked: wrist holds",
              np.allclose(t9.q_cmd[3:], q_start[3:]), t9.detail)

    # Still moving (on its way to the ready pose): do not anchor.
    t10 = T()
    s = t10.step(model, {**hand0, "clutch": True}, list(READY), active, busy=True)
    check("arm still moving: will not start", not t10.engaged, s.status)

    # Speed budget: samples 0.1 s apart at feed 0.6 and 60 deg/s allow
    # 1.3 * 36 * 0.1 = 4.7 deg per sample, however fast the hand goes.
    t11 = Teleop()
    clock = [0.0]
    t11.clock = lambda: clock[0]
    t11.step(model, {**hand0, "clutch": True}, list(READY), active)
    big11 = 0.0
    for k in range(1, 8):
        clock[0] += 0.1
        st = t11.step(model, {**hand0, "clutch": True, "pos": [0.0, 1.2 + 0.03 * k, -0.4]},
                      None, active)
        if st.q is not None:
            big11 = max(big11, float(np.max(np.abs(np.asarray(st.q) - t11.q_cmd))))
            t11.accepted(st)
    check("targets never outrun the arm", 4.0 < big11 <= 4.69, f"max {big11:.2f} deg per 0.1 s")

    # VR twin: absolute target in the arm's frame. 50 mm up lands 50 mm up;
    # far above the reach waits at the edge without rocking; letting go stops.
    t12 = T()
    p12 = model.fk(list(READY)).tcp[:3, 3]
    t12.track_to(model, p12, True, list(READY), active)
    for _ in range(15):
        st = t12.track_to(model, p12 + [0, 0, 50], True, None, active)
        if st.q is not None:
            t12.accepted(st)
    d12 = model.fk(t12.q_cmd).tcp[:3, 3] - p12
    check("twin: target 50 mm up -> tool 50 mm up", np.allclose(d12, [0, 0, 50], atol=2), str(d12.round(1)))
    seq12 = []
    for _ in range(30):
        st = t12.track_to(model, p12 + [0, 0, 400], True, None, active)
        if st.q is not None:
            t12.accepted(st)
        seq12.append(t12.q_cmd[1:3].copy())
    d = np.diff(np.array(seq12[10:]), axis=0)
    rock = int(np.sum((d[1:] * d[:-1] < -1e-6) & (np.abs(d[1:]) > 0.05)))
    check("twin: target far above -> edge, no rocking", t12.status == "edge of reach" and rock == 0,
          f"{t12.status}, {rock} reversals")
    st = t12.track_to(model, None, False, None, active)
    check("twin: let go -> released", not t12.engaged and st.q is None, st.status)
    t13 = T()
    off = np.array([0.0, -200.0, 370.0])                 # what the headset run had: ball far from the tool
    t13.track_to(model, p12 + off, True, list(READY), active)
    for _ in range(15):
        st = t13.track_to(model, p12 + off + [0, 0, -40], True, None, active)
        if st.q is not None:
            t13.accepted(st)
    d13 = model.fk(t13.q_cmd).tcp[:3, 3] - p12
    check("twin: ball off the tool -> no jump, moves by the drag", np.allclose(d13, [0, 0, -40], atol=2),
          str(d13.round(1)))

    # VR twin, six joints: the hand turns 25 deg while the ball stays put ->
    # the tool turns 25 deg the same way, the tip stays where it was.
    def rz(deg):
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    def rx(deg):
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])
    Rh0 = rx(30) @ rz(-40)                                # any starting hand orientation
    for name, turn in (("about z", rz(25)), ("about x", rx(25))):
        t14 = T()
        R0 = model.fk(list(READY)).tcp[:3, :3]
        t14.track_to(model, p12, True, list(READY), active, hand_rot=Rh0.tolist())
        for _ in range(40):
            st = t14.track_to(model, p12, True, None, active, hand_rot=(turn @ Rh0).tolist())
            if st.q is not None:
                t14.accepted(st)
        T14 = model.fk(t14.q_cmd).tcp
        err = math.degrees(float(np.linalg.norm(rot_error(turn @ R0, T14[:3, :3]))))
        moved = float(np.linalg.norm(T14[:3, 3] - p12))
        wrist = float(np.max(np.abs(t14.q_cmd[3:6] - np.asarray(READY[3:6], float))))
        check(f"twin: hand turned 25 deg {name} -> tool turned (wrist moves)",
              err < 3.0 and moved < 5.0 and wrist > 5.0,
              f"rot err {err:.1f} deg, tip moved {moved:.1f} mm, wrist {wrist:.0f} deg")
    t15 = T()
    t15.track_to(model, p12, True, list(READY), active)
    for _ in range(10):
        st = t15.track_to(model, p12 + [0, 0, 30], True, None, active)
        if st.q is not None:
            t15.accepted(st)
    check("twin: no hand rotation sent -> wrist holds",
          np.allclose(t15.q_cmd[3:6], np.asarray(READY[3:6], float)), str(t15.q_cmd[3:6].round(2)))
    print("teleop self-test", "passed" if ok else "FAILED")
    return ok


if __name__ == "__main__":
    raise SystemExit(0 if self_test() else 1)
