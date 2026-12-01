"""Skills: what a skill_id does, as a list of plain steps, and the executor that runs them against the sim.

A skill never adds FSM states: its steps are grouped by phase (APPROACH, ACTION, VERIFY, RETREAT). The same step
list is (1) dry-run by the shield with nominal kinematics before the skill is accepted, and (2) executed, with every
move re-checked, every result verified from sensors, and custody watched while a part is held.

Steps (tuples):
  ("phase", STATE)
  ("grip", arm, "open"|"close", force_n)
  ("pose", arm, pos, yaw_deg, speed 0-1)            joint move ending at a tool-down pose
  ("line", arm, pos, yaw_deg, speed m/s)            straight-line tcp move
  ("joint", arm, q_rad, speed 0-1)
  ("together", {arm: ("pose"|"line", pos, yaw)}, speed)
  ("move_part", part, pos, yaw_deg, speed m/s, holders)
  ("payload", arm, kg) / ("soft", arm, enabled, stiffness)
  ("custody", arm, {"width": m, "force": N} | None)
  ("verify_grasp", arm, width_m, force_n)   ("verify_weight", arms, kg_total)   ("verify_release", arm)
  ("verify_presence", station, expected_bool)
  ("zone_exit", arm)                         zones this arm holds are released when the skill completes OK
"""
from __future__ import annotations

import math
import time

import numpy as np

from twoarm import robot as R
from twoarm import scene as TS

from ..engine import fsm as F
from . import kin
from .adapter import SimRefused

GRIPPER_KG = 2.0
TRANSIT_Z = 1.10
ABOVE = 0.18
CUP_OFF = TS.CUP_FACE_BEYOND_TCP        # the extended cup's face is this far beyond the tcp (0.035 m)
SEAL_BAR = -0.50                        # a seal is verified at this vacuum ...
HOLD_BAR = -0.40                        # ... and custody is lost above this
VAC_SPEED = 0.4                         # joint-move speed fraction while a part hangs on one cup


class SkillFail(Exception):
    def __init__(self, code, detail=None):
        super().__init__(f"{code}: {detail}")
        self.code, self.detail = code, detail or {}


# ------------------------------------------------------------------ step builders
def _part_h(p):
    return p["size"][2]


def pick_steps(arm, p, dx, park, force=500.0):
    g = [p["pos"][0] + dx, p["pos"][1], p["pos"][2]]
    return [
        ("phase", F.APPROACH),
        ("grip", arm, "open", None),
        ("pose", arm, [g[0], g[1], TRANSIT_Z], 0.0, 0.6),
        ("line", arm, g, 0.0, 0.25),
        ("phase", F.ACTION),
        ("grip", arm, "close", force),
        ("phase", F.VERIFY),
        ("verify_grasp", arm, p["size"][1], force),
        ("payload", arm, p["mass"]),
        ("custody", arm, {"width": p["size"][1], "force": force}),
        ("line", arm, [g[0], g[1], g[2] + 0.03], 0.0, 0.1),
        ("verify_weight", [arm], GRIPPER_KG + p["mass"]),
        ("phase", F.RETREAT),
        ("line", arm, [g[0], g[1], TRANSIT_Z], 0.0, 0.3),
        ("pose", arm, park, 0.0, 0.6),
        ("zone_exit", arm),
    ]


def place_steps(arm, p, target, station, park):
    dx = (p.get("grasp") or {}).get("dx", 0.0)
    g = [target[0] + dx, target[1], target[2] + 0.004]
    return [
        ("phase", F.APPROACH),
        ("pose", arm, [g[0], g[1], TRANSIT_Z], 0.0, 0.5),
        ("verify_clear", station),                              # the sensor must agree the station is empty
        ("line", arm, g, 0.0, 0.15),
        ("phase", F.ACTION),
        ("custody", arm, None),
        ("grip", arm, "open", None),
        ("phase", F.VERIFY),
        ("verify_release", arm),
        ("payload", arm, 0.0),
        ("verify_presence", station, True),
        ("phase", F.RETREAT),
        ("line", arm, [g[0], g[1], TRANSIT_Z], 0.0, 0.3),
        ("pose", arm, park, 0.0, 0.6),
        ("zone_exit", arm),
    ]


def vac_pick_steps(arm, p, park):
    """Suction on the part's top face over its centre of mass (one cup cannot take a moment)."""
    top = p["pos"][2] + _part_h(p) / 2
    g = [p["pos"][0], p["pos"][1], top + CUP_OFF - 0.004]          # 4 mm into the face: the cup's slide gives
    return [
        ("phase", F.APPROACH),
        ("vacuum", arm, "extend"),                               # a vacuum tool: no jaws to open
        ("pose", arm, [g[0], g[1], TRANSIT_Z], 0.0, 0.6),
        ("line", arm, g, 0.0, 0.1),
        ("phase", F.ACTION),
        ("vacuum", arm, "on"),
        ("phase", F.VERIFY),
        ("verify_vacuum", arm, SEAL_BAR),
        ("payload", arm, p["mass"]),
        ("custody", arm, {"tool": "vacuum", "min_bar": HOLD_BAR}),
        ("line", arm, [g[0], g[1], g[2] + 0.03], 0.0, 0.1),
        ("verify_weight", [arm], GRIPPER_KG + p["mass"]),
        ("phase", F.RETREAT),
        ("line", arm, [g[0], g[1], TRANSIT_Z], 0.0, 0.3),
        ("pose", arm, park, 0.0, VAC_SPEED),
        ("zone_exit", arm),
    ]


def vac_place_steps(arm, p, target, station, park):
    g = [target[0], target[1], target[2] + _part_h(p) / 2 + CUP_OFF + 0.003]
    return [
        ("phase", F.APPROACH),
        ("pose", arm, [g[0], g[1], TRANSIT_Z], 0.0, VAC_SPEED),
        ("verify_clear", station),
        ("line", arm, g, 0.0, 0.12),
        ("phase", F.ACTION),
        ("custody", arm, None),
        ("vacuum", arm, "off"),
        ("await_vent", arm),
        ("phase", F.VERIFY),
        ("verify_release", arm),
        ("payload", arm, 0.0),
        ("verify_presence", station, True),
        ("phase", F.RETREAT),
        ("line", arm, [g[0], g[1], TRANSIT_Z], 0.0, 0.3),
        ("vacuum", arm, "retract"),
        ("pose", arm, park, 0.0, 0.6),
        ("zone_exit", arm),
    ]


def first_empty_slot(tooling, arm):
    free = [s for s, t in sorted(tooling.get("slots", {}).items()) if s.startswith(f"rack_{arm}/") and not t]
    return free[0] if free else None


def tool_change_steps(arm, old, new, sup):
    """Put the fitted tool back in its own rack slot, take the new one from its slot (docked, hand empty)."""
    tooling = (sup.adapter.io() or {}).get("tooling") or {}
    docks = tooling.get("docks", {})
    put = first_empty_slot(tooling, arm)
    d0, d1 = docks[put], docks[new["slot"]]
    up = lambda d: [d[0], d[1], d[2] + 0.15]
    base = kin.BASE[arm][:3, 3]                       # via point: tool pulled in over the arm's own base, high,
    fwd = kin.BASE[arm][:3, 0]                        # so the swing to the rack stays out of every shared zone
    via = [float(base[0] + 0.55 * fwd[0]), float(base[1] + 0.55 * fwd[1]), 1.30]
    steps = [("phase", F.APPROACH)]
    cat = tooling.get("catalog", {}).get(old["tool"], {})
    if cat.get("cup") or cat.get("nozzle"):
        steps.append(("vacuum", arm, "retract"))
    steps += [
        ("pose", arm, via, 0.0, 0.5),
        ("pose", arm, up(d0), 0.0, 0.5),
        ("line", arm, d0, 0.0, 0.08),
        ("phase", F.ACTION),
        ("tool", arm, "release", put),
        ("line", arm, up(d0), 0.0, 0.2),
        ("line", arm, up(d1), 0.0, 0.3),
        ("line", arm, d1, 0.0, 0.08),
        ("tool", arm, "lock", new["slot"]),
        ("phase", F.VERIFY),
        ("verify_tool", arm, new["tool"]),
        ("phase", F.RETREAT),
        ("line", arm, up(d1), 0.0, 0.2),
        ("pose", arm, via, 0.0, 0.5),
        ("pose", arm, sup.parks[arm], 0.0, 0.5),
    ]
    return steps


def home_steps(arm):
    return [("phase", F.APPROACH), ("joint", arm, R.HOME.tolist(), 0.5), ("phase", F.RETREAT)]


def move_to_steps(arm, pos, yaw=0.0, speed=0.5):
    return [("phase", F.APPROACH), ("pose", arm, list(pos), yaw, speed), ("phase", F.RETREAT)]


def sync_grasp_steps(p, dx_a=-0.45, dx_b=0.45, force=500.0):
    c = p["pos"]
    ga, gb = [c[0] + dx_a, c[1], c[2]], [c[0] + dx_b, c[1], c[2]]
    half = p["mass"] / 2
    return [
        ("phase", F.APPROACH),
        ("grip", "a", "open", None), ("grip", "b", "open", None),
        ("together", {"a": ("pose", [ga[0], ga[1], 0.95], 0.0), "b": ("pose", [gb[0], gb[1], 0.95], 0.0)}, 0.5),
        ("together", {"a": ("line", ga, 0.0), "b": ("line", gb, 0.0)}, 0.5),
        ("phase", F.ACTION),
        ("grip", "a", "close", force), ("grip", "b", "close", force),
        ("phase", F.VERIFY),
        ("verify_grasp", "a", p["size"][1], force), ("verify_grasp", "b", p["size"][1], force),
        ("payload", "a", half), ("payload", "b", half),
        ("custody", "a", {"width": p["size"][1], "force": force}),
        ("custody", "b", {"width": p["size"][1], "force": force}),
    ]


def sync_carry_steps(p, route, follower_soft=True, station=None):
    steps = [("phase", F.APPROACH)]
    if follower_soft:
        steps.append(("soft", "b", True, 0.1))
    steps.append(("phase", F.ACTION))
    for i, (pos, yaw) in enumerate(route):
        if station and i == len(route) - 1:
            steps.append(("verify_clear", station))             # before the last descent onto the station
        steps.append(("move_part", p["part"], pos, yaw, 0.3, ["a", "b"]))
    steps += [("phase", F.VERIFY), ("verify_weight", ["a", "b"], 2 * GRIPPER_KG + p["mass"])]
    return steps


def sync_release_steps(p, station, parks):
    return [
        ("phase", F.APPROACH),                                  # already there: the carry ended on the stand
        ("phase", F.ACTION),
        ("custody", "a", None), ("custody", "b", None),
        ("grip", "a", "open", None), ("grip", "b", "open", None),
        ("phase", F.VERIFY),
        ("verify_release", "a"), ("verify_release", "b"),
        ("payload", "a", 0.0), ("payload", "b", 0.0),
        ("soft", "b", False, 1.0),
        ("verify_presence", station, True),
        ("phase", F.RETREAT),
        ("together", {"a": ("line", None, 0.0), "b": ("line", None, 0.0)}, 0.5),     # straight up, filled in below
        ("together", {"a": ("pose", parks["a"], 0.0), "b": ("pose", parks["b"], 0.0)}, 0.5),
        ("zone_exit", "a"), ("zone_exit", "b"),
    ]


# ------------------------------------------------------------------ dry run (shield)
def dry_run(steps, q_now: dict, zones: dict, allowed: dict, part_pos=None):
    """Walk the steps with nominal kinematics. allowed: arm -> set of zones it may be in (held + granted).
    Returns None if fine, else (reason, detail). Unreachable -> UNREACHABLE; a sampled point in a zone the arm does
    not hold -> ZONE_NOT_HELD."""
    q = {a: np.array(v, float) for a, v in q_now.items()}
    allow = {a: set(s) for a, s in allowed.items()}
    part = None if part_pos is None else np.array(part_pos, float)

    def check(arm, pts):
        hit = kin.zone_hits(pts, zones, allow[arm])
        if hit:
            return "ZONE_NOT_HELD", {"arm": arm, "zones": hit}

    try:
        for s in steps:
            k = s[0]
            if k == "pose":
                _, arm, pos, yaw, _sp = s
                pts, q[arm] = kin.sweep_joint(arm, q[arm], kin.ik_near(arm, kin.tool_down_T(pos, yaw), q[arm]))
                r = check(arm, pts)
            elif k == "line":
                _, arm, pos, yaw, _sp = s
                pts, q[arm] = kin.sweep_line(arm, q[arm], kin.tool_down_T(pos, yaw))
                r = check(arm, pts)
            elif k == "joint":
                pts, q[s[1]] = kin.sweep_joint(s[1], q[s[1]], np.array(s[2], float))
                r = check(s[1], pts)
            elif k == "together":
                r = None
                for arm, (kind, pos, yaw) in s[1].items():
                    if pos is None:
                        T = kin.tcp_world(arm, q[arm])
                        pos = [T[0, 3], T[1, 3], 0.95]
                    T1 = kin.tool_down_T(pos, yaw)
                    if kind == "pose":
                        pts, q[arm] = kin.sweep_joint(arm, q[arm], kin.ik_near(arm, T1, q[arm]))
                    else:
                        pts, q[arm] = kin.sweep_line(arm, q[arm], T1)
                    r = r or check(arm, pts)
            elif k == "move_part":
                _, _name, pos, yaw, _sp, holders = s
                if part is None:
                    part = np.mean([kin.tcp_world(h, q[h])[:3, 3] for h in holders], axis=0)
                P0 = R.T_of(np.eye(3), part)
                P1 = R.T_of(R.rz(math.radians(yaw)), pos)
                r = None
                for h in holders:
                    T1 = P1 @ R.inv(P0) @ kin.tcp_world(h, q[h])
                    pts, q[h] = kin.sweep_line(h, q[h], T1)
                    r = r or check(h, pts)
                part = np.array(pos, float)
            elif k in ("intercept_hover", "seam_guess"):          # a dynamic step: checked at its predicted pose
                arm, pos = s[1], s[-1]
                pts, q[arm] = kin.sweep_joint(arm, q[arm], kin.ik_near(arm, kin.tool_down_T(pos, 0.0), q[arm]))
                r = check(arm, pts)
            elif k == "zone_exit":
                r = None
            else:
                r = None
            if r:
                return r
    except kin.Unreachable as e:
        return "UNREACHABLE", {"message": str(e)}
    return None


# ------------------------------------------------------------------ executor
class Executor:
    """Runs one skill's steps for its arm(s). `sup` is the Supervisor (for phases, abort flag, zones, sensors)."""

    def __init__(self, sup, run_id, arms, steps):
        self.sup, self.run_id, self.arms, self.steps = sup, run_id, arms, steps
        self.ad = sup.adapter
        self.custody = {a: None for a in arms}
        self.evidence = {}
        self.part_pos = None

    # -------------------------------------------------- plumbing
    def _sensors(self):
        s = self.ad.sensors()
        if s is None:
            raise SkillFail("NO_SENSORS")
        return s

    def _abort_check(self):
        if self.sup.suspended:
            raise SkillFail("SUSPENDED", {"reason": self.sup.suspend_reason})

    def _watch(self, s):
        """Arm health and custody, on every poll."""
        for a in self.arms:
            st = s["arms"][a]
            if st["status"] == "fault" or st.get("fault"):
                raise SkillFail("ARM_FAULT", {"arm": a, "fault": st.get("fault")})
            c = self.custody.get(a)
            if c and c.get("tool") == "process":
                pr = st.get("process") or {}
                lo, hi = c["standoff_mm"]
                so = pr.get("standoff_mm")
                if pr.get("pressure_bar", 0.0) < c["min_bar"] or so is None or not (lo <= so <= hi):
                    prog = self._seam_progress(a)
                    self.sup.emit("EVT_PROCESS_PAUSE", arm=a, pressure_bar=pr.get("pressure_bar"), standoff_mm=so,
                                  progress=round(prog, 3))
                    raise SkillFail("PROCESS_PAUSE", {"arm": a, "pressure_bar": pr.get("pressure_bar"),
                                                      "standoff_mm": so, "progress": prog})
            elif c and c.get("tool") == "vacuum":
                pbar = (st.get("vacuum") or {}).get("pressure_bar", 0.0)
                if pbar > c["min_bar"]:
                    self.sup.emit("EVT_CUSTODY_LOST", arm=a, pressure_bar=pbar)
                    raise SkillFail("CUSTODY_LOST", {"arm": a, "tool": "vacuum", "pressure_bar": pbar})
            elif c and self._switches(a, st):
                ri = (st.get("signals") or {}).get("RI", {})
                if not ri.get("RI[3]") or ri.get("RI[2]"):
                    self.sup.emit("EVT_CUSTODY_LOST", arm=a, RI3=ri.get("RI[3]"), RI2=ri.get("RI[2]"))
                    raise SkillFail("CUSTODY_LOST", {"arm": a, "RI[3] part": ri.get("RI[3]"), "RI[2] closed_empty": ri.get("RI[2]")})
            elif c:
                g = st["gripper"]
                if g["squeeze_n"] < 0.5 * c["force"] or not (c["width"] - 0.008 <= g["width"] <= c["width"] + 0.006):
                    self.sup.emit("EVT_CUSTODY_LOST", arm=a, width=round(g["width"], 4), squeeze_n=g["squeeze_n"])
                    raise SkillFail("CUSTODY_LOST", {"arm": a, "width": g["width"], "squeeze_n": g["squeeze_n"]})

    def _send(self, path, **body):
        self._abort_check()
        try:
            return self.ad.cmd(path, **body)
        except SimRefused as e:
            raise SkillFail("SIM_REFUSED", {"path": path, "error": e.body.get("error"),
                                            "message": e.body.get("message")}) from None

    def _await_moves(self, ids: dict, duration: float):
        """Done when the controller reports every move done. Also done -- and recorded as evidence -- when the
        commanded motion is exhausted and every tool has stood still for 0.5 s without reaching its command: the
        part is pressing on a fixture that is a few mm off from where the controller believes (a guarded touch-down)."""
        start = time.monotonic()
        end = start + 3 * duration + 5.0
        still_since = None
        time.sleep(0.03)
        while True:
            self._abort_check()
            s = self._sensors()
            self._watch(s)
            arms = s["arms"]
            if all(arms[a]["last_done_id"] >= i and arms[a]["status"] != "moving" for a, i in ids.items()):
                return
            exhausted = time.monotonic() - start > duration and all(
                arms[a].get("queued_s", 1.0) <= 1e-6 and arms[a]["tcp_speed"] < 0.002 for a in ids)
            if exhausted:
                still_since = still_since or time.monotonic()
                if time.monotonic() - still_since >= 0.5:
                    self.evidence.setdefault("settled_in_contact", []).append(
                        {a: {"following_error_deg": max(abs(v) for v in arms[a].get("following_error_deg", [0]))}
                         for a in ids})
                    return
            else:
                still_since = None
            if time.monotonic() > end:
                raise SkillFail("MOVE_TIMEOUT", {"ids": ids, "status": {a: arms[a]["status"] for a in ids}})
            time.sleep(0.02)

    def _await_grip(self, arm, target, duration):
        """Done when the jaws reach the target, or have MOVED and then stopped (closed on a part). Not before they
        have moved: the valve lags and the jaw drive may first have to wind back from its last command (the
        simulator's `duration` covers both), and with sensor noise 'not moving yet' looks like 'stopped'."""
        t0 = time.monotonic()
        end = t0 + duration + 2.0
        s = self._sensors()
        w0 = s["arms"][arm]["gripper"]["width"]
        last, still, moved = None, 0.0, False
        time.sleep(0.05)
        while time.monotonic() < end:
            self._abort_check()
            s = self._sensors()
            self._watch(s)
            w = s["arms"][arm]["gripper"]["width"]
            if abs(w - target) < 0.0015:
                return
            moved = moved or abs(w - w0) > 0.002
            if moved and last is not None and abs(w - last) < 0.0004:
                still += 0.03
                if still >= 0.2:
                    return                                  # moved, then stopped on something
            else:
                still = 0.0
            last = w
            time.sleep(0.03)
        if not moved and abs(w0 - target) < 0.0015:
            return
        raise SkillFail("GRIPPER_TIMEOUT", {"arm": arm, "width": w, "target": target, "moved": moved})

    def _switches(self, arm, st=None):
        """Does arm's fitted tool sense its jaws by switches only (pneumatic)? Then width is not a sensor."""
        st = st or self._sensors()["arms"][arm]
        return st.get("tool") == "pneumatic"

    @staticmethod
    def _ri(s, arm):
        return ((s["arms"][arm].get("signals") or {}).get("RI")) or {}

    def _poll(self, pred, timeout, code, detail):
        """Wait (watching health and custody) until pred(sensors) holds; SkillFail(code) after timeout s."""
        end = time.monotonic() + timeout
        while True:
            self._abort_check()
            s = self._sensors()
            self._watch(s)
            if pred(s):
                return s
            if time.monotonic() > end:
                v = s["arms"].get(detail.get("arm"), {}).get("vacuum")
                raise SkillFail(code, {**detail, "vacuum": v})
            time.sleep(0.02)

    def _speed_cap(self, arm, speed, line=False):
        """A part hanging on one suction cup limits how fast the arm may move, whatever skill asked."""
        c = self.custody.get(arm)
        if c and c.get("tool") == "vacuum":
            cap = 0.3 if line else VAC_SPEED
            if speed > cap:
                self.evidence.setdefault("speed_capped", []).append({"arm": arm, "asked": speed, "used": cap})
                return cap
        return speed

    def _recheck(self, arm, step):
        """Defense in depth: re-dry-run this one move from where the arm is now."""
        s = self._sensors()
        r = dry_run([step], {arm: s["arms"][arm]["joints_cmd"]}, self.sup.zones, {arm: self.sup.allowed_zones(arm, self.run_id)})
        if r:
            raise SkillFail(r[0], r[1])

    # -------------------------------------------------- run
    def run(self):
        for step in self.steps:
            self._abort_check()
            k = step[0]
            if k == "phase":
                self.sup.set_phase(self.run_id, step[1])
            elif k == "grip":
                _, arm, action, force = step
                if self._switches(arm):                     # pneumatic jaws: FANUC-style outputs, switch inputs
                    bar = 6.0 * min(1.0, (force or 500.0) / 500.0)
                    self._send(f"/api/arm/{arm}/io", set={"AO[1]": round(bar, 3), "RO[1]" if action == "close" else "RO[2]": True})
                    want = (lambda ri: ri["RI[3]"] or ri["RI[2]"]) if action == "close" else (lambda ri: ri["RI[1]"])
                    self._poll(lambda s: want(self._ri(s, arm)), 2.0, "GRIPPER_TIMEOUT", {"arm": arm, "action": action})
                else:
                    body = {"action": action}
                    if force:
                        body["force"] = force
                    r = self._send(f"/api/arm/{arm}/gripper", **body)
                    self._await_grip(arm, r["target"], r.get("duration", 1.0))
            elif k == "pose":
                _, arm, pos, yaw, sp = step
                sp = self._speed_cap(arm, sp)
                self._recheck(arm, step)
                r = self._send(f"/api/arm/{arm}/move_pose", pos=pos, tool_down=yaw, speed=sp)
                self._await_moves({arm: r["id"]}, r["duration"])
            elif k == "line":
                _, arm, pos, yaw, sp = step
                sp = self._speed_cap(arm, sp, line=True)
                self._recheck(arm, step)
                r = self._send(f"/api/arm/{arm}/move_line", pos=pos, tool_down=yaw, speed=sp)
                self._await_moves({arm: r["id"]}, r["duration"])
            elif k == "joint":
                _, arm, q, sp = step
                sp = self._speed_cap(arm, sp)
                self._recheck(arm, step)
                r = self._send(f"/api/arm/{arm}/move_joint", joints=q, speed=sp)
                self._await_moves({arm: r["id"]}, r["duration"])
            elif k == "together":
                s = self._sensors()
                body = {}
                for arm, (kind, pos, yaw) in step[1].items():
                    if pos is None:
                        p = s["arms"][arm]["tcp"]["world"]["pos"]
                        pos = [p[0], p[1], 0.95]
                    body[arm] = {"type": kind, "pos": pos, "tool_down": yaw}
                r = self._send("/api/together/move", speed=step[2], **body)
                self._await_moves({a: m["id"] for a, m in r["moves"].items()}, max(m["duration"] for m in r["moves"].values()))
            elif k == "move_part":
                _, part, pos, yaw, sp, _holders = step
                r = self._send("/api/together/move_part", part=part, pos=pos, yaw_deg=yaw, speed=sp)
                self._await_moves({a: m["id"] for a, m in r["moves"].items()}, max(m["duration"] for m in r["moves"].values()))
                self.part_pos = pos
            elif k == "payload":
                self._send(f"/api/arm/{step[1]}/payload", mass=step[2])
            elif k == "vacuum":
                _, arm, action = step
                self._send(f"/api/arm/{arm}/vacuum", action=action)
                if action in ("extend", "retract"):
                    key = "cup_extended" if action == "extend" else "cup_retracted"
                    self._poll(lambda s: (s["arms"][arm].get("vacuum") or {}).get(key), 2.0, "CUP_NOT_IN_POSITION",
                               {"arm": arm, "want": action})
            elif k == "verify_vacuum":
                _, arm, bar = step
                got = self._poll(lambda s: (s["arms"][arm].get("vacuum") or {}).get("pressure_bar", 0.0) <= bar, 1.2,
                                 "VACUUM_NOT_VERIFIED", {"arm": arm, "want_bar": bar})
                self.evidence[f"seal_{arm}"] = {"pressure_bar": got["arms"][arm]["vacuum"]["pressure_bar"], "ok": True}
            elif k == "await_vent":
                self._poll(lambda s: (s["arms"][step[1]].get("vacuum") or {}).get("pressure_bar", 0.0) > -0.05, 1.5,
                           "VACUUM_NOT_VENTED", {"arm": step[1]})
            elif k == "soft":
                self._send(f"/api/arm/{step[1]}/soft_float", enabled=step[2], stiffness=step[3])
            elif k == "custody":
                self.custody[step[1]] = step[2]
            elif k == "verify_grasp" and self._switches(step[1]):
                arm = step[1]                                # pneumatic: part-gripped switch on, closed-empty off
                end = time.monotonic() + 1.0
                while True:
                    ri = self._ri(self._sensors(), arm)
                    ok = ri["RI[3]"] and not ri["RI[2]"]
                    if ok or time.monotonic() > end:
                        break
                    time.sleep(0.03)
                self.evidence[f"grasp_{arm}"] = {"RI[3] part": ri["RI[3]"], "RI[2] closed_empty": ri["RI[2]"], "ok": ok}
                if not ok:
                    raise SkillFail("GRASP_NOT_VERIFIED", self.evidence[f"grasp_{arm}"])
            elif k == "verify_grasp":
                _, arm, w, force = step
                end = time.monotonic() + 1.0                 # the jaw force builds after the jaws stop ("force reached")
                while True:
                    g = self._sensors()["arms"][arm]["gripper"]
                    ok_w = w - 0.006 <= g["width"] <= w + 0.004
                    ok_f = g["squeeze_n"] >= 0.5 * force
                    if (ok_w and ok_f) or time.monotonic() > end:
                        break
                    time.sleep(0.03)
                self.evidence[f"grasp_{arm}"] = {"width": round(g["width"], 4), "squeeze_n": g["squeeze_n"],
                                                 "expect_width": w, "ok": ok_w and ok_f}
                if not (ok_w and ok_f):
                    raise SkillFail("GRASP_NOT_VERIFIED", self.evidence[f"grasp_{arm}"])
            elif k == "verify_weight":
                _, arms, kg = step
                time.sleep(0.3)                                  # let the wrist reading settle after the lift
                s = self._sensors()
                got = sum(s["arms"][a]["load_kg"] for a in arms)
                tol = max(0.6, 0.15 * kg)
                self.evidence["weight"] = {"arms": arms, "load_kg": round(got, 2), "expect_kg": round(kg, 2),
                                           "tol": round(tol, 2), "ok": abs(got - kg) <= tol}
                if abs(got - kg) > tol:
                    raise SkillFail("WEIGHT_NOT_VERIFIED", self.evidence["weight"])
            elif k == "verify_release":
                time.sleep(0.25)
                s = self._sensors()
                got = s["arms"][step[1]]["load_kg"]
                self.evidence[f"release_{step[1]}"] = {"load_kg": round(got, 2), "ok": abs(got - GRIPPER_KG) <= 0.6}
                if abs(got - GRIPPER_KG) > 0.6:
                    raise SkillFail("PLACE_NOT_VERIFIED", self.evidence[f"release_{step[1]}"])
            elif k == "verify_presence":
                _, station, want = step
                end = time.monotonic() + 1.5
                while True:
                    v = self.sup.vio.read().get(station)
                    if v == want:
                        self.evidence[f"presence_{station}"] = {"virtual": self.sup.vio.virtual, "present": v, "ok": True}
                        break
                    if time.monotonic() > end:
                        self.evidence[f"presence_{station}"] = {"virtual": self.sup.vio.virtual, "present": v, "ok": False}
                        raise SkillFail("PLACE_NOT_VERIFIED", self.evidence[f"presence_{station}"])
                    time.sleep(0.05)
            elif k == "verify_clear":
                time.sleep(self.sup.vio.delay_s + 0.05)
                v = self.sup.vio.read().get(step[1])
                self.evidence[f"clear_{step[1]}"] = {"virtual": self.sup.vio.virtual, "present": v, "ok": not v}
                if v:
                    raise SkillFail("STATION_OCCUPIED", {"station": step[1], "virtual_presence": True})
            elif k == "lift":
                _, arm, dz, sp = step
                p = self._sensors()["arms"][arm]["tcp"]["world"]["pos"]
                for attempt in range(4):                    # a neighbour pressing on the part clears in a moment
                    try:
                        r = self._send(f"/api/arm/{arm}/move_line", pos=[p[0], p[1], p[2] + dz], tool_down=0.0,
                                       speed=self._speed_cap(arm, sp, line=True))
                        break
                    except SkillFail as e:
                        if e.detail.get("error") != "collision" or attempt == 3:
                            raise
                        self.evidence.setdefault("lift_retries", 0)
                        self.evidence["lift_retries"] += 1
                        time.sleep(0.15)
                self._await_moves({arm: r["id"]}, r["duration"])
            elif k == "intercept_hover":
                self._intercept_hover(step[1], step[2])
            elif k == "intercept_descend":
                self._intercept_descend(step[1], step[2])
            elif k == "tool":
                _, arm, action, slot = step
                self._send(f"/api/arm/{arm}/tool", action=action, slot=slot)
                if action == "release":
                    self.evidence["tool_change"] = {"put": slot}
                want = None if action == "release" else ((self.ad.io() or {}).get("tooling") or {}).get("slots", {}).get(slot)
                self._poll(lambda s: (((self.ad.io() or {}).get("tooling") or {}).get("fitted") or {}).get(arm, "?") == want,
                           2.0, "TOOL_NOT_" + ("RELEASED" if action == "release" else "LOCKED"), {"arm": arm, "slot": slot})
            elif k == "verify_tool":
                got = (((self.ad.io() or {}).get("tooling") or {}).get("fitted") or {}).get(step[1])
                self.evidence["tool"] = {"arm": step[1], "fitted": got, "want": step[2], "ok": got == step[2]}
                if got != step[2]:
                    raise SkillFail("TOOL_NOT_VERIFIED", self.evidence["tool"])
            elif k == "belt_hold":
                self.sup.belt_hold(self.run_id, step[1])
            elif k == "dispense_seam":
                self._dispense_seam(*step[1:6])
            elif k == "zone_exit":
                self.sup.zone_exit(self.run_id, step[1])
        return {"evidence": self.evidence, "part_pos": self.part_pos}

    # -------------------------------------------------- S3: intercept a part on the moving belt (belt-frame prediction)
    HOVER_AHEAD_S = 2.2          # aim the hover where the part will be this far ahead
    HOVER_DZ = 0.08              # hover this high above the contact height
    DESCENT_LEAD_S = 0.50        # start the descent when the part is this long upstream of the hover point

    def _predict(self, pid, ahead):
        p = self.sup.s3_predict(pid, ahead)
        if p is None:
            raise SkillFail("TRACK_LOST", {"part": pid})
        return p

    def _stage_out(self, arm):
        """Abort an intercept cleanly: let go of anything the cup may have caught (it must stay on the belt, where
        the ledger has it), then leave the shared belt zone to this arm's stage point."""
        try:
            self.sup.belt_hold(self.run_id, False)
            if (self._sensors()["arms"][arm].get("vacuum") or {}).get("on") and self._sensors()["arms"][arm].get("tool") == "vacuum":
                self.ad.cmd(f"/api/arm/{arm}/vacuum", action="off")
                end = time.monotonic() + 1.0
                while time.monotonic() < end and (self._sensors()["arms"][arm].get("vacuum") or {}).get("pressure_bar", 0) < -0.05:
                    time.sleep(0.03)
                time.sleep(0.2)
        except Exception:
            pass
        try:
            r = self.ad.cmd(f"/api/arm/{arm}/move_pose", pos=self.sup.belt_cfg("stage")[arm], tool_down=0.0, speed=0.6)
            self._await_moves({arm: r["id"]}, r["duration"])
            self.sup.zone_exit(self.run_id, arm)
        except Exception:
            pass

    def _intercept_hover(self, arm, pid):
        pos, top = self._predict(pid, self.HOVER_AHEAD_S)
        lo, hi = self.sup.belt_cfg("window")[arm]
        if pos[1] < lo:
            raise SkillFail("INTERCEPT_INFEASIBLE", {"part": pid, "predicted_y": round(pos[1], 3), "window": [lo, hi]})
        self.hover = [pos[0], min(pos[1], hi), top + CUP_OFF + self.HOVER_DZ]     # upstream: wait at the window's edge
        self.contact_z = top + CUP_OFF - 0.004
        r = self._send(f"/api/arm/{arm}/move_pose", pos=self.hover, tool_down=0.0, speed=0.7)
        self._await_moves({arm: r["id"]}, r["duration"])
        self.evidence["intercept"] = {"part": pid, "hover": [round(v, 3) for v in self.hover]}

    def _intercept_descend(self, arm, pid):
        """Wait for the part to come to the hover point, then go down to meet it with the vacuum already on."""
        end = time.monotonic() + 12.0
        last = time.monotonic()
        while True:
            self._abort_check()
            self._watch(self._sensors())
            conv = (self.ad.io() or {}).get("conveyor") or {}
            if conv.get("speed", 1.0) < 0.005:                  # the belt is held (the other arm's pick): the part
                end += time.monotonic() - last                  # is not late, it is waiting with the belt
            last = time.monotonic()
            ahead, _ = self._predict(pid, self.DESCENT_LEAD_S)
            now, _ = self._predict(pid, 0.0)
            if now[1] < self.hover[1] - 0.03:                   # it is already past (belt runs toward -y)
                self._stage_out(arm)
                raise SkillFail("INTERCEPT_MISSED", {"part": pid, "part_y": round(now[1], 3), "hover_y": round(self.hover[1], 3)})
            if ahead[1] <= self.hover[1] + 0.004:
                break
            if time.monotonic() > end:
                self._stage_out(arm)
                raise SkillFail("INTERCEPT_TIMEOUT", {"part": pid})
            time.sleep(0.01)
        self._send(f"/api/arm/{arm}/vacuum", action="on")
        at, _ = self._predict(pid, self.DESCENT_LEAD_S)
        self.sup.belt_hold(self.run_id, True)                  # interlock: the belt waits while the cup is down
        r = self._send(f"/api/arm/{arm}/move_line", pos=[at[0], self.hover[1], self.contact_z], tool_down=0.0, speed=0.2)
        # done the moment the cup seals: a part pinned on a running belt stops the parts behind it
        t0 = time.monotonic()
        end = t0 + r["duration"] + 0.8
        while True:
            self._abort_check()
            s = self._sensors()
            self._watch(s)
            if (s["arms"][arm].get("vacuum") or {}).get("pressure_bar", 0.0) <= SEAL_BAR:
                break
            if time.monotonic() > end:
                self._stage_out(arm)
                raise SkillFail("VACUUM_NOT_VERIFIED", {"part": pid, "vacuum": s["arms"][arm].get("vacuum")})
            time.sleep(0.01)
        self.evidence["intercept"]["seal_after_s"] = round(time.monotonic() - t0, 2)
        now, _ = self._predict(pid, 0.0)
        self.evidence["intercept"]["miss_at_contact_mm"] = round(1000 * float(np.hypot(now[0] - at[0], now[1] - self.hover[1])), 1)

    # -------------------------------------------------- S4: lay one seam on the edge of the held tray facing this arm
    def _seam_progress(self, arm):
        seam = getattr(self, "seam", None)
        if not seam:
            return 0.0
        p0, p1, frm = seam
        tcp = np.array(self._sensors()["arms"][arm]["tcp"]["world"]["pos"][:2])
        d = p1[:2] - p0[:2]
        u = float(np.clip((tcp - p0[:2]) @ d / max(1e-9, d @ d), 0.0, 1.0))
        return round(frm + (1.0 - frm) * u, 4)

    def _dispense_seam(self, arm, holder, side, frm, part):
        W = self.sup.W
        ex = W.extra
        s = self._sensors()
        T = np.array(s["arms"][holder]["tcp"]["world"]["matrix"])
        yaw = math.atan2(T[1, 0], T[0, 0])
        g = part.get("grasp_local", [0.0, 0.0, 0.055])
        origin = T[:3, 3] - np.array([0.0, 0.0, g[2]])          # the held tray hangs level under the tool
        hx, hy, hz = (v / 2 for v in part["size"])
        sx = math.copysign(1.0, float(kin.BASE[arm][0, 3] - origin[0]))   # the processor's side of the part
        nl = sx * np.array([math.cos(-yaw), math.sin(-yaw)])   # the direction to the processor, in the tray's frame
        ins, trim = ex["seam_inset"], ex["seam_trim"]
        if abs(nl[0]) >= abs(nl[1]):
            e = math.copysign(hx - ins, nl[0])
            a0, a1 = np.array([e, -(hy - trim)]), np.array([e, hy - trim])
        else:
            e = math.copysign(hy - ins, nl[1])
            a0, a1 = np.array([-(hx - trim), e]), np.array([hx - trim, e])
        Rz = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
        top = origin[2] + hz
        z = top + ex["standoff"] + CUP_OFF
        w0, w1 = origin[:2] + Rz @ a0, origin[:2] + Rz @ a1
        if w0[1] > w1[1]:
            w0, w1 = w1, w0
        p0 = np.array([w0[0], w0[1], z])
        p1 = np.array([w1[0], w1[1], z])
        start = p0 + frm * (p1 - p0)
        self.seam = (p0, p1, frm)
        length = float(np.linalg.norm(p1 - start))
        self._send(f"/api/arm/{arm}/vacuum", action="extend")
        self._poll(lambda s: (s["arms"][arm].get("vacuum") or {}).get("cup_extended"), 2.0, "NOZZLE_NOT_OUT", {"arm": arm})
        for pos, sp, line in (([start[0], start[1], z + 0.05], 0.5, False), (list(start), 0.05, True)):
            step = ("line" if line else "pose", arm, pos, 0.0, sp)
            self._recheck(arm, step)
            r = self._send(f"/api/arm/{arm}/move_{'line' if line else 'pose'}", pos=pos, tool_down=0.0, speed=sp)
            self._await_moves({arm: r["id"]}, r["duration"])
        bead0 = (self.ad.io() or {}).get("dispense", {}).get("bead_len_m", 0.0)
        self._send(f"/api/arm/{arm}/dispense", action="on")
        self._poll(lambda s: (s["arms"][arm].get("process") or {}).get("pressure_bar", 0.0) >= self.sup.process_min_bar(),
                   1.5, "PROCESS_PRESSURE_LOW", {"arm": arm})
        self.custody[arm] = {"tool": "process", "min_bar": self.sup.process_min_bar(), "standoff_mm": (2.0, 12.0)}
        r = self._send(f"/api/arm/{arm}/move_line", pos=list(p1), tool_down=0.0, speed=0.04)
        self._await_moves({arm: r["id"]}, r["duration"])
        self.custody[arm] = None
        self._send(f"/api/arm/{arm}/dispense", action="off")
        self._poll(lambda s: (s["arms"][arm].get("process") or {}).get("pressure_bar", 9.0) < 0.5, 2.0,
                   "PROCESS_NOT_OFF", {"arm": arm})
        bead = (self.ad.io() or {}).get("dispense", {}).get("bead_len_m", 0.0) - bead0
        self.evidence["seam"] = {"side": side, "from": frm, "path_m": round(length, 3), "bead_m": round(bead, 3),
                                 "ok": bead >= 0.85 * length}
        r = self._send(f"/api/arm/{arm}/move_line", pos=[p1[0], p1[1], z + 0.06], tool_down=0.0, speed=0.15)
        self._await_moves({arm: r["id"]}, r["duration"])
        if bead < 0.85 * length:
            raise SkillFail("BEAD_NOT_VERIFIED", {**self.evidence["seam"], "progress": 1.0 if bead > 0 else frm})
