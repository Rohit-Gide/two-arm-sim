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

from . import fsm as F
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
        ("grip", arm, "open", None),
        ("vacuum", arm, "extend"),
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
            if c and c.get("tool") == "vacuum":
                pbar = (st.get("vacuum") or {}).get("pressure_bar", 0.0)
                if pbar > c["min_bar"]:
                    self.sup.emit("EVT_CUSTODY_LOST", arm=a, pressure_bar=pbar)
                    raise SkillFail("CUSTODY_LOST", {"arm": a, "tool": "vacuum", "pressure_bar": pbar})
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
            elif k == "verify_grasp":
                _, arm, w, force = step
                g = self._sensors()["arms"][arm]["gripper"]
                ok_w = w - 0.006 <= g["width"] <= w + 0.004
                ok_f = g["squeeze_n"] >= 0.5 * force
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
            elif k == "zone_exit":
                self.sup.zone_exit(self.run_id, step[1])
        return {"evidence": self.evidence, "part_pos": self.part_pos}
