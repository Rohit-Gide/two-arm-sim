"""Cell devices of the derived scenes (extension, branch dhawan/testing; docs/EXTENSIONS.md). Mixed into Sim; each
is inactive unless the active scene (twoarm/scenes.py) defines it.

  conveyor   a belt that moves what lies on it by FRICTION (a force toward the belt speed, at most mu * weight), an
             encoder (belt position s), a feeder that places parts from a pool onto the belt's lanes
  camera     an overhead camera over the belt: every period it captures the parts in its field of view and publishes
             the frame after its latency; positions and yaw carry noise, a part is sometimes missed. It reports class
             (colour) and pose, never which part it is
  process    a dispensing process on one arm: line pressure (on/off through the valve, a supply that can drop), a
             nozzle standoff sensor over the part, and a bead laid on the part's top face where the nozzle runs
             within the standoff band with enough pressure (stored in the part's frame, so it moves with it).
             The nozzle rides on the gripper's slide (where the default scene has its suction cup): extended, its
             tip is 35 mm beyond the tcp and 15 mm beyond the finger tips, so the jaws stay clear of the part
"""
from __future__ import annotations

import collections
import math

import numpy as np

from . import robot as R
from . import scene as S

G = 9.81


class Devices:
    # ---------------------------------------------------------------------------------------------- lifecycle
    def _devices_build(self):
        m = self.m
        self.belt_geom = m.geom("fix:" + S.CONVEYOR["fixture"]).id if S.CONVEYOR else None
        self.tcp_site = {p: m.site(f"{p}:tcp").id for p in S.ARMS}
        self.nozzle_body = {p: m.body(f"{p}:cup").id for p in S.ARMS}     # s4: the slide carries the nozzle
        seed = 0 if self.reality.seed is None else self.reality.seed
        self.dev_rng = np.random.default_rng(seed + 104729)
        self.part_mass = {k: v["mass"] + sum(e["mass"] for e in v.get("extra", ())) for k, v in S.PARTS.items()}

    def _devices_reset(self):
        self.belt = {"speed_cmd": 0.0, "speed": 0.0, "s": 0.0}
        self.feeder = None
        self.on_belt = set()
        self.cam_frames = collections.deque()
        self.cam_last = None
        self.cam_next = 0.0
        sup = S.PROCESS["supply_bar"] if S.PROCESS else 0.0
        self.disp = {p: {"on": False, "p": 0.0, "meas": 0.0, "supply": sup, "standoff": None} for p in S.ARMS}
        self.bead = {}
        self.d.xfrc_applied[:] = 0.0

    def _devices_pre(self):
        if S.CONVEYOR:
            self._belt_drive()

    def _devices_post(self):
        if S.CONVEYOR:
            self._feed_auto()
        if S.CAMERA:
            if self.tick % 5 == 0:                           # a camera-equipped cell knows where loose parts are: the
                for p in self.parts.values():                  # planner's belief follows them (the default scene keeps
                    if not p["held"]:                          # its given rule: belief from layout and grippers only)
                        p["Tb"] = p["T"].copy()
            if self.t >= self.cam_next:
                self._camera_capture()
            while self.cam_frames and self.cam_frames[0][0] <= self.t + 1e-9:
                self.cam_last = self.cam_frames.popleft()[1]
        if S.PROCESS:
            self._dispense()

    def _devices_busy(self, for_wait=False):
        """Something a device does still changes the world (fast mode must not skip time). for_wait: what /api/wait
        waits for -- a running belt is continuous, so only settling processes count."""
        if not for_wait and S.CONVEYOR and (self.belt["speed"] > 1e-6 or self.belt["speed_cmd"] > 0 or self.feeder):
            return True
        if S.PROCESS and any(abs((st["supply"] if st["on"] else 0.0) - st["p"]) > 0.01 for st in self.disp.values()):
            return True
        return False

    # ---------------------------------------------------------------------------------------------- conveyor
    def _belt_drive(self):
        c, d, b = S.CONVEYOR, self.d, self.belt
        dv = c["accel"] * 0.004
        b["speed"] += float(np.clip(b["speed_cmd"] - b["speed"], -dv, dv))
        b["s"] += b["speed"] * 0.004
        on = set()
        for i in range(d.ncon):
            con = d.contact[i]
            for g, o in ((con.geom1, con.geom2), (con.geom2, con.geom1)):
                if g == self.belt_geom and o in self.part_geom and con.dist < 0.001:
                    on.add(self.part_geom[o])
        axis = np.array(c["axis"], float)
        for k, body in self.part_body.items():
            d.xfrc_applied[body, :] = 0.0
            if k not in on or self.parts[k]["held"]:
                continue
            self.parts[k]["Tb"] = self.parts[k]["T"].copy()   # the cell tracks belt parts (conveyor tracking): the
            #                                                   planner's belief rides with the belt, not the feed pose
            mass = self.part_mass[k]
            v = d.qvel[self.part_v[k]:self.part_v[k] + 3]
            F = mass * (axis * b["speed"] - v) / 0.03
            F[2] = 0.0
            cap = c["mu"] * mass * G
            n = float(np.linalg.norm(F))
            if n > cap:
                F *= cap / n
            d.xfrc_applied[body, :3] = F
        self.on_belt = on

    def conveyor(self, speed=None, feed_one=None, auto=None):
        """speed m/s (0 stops; the belt ramps); feed_one {class?, lane?}; auto {period_s, count} or false."""
        from .sim import SimError
        with self.lock:
            c = S.CONVEYOR
            if not c:
                raise SimError(404, "no_conveyor", f"scene {S.SCENE} has no conveyor")
            out = {"ok": True}
            if speed is not None:
                self.belt["speed_cmd"] = float(np.clip(speed, 0.0, c["max_speed"]))
            if feed_one is not None:
                out["fed"] = self._feed(feed_one.get("class"), feed_one.get("lane"))
            if auto is not None:
                self.feeder = None if not auto else {"period_s": float(auto.get("period_s", 5.0)),
                                                     "left": int(auto.get("count", 10)), "next_t": self.t}
            self._log(None, "conveyor", {"speed": self.belt["speed_cmd"],
                                         "auto": None if not self.feeder else {k: self.feeder[k] for k in ("period_s", "left")}})
            return {**out, "speed_cmd": self.belt["speed_cmd"], "encoder_s": round(self.belt["s"], 4)}

    def _feed(self, cls=None, lane=None):
        """Put a parked pool part of class `cls` onto lane `lane` at the belt's infeed. None if none is free or the
        infeed is not clear."""
        c = S.CONVEYOR
        rng = self.dev_rng
        lane = lane or ("left" if rng.random() < 0.5 else "right")
        y0 = c["feed_at"][1]
        for k, p in self.parts.items():
            if k in self.on_belt and abs(p["T"][1, 3] - y0) < c["clear_m"]:
                return None
        free = [k for k, v in S.PARTS.items() if self.parts[k]["T"][0, 3] > 2.0 and (cls is None or v.get("cls") == cls)]
        if not free:
            return None
        k = free[0]
        h = self.parts[k]["size"][2]
        nz = self.reality.noise
        pos = np.array([c["lanes"][lane] + (rng.normal() * 0.01 * nz if nz else 0.0), y0, c["top"] + h / 2 + 0.002])
        yaw = math.radians(rng.normal() * 5.0 * nz) if nz else 0.0
        a = self.part_q[k]
        self.d.qpos[a:a + 3] = pos
        self.d.qpos[a + 3:a + 7] = R.R_to_quat(R.rz(yaw))
        self.d.qvel[self.part_v[k]:self.part_v[k] + 6] = 0.0
        self.parts[k]["Tb"] = R.T_of(R.rz(yaw), pos)
        self._log(None, "feed", {"part": k, "class": S.PARTS[k].get("cls"), "lane": lane})       # truth, like landed
        return {"part": k, "lane": lane}

    def _feed_auto(self):
        f = self.feeder
        if not f or self.t < f["next_t"]:
            return
        if f["left"] <= 0:
            self.feeder = None
            return
        r = self._feed(("box", "flat")[int(self.dev_rng.integers(2))])
        if r:
            f["left"] -= 1
            f["next_t"] = self.t + f["period_s"]
        else:
            f["next_t"] = self.t + 0.5

    # ---------------------------------------------------------------------------------------------- camera
    def _camera_capture(self):
        c, cf, rng = S.CAMERA, self.reality.camera, self.dev_rng
        self.cam_next = self.t + c["period_s"]
        f = c["fov"]
        dets = []
        for k, p in self.parts.items():
            if p["held"]:
                continue
            pos = p["T"][:3, 3]
            if not (f[0] <= pos[0] <= f[1] and f[2] <= pos[1] <= f[3] and f[4] <= pos[2] <= f[5]):
                continue
            if cf and rng.random() < c["miss_p"] * cf:
                continue
            n = c["pos_sigma_m"] * cf
            yaw = math.degrees(math.atan2(p["T"][1, 0], p["T"][0, 0]))
            noisy = pos + (rng.normal(size=3) * np.array([n, n, n / 2]) if cf else 0.0)
            dets.append({"class": S.PARTS[k].get("cls", "unknown"), "pos": [round(float(v), 4) for v in noisy],
                         "yaw_deg": round(yaw + (rng.normal() * c["yaw_sigma_deg"] * cf if cf else 0.0), 2),
                         "size": [round(float(v), 3) for v in p["size"]]})
        frame = {"t_capture": round(self.t, 3), "encoder_s": round(self.belt["s"], 5), "detections": dets}
        self.cam_frames.append((self.t + c["latency_s"] * cf, frame))

    # ---------------------------------------------------------------------------------------------- process
    def _dispense(self):
        pc = S.PROCESS
        nz = self.reality.noise
        k = pc["part"]
        T = self.parts[k]["T"]
        Ti = R.inv(T)
        half = self.parts[k]["size"] / 2
        lo, hi = pc["standoff"]
        for p, st in self.disp.items():
            target = st["supply"] if st["on"] else 0.0
            st["p"] += (target - st["p"]) * min(1.0, 0.004 / pc["tau_s"])
            st["meas"] = st["p"] + (0.02 * nz * float(self.dev_rng.normal()) if nz else 0.0)
            b = self.nozzle_body[p]                                   # the nozzle tip: the slide's face
            tip = self.d.xpos[b] + self.d.xmat[b].reshape(3, 3)[:, 2] * S.CUP["half"]
            loc = Ti[:3, :3] @ tip + Ti[:3, 3]
            over = abs(loc[0]) <= half[0] + 0.005 and abs(loc[1]) <= half[1] + 0.005 and loc[2] > 0
            st["standoff"] = (loc[2] - half[2] + (0.0003 * nz * float(self.dev_rng.normal()) if nz else 0.0)) if over else None
            if st["on"] and st["p"] >= pc["min_bar"] and over and lo <= loc[2] - half[2] <= hi:
                b = self.bead.setdefault(k, {"segments": [], "len": 0.0, "last": None})
                pt = np.array([loc[0], loc[1], half[2]])
                last = b["last"]
                if last is None or np.linalg.norm(pt - last) > 0.02:
                    b["segments"].append([pt.round(4).tolist()])          # a new bead starts
                    b["last"] = pt
                elif np.linalg.norm(pt - last) >= pc["bead_step_m"]:
                    b["len"] += float(np.linalg.norm(pt - last))
                    b["segments"][-1].append(pt.round(4).tolist())
                    b["last"] = pt

    def dispense(self, arm, action):
        from .sim import SimError
        with self.lock:
            if not S.PROCESS:
                raise SimError(404, "no_process", f"scene {S.SCENE} has no dispensing process")
            a = self._arm(arm)
            if action not in ("on", "off"):
                raise SimError(400, "bad_dispense", 'action must be "on" or "off"')
            self._require(arm, "nozzle")
            lag = self._valve(a, "disp", action == "on")
            self._log(arm, "dispense", {"action": action})
            return {"ok": True, "action": action, "duration": round(lag + 3 * S.PROCESS["tau_s"], 3)}

    def bead_report(self, part=None):
        with self.lock:
            k = part or (S.PROCESS or {}).get("part")
            if k not in self.parts:
                return {"ok": True, "part": k, "len_m": 0.0, "segments_local": [], "segments_world": []}
            b = self.bead.get(k, {"segments": [], "len": 0.0})
            T = self.parts[k]["T"]
            world = [[(T[:3, :3] @ np.array(pt) + T[:3, 3]).round(4).tolist() for pt in seg] for seg in b["segments"]]
            return {"ok": True, "part": k, "len_m": round(b["len"], 4), "segments_local": b["segments"],
                    "segments_world": world}

    def _devices_io(self, out):
        out["scene"] = S.SCENE
        if S.CONVEYOR:
            b = self.belt
            out["conveyor"] = {"speed": round(b["speed"], 4), "speed_cmd": b["speed_cmd"], "encoder_s": round(b["s"], 5),
                               "axis": S.CONVEYOR["axis"], "feeder": None if not self.feeder else
                               {"period_s": self.feeder["period_s"], "left": self.feeder["left"]}}
        if S.CAMERA:
            out["camera"] = self.cam_last
        if S.PROCESS:
            out["dispense"] = {p: {"on": st["on"], "pressure_bar": round(st["meas"], 3),
                                   "standoff_mm": None if st["standoff"] is None else round(st["standoff"] * 1000, 2),
                                   "supply_bar": st["supply"] if st["supply"] != S.PROCESS["supply_bar"] else None}
                               for p, st in self.disp.items()}
            out["dispense"]["bead_len_m"] = round(self.bead.get(S.PROCESS["part"], {}).get("len", 0.0), 4)
        return out
