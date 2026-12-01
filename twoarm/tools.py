"""End-of-arm tools and the tool change (extension, branch dhawan/testing; docs/EXTENSIONS.md). Mixed into Sim.

Each arm carries a tool-changer master on its flange (the grey block every gripper hangs from). A TOOL is fitted to it:

  pneumatic   pneumatic parallel jaws: open/close valves, force set by air pressure, sensed by switches only
              (open, closed-empty, part gripped). The jaws of the scenes' default tooling
  jaws        servo (electric) parallel jaws: commanded width and force, measured width -- the given simulator's
              original gripper, kept as a configuration (SCHUNK EGP/EGK, Zimmer GEP, Robotiq 2F class)
  vacuum      a suction cup on a pneumatic slide (no jaws)
  dispenser   a sealant nozzle on the slide (no jaws)
  combo       servo jaws + the suction cup on its slide: step 3a's combined tool, kept as a configuration

FANUC-style I/O image per arm (GET /api/io -> signals; POST /api/arm/{arm}/io writes outputs). Only the signals the
fitted tool has are live:
  RO[1] jaws close   RO[2] jaws open   RO[3] vacuum on   RO[5] slide out   RO[6] dispense on
  RI[1] jaws open    RI[2] jaws closed (empty)   RI[3] part gripped   RI[4] vacuum OK (<= -0.5 bar)
  RI[5] slide out    RI[6] slide in    RI[7] tool locked    RI[8] dispense pressure OK (>= 3 bar)
  AI[1] vacuum bar   AI[2] dispense line bar   AO[1] grip pressure bar (pneumatic: force = 500 N at 6 bar)

Only the fitted tool collides, holds and is drawn; a command the fitted tool cannot do is refused (409). Every arm has a
rack beside its base with sensed slots. A tool is released into an empty slot or locked from a full one only with the
arm DOCKED there (tcp over the slot, tool down, within 15 mm), its hand empty; the lock acts through the arm's valve.
Sensors: a tool-ID reading of what is fitted (real changers carry ID chips) and one presence sensor per rack slot.

Approximation (option (a) of the design): every tool's geometry exists on every arm and is switched in or out at the
lock; the tool is not a separate body carried between rack and flange.
"""
from __future__ import annotations

import numpy as np

from . import robot as R
from . import scene as S

TOOLS = {
    "pneumatic": dict(jaws=True, cup=False, nozzle=False, proportional=False, sensing="switches",
                      label="pneumatic parallel jaws (valves, switches)"),
    "jaws": dict(jaws=True, cup=False, nozzle=False, proportional=True, sensing="width",
                 label="servo parallel jaws (width and force control, measured width)"),
    "vacuum": dict(jaws=False, cup=True, nozzle=False, proportional=False, sensing="pressure",
                   label="suction cup on a slide"),
    "dispenser": dict(jaws=False, cup=False, nozzle=True, proportional=False, sensing="pressure",
                      label="sealant nozzle on a slide"),
    "combo": dict(jaws=True, cup=True, nozzle=False, proportional=True, sensing="width",
                  label="servo jaws + suction cup on a slide (step 3a's combined tool)"),
}
GRIP_BAR_FULL = 6.0                 # pneumatic: full force (500 N) at 6 bar
DOCK_TOL = 0.015                 # m: how close the tcp must be to a slot's dock pose to release or lock


def can(tool, what):
    return bool(tool and TOOLS[tool][what])


class Tooling:
    def _tooling_build(self):
        m, mg = self.m, self.mg
        self.tool_geoms = {}
        for p in S.ARMS:
            names = {"jaws": [f"{p}:finger_l", f"{p}:finger_r"], "slide": [f"{p}:cup"]}
            self.tool_geoms[p] = {k: [(m.geom(n).id, mg.geom(n).id) for n in v] for k, v in names.items()}
        self.tool_con = {(mdl, g): (int(mdl.geom_contype[g]), int(mdl.geom_conaffinity[g]))
                         for p in S.ARMS for lst in self.tool_geoms[p].values() for gm, gp in lst
                         for mdl, g in ((m, gm), (mg, gp))}

    def _tooling_reset(self):
        cfg = S.TOOLING
        self.fitted = dict(cfg["fitted"])
        self.ro = {p: {} for p in S.ARMS}                         # last written robot outputs (the I/O image)
        self.ri3 = {p: False for p in S.ARMS}                     # part-gripped input, debounced and latched
        self.ri3_still = {p: 0.0 for p in S.ARMS}
        self.ao = {p: {"AO[1]": GRIP_BAR_FULL} for p in S.ARMS}
        self.slots = {}
        for rack, r in cfg["racks"].items():
            for i in range(len(r["slots"])):
                self.slots[f"{rack}/{i}"] = r["slots"][i]
        for p in S.ARMS:
            self._apply_tool(p)

    def dock_pose(self, slot):
        rack, i = slot.split("/")
        r = S.TOOLING["racks"][rack]
        cx, cy, sx, sy, h, _ = S.FIXTURES[rack]
        return [cx, cy + (int(i) - (len(r["slots"]) - 1) / 2) * r["pitch"], h + r["dock_dz"]]

    def _apply_tool(self, p):
        """Switch each tool part of arm p in or out of the physics and the planner's model."""
        t = self.fitted.get(p)
        on = {"jaws": can(t, "jaws"), "slide": can(t, "cup") or can(t, "nozzle")}
        for k, lst in self.tool_geoms[p].items():
            for gm, gp in lst:
                for mdl, g in ((self.m, gm), (self.mg, gp)):
                    ct, ca = self.tool_con[(mdl, g)] if on[k] else (0, 0)
                    mdl.geom_contype[g], mdl.geom_conaffinity[g] = ct, ca
        a = self.arms[p]
        if not on["jaws"]:                                        # jaws not fitted: parked open, out of the way
            a.grip_cmd = a.grip_ctrl = 0.10
        if not on["slide"]:
            a.cup_out, a.vac_on = False, False
        if not can(t, "cup"):
            a.vac_on = False

    def _require(self, arm, what):
        from .sim import SimError
        t = self.fitted.get(arm)
        if not can(t, what):
            raise SimError(409, f"no_{what}", f"arm {arm} has no {what} fitted (tool: {t or 'none'})",
                           fitted=t, needs=what)

    def tool(self, arm, action, slot):
        """release the fitted tool into an empty slot, or lock the tool in a slot; docked, hand empty."""
        from .sim import SimError
        with self.lock:
            a = self._arm(arm)
            if action not in ("release", "lock"):
                raise SimError(400, "bad_tool", 'action must be "release" or "lock"')
            if slot not in self.slots or not slot.startswith(f"rack_{arm}/"):
                raise SimError(404, "no_such_slot", f"arm {arm}'s slots are {[s for s in self.slots if s.startswith(f'rack_{arm}/')]}")
            T = a.tcp_world()
            dock = np.array(self.dock_pose(slot))
            off = float(np.linalg.norm(T[:3, 3] - dock))
            down = float(T[2, 2]) < -0.99
            at_rest = not len(a.buf) and float(np.max(np.abs(a.qd))) < 2e-3      # stopped (a loaded arm may sit a hair
            if off > DOCK_TOL or not down or not at_rest:                         # outside the move's in-position band)
                raise SimError(409, "not_docked", f"arm {arm} must be at rest over {slot} (tcp {off * 1000:.0f} mm away)",
                               dock=dock.round(4).tolist(), off_mm=round(off * 1000, 1))
            if a.holding or a.sucked or a.vac_on:
                raise SimError(409, "hand_not_empty", f"arm {arm} must hold nothing to change its tool")
            if action == "release":
                if not self.fitted.get(arm):
                    raise SimError(409, "no_tool", f"arm {arm} has no tool to release")
                if self.slots[slot]:
                    raise SimError(409, "slot_full", f"{slot} already holds {self.slots[slot]}")
            else:
                if self.fitted.get(arm):
                    raise SimError(409, "tool_fitted", f"arm {arm} already carries {self.fitted[arm]}: release it first")
                if not self.slots[slot]:
                    raise SimError(409, "slot_empty", f"{slot} is empty")
            lag = self._valve(a, "tool", (action, slot))
            self._log(arm, "tool", {"action": action, "slot": slot})
            return {"ok": True, "action": action, "slot": slot, "duration": round(lag + 0.25, 3)}

    def _tool_apply(self, p, action, slot):
        if action == "release":
            self.slots[slot], self.fitted[p] = self.fitted[p], None
        else:
            self.fitted[p], self.slots[slot] = self.slots[slot], None
        self._apply_tool(p)

    def fit_tool(self, arm, tool):
        """Test hook (an operator's manual change): fit `tool` directly, no rack involved."""
        from .sim import SimError
        if tool is not None and tool not in TOOLS:
            raise SimError(404, "no_such_tool", f"tools are {list(TOOLS)}")
        self.fitted[arm] = tool
        self._apply_tool(arm)

    # ---------------------------------------------------------------- FANUC-style I/O
    def _tooling_step(self, dt):
        """Part-gripped input RI[3], as a PLC derives it from the jaw switches: on once the closing jaws have stood
        still between the stops for 0.1 s; off at a stop or when the jaws are told to open. Arm motion does not
        flicker it."""
        for p, a in self.arms.items():
            closing = a.grip_cmd < 0.05 and not any(k == "grip" for _, k, _ in a.pending)
            between = 0.005 < a.grip < 0.095
            if not closing or not between:
                self.ri3[p], self.ri3_still[p] = False, 0.0
                continue
            self.ri3_still[p] = self.ri3_still[p] + dt if abs(a.grip_vel) < 0.01 else 0.0
            if self.ri3_still[p] >= 0.1:
                self.ri3[p] = True

    def signals(self, p):
        t, a = self.fitted.get(p), self.arms[p]
        cup = float(self.d.qpos[self.CQ[p]])
        ri = {f"RI[{i}]": False for i in range(1, 9)}
        if can(t, "jaws"):
            ri["RI[1]"] = a.grip >= 0.095
            ri["RI[2]"] = a.grip <= 0.003
            ri["RI[3]"] = self.ri3[p]                                       # stopped on something between the stops
        if can(t, "cup") or can(t, "nozzle"):
            ri["RI[5]"] = cup > 0.9 * S.CUP["travel"]
            ri["RI[6]"] = cup < 0.005
        if can(t, "cup"):
            ri["RI[4]"] = a.vac_meas <= -0.5
        if can(t, "nozzle") and hasattr(self, "disp"):
            ri["RI[8]"] = self.disp[p]["meas"] >= 3.0
        ri["RI[7]"] = t is not None
        ai = {"AI[1]": round(a.vac_meas, 3) if can(t, "cup") else None,
              "AI[2]": round(self.disp[p]["meas"], 3) if can(t, "nozzle") and hasattr(self, "disp") else None}
        return {"RO": {k: bool(v) for k, v in sorted(self.ro[p].items())}, "RI": ri, "AI": ai, "AO": dict(self.ao[p])}

    def set_io(self, arm, values):
        """Write robot outputs, as a TP program's RO[n]=ON / AO[n]=v would. Each acts through the same valves."""
        from .sim import SimError
        a = self._arm(arm)
        done = {}
        for port, v in values.items():
            if port == "AO[1]":
                self.ao[arm]["AO[1]"] = float(np.clip(v, 0.0, GRIP_BAR_FULL))
            elif port in ("RO[1]", "RO[2]"):
                self._require(arm, "jaws")
                self.ro[arm][port] = bool(v)
                if bool(v):
                    self.ro[arm]["RO[2]" if port == "RO[1]" else "RO[1]"] = False
                    f = 500.0 * self.ao[arm]["AO[1]"] / GRIP_BAR_FULL
                    self.gripper(arm, action="close" if port == "RO[1]" else "open", force=max(1.0, f))
            elif port == "RO[3]":
                self.ro[arm][port] = bool(v)
                self.vacuum(arm, "on" if v else "off")
            elif port == "RO[5]":
                self.ro[arm][port] = bool(v)
                self.vacuum(arm, "extend" if v else "retract")
            elif port == "RO[6]":
                self.ro[arm][port] = bool(v)
                self.dispense(arm, "on" if v else "off")
            else:
                raise SimError(400, "bad_port", f"writable ports: RO[1] RO[2] RO[3] RO[5] RO[6] AO[1]; not {port}")
            done[port] = v
        return {"ok": True, "set": done, "signals": self.signals(arm)}

    def _tooling_io(self, out):
        out["tooling"] = {**out.get("tooling", {}), "fitted": dict(self.fitted), "slots": dict(self.slots),
                          "docks": {s: [round(v, 4) for v in self.dock_pose(s)] for s in self.slots},
                          "catalog": TOOLS}
        out["signals"] = {p: self.signals(p) for p in S.ARMS}
        return out
