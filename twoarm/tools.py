"""End-of-arm tools and the tool change (extension, branch dhawan/testing; docs/EXTENSIONS.md). Mixed into Sim.

Each arm carries a tool-changer master on its flange (the grey block every gripper hangs from). A TOOL is fitted to it:

  jaws        pneumatic parallel jaws -- the given simulator's original gripper
  vacuum      a suction cup on a pneumatic slide (no jaws)
  dispenser   a sealant nozzle on the slide (no jaws)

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
    "jaws": dict(jaws=True, cup=False, nozzle=False, label="pneumatic parallel jaws"),
    "vacuum": dict(jaws=False, cup=True, nozzle=False, label="suction cup on a slide"),
    "dispenser": dict(jaws=False, cup=False, nozzle=True, label="sealant nozzle on a slide"),
}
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

    def _tooling_io(self, out):
        out["tooling"] = {**out.get("tooling", {}), "fitted": dict(self.fitted), "slots": dict(self.slots),
                          "docks": {s: [round(v, 4) for v in self.dock_pose(s)] for s in self.slots},
                          "catalog": TOOLS}
        return out
