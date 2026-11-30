"""The universal cell net: the Petri net of everything that is LEGAL in a cell, generated from the cell itself.

A hand-written recipe (recipes/) mixes two things: what is legal in this cell (zones, custody, station capacity,
tools, interlocks) and one job's sequence (S2: table A -> stand 2 -> table B). Here they are separated:

  1. analyse the world: which stations each arm reaches (nominal IK at the grasp and transit poses), which are
     shared, the zones over the shared stations, parks outside every zone;
  2. generate the legality net from that: for each arm, each station it reaches and each capability its tools have,
     PICK and PLACE (jaws or cup); for parts too heavy or long for one arm, SYNC_GRASP / SYNC_CARRY / SYNC_RELEASE
     over stations both arms reach; the scene's process points (PRESENT / DISPENSE / INDEX) and conveyor (PICK_BELT);
     TOOL_CHANGE, HOME and MOVE_TO. A single-arm skill claims the zones its nominal path enters;
  3. a JOB is then a goal (goals.py) -- where each part must end up, through which stations, after which process
     steps, in which order -- not a net. Any planner (the WAM) may propose any sequence: the net answers "legal now?",
     the goal monitor "still reachable after this?".

The step builders, executor, ledger, FSMs, recovery and auditor are the same ones the hand-written recipes use.

    python -m supervisor.cell.cellnet [scene] # the world analysis and the generated net, vs the hand-written recipes
"""
from __future__ import annotations

import functools
import json
import sys

import numpy as np

from twoarm import scene as TS
from twoarm.tools import TOOLS

from ..engine import fsm as F
from ..execution import kin
from ..execution import skills as K
from ..engine.petri import Arc, Out
from .world import CATALOG, WORLDS, part_token

ARMS = ("a", "b")
SINGLE_ARM_KG = 18.0                                   # 20 kg payload less the 2 kg gripper
SYNC_MIN_LEN = 0.8                                     # two grippers (at +-0.45) need a part this long
JAW_MAX_W = TS.GRIPPER["stroke"] - 0.01               # widest part the jaws close on, with 10 mm to spare
CUP_MAX_KG = TS.CUP["max_force"] / 9.81 / 2           # one cup's pull-off force, safety factor 2 (about 6 kg)
ZONE_HALF = (0.55, 0.30)                               # zone over a shared station: the widest grasp offset there
ZONE_TOP = 1.60                                        # (two-arm grasps at +-0.45) + 0.10, +-0.30 across, floor to 1.6
PARK_Z, PARK_FWD = 1.15, 0.55                          # a derived park: over the arm's own base, out of every zone
PICK_KINDS = ("PICK", "SYNC_GRASP", "PICK_BELT")
BELT_PART_HALF, BELT_MARGIN = 0.05, 0.05               # a belt part's half-width; kept from the edge of reach
_ZCACHE = {}                                           # (scene, skill key) -> the zones its nominal path enters


# ================================================================== grasp feasibility (pure: shield and planner)
def grasp_ok(p, arms, cap):
    """Can `arms` take part token p with capability cap ("jaws" | "cup")? Mass, length and width, from the catalogue."""
    size, m = p.get("size") or [0, 0, 0], float(p.get("mass", 0.0))
    if p.get("unknown"):
        return False
    if len(arms) == 2:
        return cap == "jaws" and size[0] >= SYNC_MIN_LEN
    if m > SINGLE_ARM_KG:
        return False
    if cap == "jaws":
        return float(p.get("grasp_width", size[1])) <= JAW_MAX_W
    if cap == "cup":
        return m <= CUP_MAX_KG and "grasp_local" not in p          # a handled part is taken by its handle
    return False


def why_not(p, arms, cap):
    m = float(p.get("mass", 0.0))
    if len(arms) == 1 and m > SINGLE_ARM_KG:
        return "PAYLOAD_EXCEEDED", {"part": p.get("part"), "mass": m, "limit_kg": SINGLE_ARM_KG, "hint": "a two-arm skill"}
    if len(arms) == 2:
        return "GRASP_INFEASIBLE", {"part": p.get("part"), "length": (p.get("size") or [0])[0], "min_m": SYNC_MIN_LEN,
                                    "hint": "a two-arm grasp needs a long part and jaws on both arms"}
    if cap == "cup":
        return "GRASP_INFEASIBLE", {"part": p.get("part"), "mass": m, "cup_limit_kg": round(CUP_MAX_KG, 2)}
    return "GRASP_INFEASIBLE", {"part": p.get("part"), "width": p.get("grasp_width", (p.get("size") or [0, 0])[1]),
                                "jaw_max": JAW_MAX_W}


def hands_full(net, arms):
    """Parts the net says any of `arms` holds (HELD@a, HELD@ab..., PRESENTED by a holder)."""
    out = []
    for place, toks in net.places.items():
        if place.startswith("HELD@") and set(place.split("@")[1]) & set(arms):
            out += [t["part"] for t in toks if t.get("kind") == "part"]
        if place == "PRESENTED":
            out += [t["part"] for t in toks if t.get("kind") == "part" and (t.get("grasp") or {}).get("arm") in arms]
    return out


# ================================================================== world analysis
def _reaches(arm, xy, zs, dxs=(0.0,)):
    for z in zs:
        for dx in dxs:
            try:
                kin.ik_near(arm, kin.tool_down_T([xy[0] + dx, xy[1], z]), np.zeros(6))
            except kin.Unreachable:
                return False
    return True


def _q_at(arm, pos):
    return kin.ik_near(arm, kin.tool_down_T(pos), np.zeros(6))


class CellModel:
    """What the generator knows about a cell: reach, zones, parks, tools and capabilities per arm, process points."""

    def __init__(self, W):
        self.W = W
        self.reach = {a: [] for a in ARMS}
        self.kind = {}
        for st, v in W.stations.items():
            bin_ = v.get("capacity") is None
            self.kind[st] = "bin" if bin_ else "table"
            zs = [v.get("drop_z", 0.62)] if bin_ else [v["top"] + 0.03, K.TRANSIT_Z]
            for a in ARMS:
                if _reaches(a, v["xy"], zs):
                    self.reach[a].append(st)
        self.shared = [s for s in W.stations if all(s in self.reach[a] for a in ARMS) and self.kind[s] == "table"]
        # zones: one over each shared station, then the scene's modules (process point, belt), then overrides
        self.zones, self.zone_of = {}, {}
        for s in self.shared:
            x, y = W.stations[s]["xy"]
            z = s.upper().replace("_", "")
            self.zones[z] = {"x": [round(x - ZONE_HALF[0], 3), round(x + ZONE_HALF[0], 3)],
                             "y": [round(y - ZONE_HALF[1], 3), round(y + ZONE_HALF[1], 3)], "z": [0.0, ZONE_TOP]}
            self.zone_of[s] = z
        # tools: what each arm can be fitted with (fitted + its rack) and so which capabilities it can have
        self.tools = {a: sorted({W.tools["fitted"][a], *W.tools["rack"][a]} - {None}) for a in ARMS}
        self.caps = {a: sorted({c for t in self.tools[a] for c in ("jaws", "cup", "nozzle") if TOOLS[t][c]}) for a in ARMS}
        # process points: who may hold and who may process is derived (reach, grip, tools), never given; a scene
        # may restrict it (holder / processor in its process spec: an override, like a zone)
        self.process = {}
        for name, pr in (W.extra.get("process") or {}).items():
            roles, why = self._process_roles(pr)
            procs = sorted({b for _, b in roles})
            zone_of = {}
            for b in procs:
                pt = pr["point"]
                side = np.sign(kin.BASE[b][0, 3] - pt[0])           # the space between the part and the processor
                x0, x1 = sorted([pt[0] + side * 0.10, pt[0] + side * 0.50])
                z = name.upper() if len(procs) == 1 else f"{name.upper()}_{b.upper()}"
                self.zones[z] = {"x": [round(float(x0), 3), round(float(x1), 3)], "y": [pt[1] - 0.4, pt[1] + 0.4],
                                 "z": [round(pt[2] - 0.155, 3), round(pt[2] + 0.295, 3)]}
                zone_of[b] = z
            self.process[name] = {**pr, "roles": roles, "roles_why": why, "zone_of": zone_of,
                                  "zone": next(iter(zone_of.values()), None)}
        if W.extra.get("belt_axis"):                    # the conveyor's shared stretch (its intercept skills use zone C)
            self.zones["C"] = dict(W.extra.get("belt_zone") or {"x": [-0.3, 0.3], "y": [-1.35, 1.35], "z": [0.0, 1.2]})
        self.belt = None
        for z, box in (W.extra.get("zones") or {}).items():         # a cell's declared zone wins (an override)
            self.zones[z] = box
        # parks: the scene's own if it is outside every zone and the arm gets there from its joint home without
        # entering one; else over the arm's base (where the tool change's via point is)
        self.parks, self.park_derived = {}, {}
        for a in ARMS:
            p = list(W.parks[a])
            why = self._park_problem(a, p)
            if why:
                base, fwd = kin.BASE[a][:3, 3], kin.BASE[a][:3, 0]
                p = [round(float(base[0] + PARK_FWD * fwd[0]), 3), round(float(base[1] + PARK_FWD * fwd[1]), 3), PARK_Z]
                self.park_derived[a] = {"given": list(W.parks[a]), "why": why, "derived_ok": not self._park_problem(a, p)}
            self.parks[a] = p
        if W.extra.get("belt_axis"):
            self.belt = self._belt()

    def _belt(self):
        """Each arm's intercept window along the belt, from reach: the longest stretch of the belt where the cup
        reaches both lanes (with a part's half-width to spare) at the contact and hover heights of every part class,
        less a margin, inside the camera's view and before the belt's end. The arm waits out of the belt zone at
        its park (stage)."""
        ex = self.W.extra
        top = ex["belt_top"]
        heights = sorted({c["size"][2] for c in CATALOG.values() if "cls" in c})
        zs = sorted({round(top + h + K.CUP_OFF + dz, 3) for h in heights for dz in (0.0, K.Executor.HOVER_DZ)})
        dxs = sorted({round(x + d, 3) for x in ex["lane_x"].values() for d in (-BELT_PART_HALF, BELT_PART_HALF)})
        y0, y1 = max(ex["fov_y"][0], ex["belt_end_y"]), ex["fov_y"][1]
        ys = [round(y0 + k * 0.025, 3) for k in range(int(round((y1 - y0) / 0.025)) + 1)]
        win = {}
        for a in ARMS:
            ok = [_reaches(a, [0.0, y], zs, dxs) for y in ys]
            best, run = None, None
            for y, o in zip(ys, ok):
                run = (run or (y, y)) if o else None
                if run:
                    run = (run[0], y)
                    if best is None or run[1] - run[0] > best[1] - best[0]:
                        best = run
            win[a] = [round(best[0] + BELT_MARGIN, 3), round(best[1] - BELT_MARGIN, 3)] if best else None
        return {"window": win, "stage": {a: list(self.parks[a]) for a in ARMS}, "start_ahead_m": 0.0}

    def _process_roles(self, pr):
        """(holder, processor) pairs for a process point, and why each arm is not a holder / a processor.
        Holder: reaches the point tool-down and can grip a part the point accepts with a tool it can have.
        Processor: another arm that can have the process tool and reaches the edge facing it."""
        pt, cap = pr["point"], pr["tool"]
        acc = [t for t in self.parts() if not pr.get("accepts") or t.get("sku") in pr["accepts"]]
        why = {}
        holders, procs = [], []
        for a in ARMS:
            if not _reaches(a, pt[:2], [pt[2]]):
                why[f"{a}:holder"] = "does not reach the process point"
            elif not any(grasp_ok(p, [a], c) for p in acc for c in ("jaws", "cup") if c in self.caps[a]):
                why[f"{a}:holder"] = "no tool it can have grips a part this point accepts"
            else:
                holders.append(a)
            side = float(np.sign(kin.BASE[a][0, 3] - pt[0]))
            edge = [pt[0] + side * 0.17, pt[1]]
            if cap not in self.caps[a]:
                why[f"{a}:processor"] = f"no {cap} among its tools {self.tools[a]}"
            elif not _reaches(a, edge, [pt[2] + 0.05], dxs=(0.0,)) or not _reaches(a, [edge[0], pt[1] - 0.1], [pt[2] + 0.05]) \
                    or not _reaches(a, [edge[0], pt[1] + 0.1], [pt[2] + 0.05]):
                why[f"{a}:processor"] = "does not reach the edge facing it"
            else:
                procs.append(a)
        roles = [(h, b) for h in holders for b in procs if h != b
                 and pr.get("holder") in (None, h) and pr.get("processor") in (None, b)]
        return roles, why

    def _park_problem(self, a, p):
        from twoarm import robot as R
        if any(kin.in_box(pt, box) for box in self.zones.values() for pt in kin.points(a, _q_at(a, p))):
            return "the given park is inside a zone"
        home = np.array(R.HOME, float)
        at_home = {z for z, box in self.zones.items() if any(kin.in_box(pt, box) for pt in kin.points(a, home))}
        bad = K.dry_run([("pose", a, p, 0.0, 0.5)], {x: home for x in ARMS}, self.zones, {x: set(at_home) for x in ARMS})
        return f"from the joint home, the way there enters {bad[1].get('zones')}" if bad else None

    def parts(self):
        """Representative part tokens: the scene's named parts and, for a scene whose parts come from a camera, one
        of each class."""
        out = [t for _, t in self.W.nominal()]
        if self.W.dynamic:
            out += [part_token(f"<{c['cls']}>", sku, [0, 0, 0]) for sku, c in CATALOG.items() if "cls" in c]
        return out

    def report(self):
        return {"scene": self.W.scene, "reach": self.reach, "shared": self.shared, "kind": self.kind,
                "zones": self.zones, "zone_of": self.zone_of, "parks": self.parks, "park_derived": self.park_derived,
                "tools": self.tools, "caps": self.caps,
                "process": {k: {kk: vv for kk, vv in v.items()} for k, v in self.process.items()}, "belt": self.belt}


@functools.lru_cache(maxsize=None)
def model(scene) -> CellModel:
    return CellModel(WORLDS[scene])


def swept_zones(steps, arm, park, zones):
    """The zones a skill's nominal path enters, starting from the arm's park (the dry run, collecting every hit)."""
    q = {a: _q_at(a, park[a]) for a in ARMS}
    allowed = {a: set() for a in ARMS}
    for _ in range(len(zones) + 1):
        bad = K.dry_run(steps, q, zones, allowed)
        if not bad or bad[0] != "ZONE_NOT_HELD":
            return sorted(allowed[arm]), (bad if bad and bad[0] != "ZONE_NOT_HELD" else None)
        allowed[bad[1]["arm"]] |= set(bad[1]["zones"])
    return sorted(allowed[arm]), None


# ================================================================== step builders (generic over arm and station)
def _dx(arm, p):
    """Grasp offset along a long part: A left of centre, B right, so two jaws can share it at a hand-over."""
    off = max(0.0, min(0.15, (p.get("size") or [0])[0] / 2 - 0.10))
    return -off if arm == "a" else off


def from_park(m, arm, steps):
    """A generated skill starts at its arm's park (a no-op when it is there): the path the shield checks is then
    the one its zones were computed from, wherever the arm was left (its joint home, a MOVE_TO)."""
    return steps[:1] + [("pose", arm, m.parks[arm], 0.0, 0.6)] + steps[1:]


def pick_steps(m, arm, station, cap, p, prm):
    from ..recipes.s4 import tray_pick_steps
    if cap == "cup":
        return from_park(m, arm, K.vac_pick_steps(arm, p, m.parks[arm]))
    if "grasp_local" in p:
        return from_park(m, arm, tray_pick_steps(p, arm=arm, park=m.parks[arm]))
    return from_park(m, arm, K.pick_steps(arm, p, _dx(arm, p), m.parks[arm], prm.get("force", 500.0)))


def place_steps(m, arm, station, p, presented=False):
    from ..recipes.s4 import tray_place_steps
    tgt = m.W.target(station, p)
    g = p.get("grasp") or {}
    if m.kind[station] == "bin":
        steps = drop_steps(m, arm, station, p)
    elif g.get("tool") == "vacuum":
        steps = K.vac_place_steps(arm, p, tgt, station, m.parks[arm])
    elif "grasp_local" in p:
        steps = tray_place_steps(p, station=station, arm=arm, park=m.parks[arm], world=m.W)
    else:
        steps = K.place_steps(arm, p, tgt, station, m.parks[arm])
    return steps if presented else from_park(m, arm, steps)


def drop_steps(m, arm, bin_, p):
    st = m.W.stations[bin_]
    suck = (p.get("grasp") or {}).get("tool") == "vacuum"
    rest = (m.belt or {}).get("stage", m.parks)[arm]
    return [("phase", F.APPROACH), ("pose", arm, [st["xy"][0], st["xy"][1], st["drop_z"]], 0.0, K.VAC_SPEED),
            ("phase", F.ACTION), ("custody", arm, None)] + \
        ([("vacuum", arm, "off"), ("await_vent", arm)] if suck else [("grip", arm, "open", None)]) + \
        [("phase", F.VERIFY), ("verify_release", arm), ("payload", arm, 0.0), ("verify_presence", bin_, True),
         ("phase", F.RETREAT), ("pose", arm, rest, 0.0, 0.6)]


def carry_route(m, s, t, p, turn_deg=25):
    """A two-arm carry from station s to t: up over s, a turn half-way at 1.2 m, over t, down onto t."""
    a, b = m.W.stations[s]["xy"], m.W.stations[t]["xy"]
    tgt = m.W.target(t, p)
    mid = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, 1.2]
    return (([a[0], a[1], 1.1], 0), (mid, turn_deg), ([b[0], b[1], 1.1], 0), ([tgt[0], tgt[1], round(tgt[2] + 0.003, 4)], 0))


# ================================================================== the generator
def _zone_tok(z, by=None):
    return {"kind": "zone", "zone": z, **({"by": by} if by else {})}


def _zone_arcs(zs, owner):
    """Claim every zone in zs at start (grant the locks), give them back at completion."""
    return ([Arc(f"ZONE_{z}:free", f"z_{z}") for z in zs], [Out(f"ZONE_{z}:{owner}", token=_zone_tok(z, owner)) for z in zs],
            [Arc(f"ZONE_{z}:{owner}", f"lock_{z}") for z in zs], [Out(f"ZONE_{z}:free", token=_zone_tok(z)) for z in zs])


def _held(arm, tool, dx=0.0):
    def upd(v, res, prm):
        return {"p": {"grasp": {"arm": arm, "dx": dx if tool == "jaws" else 0.0, "tool": tool}, "status": "verified",
                      "grip_force": prm.get("force", 500.0), "evidence": (res or {}).get("evidence")}}
    return upd


def _placed(W, station):
    return lambda v, res, prm: {"p": {"grasp": None, "status": "verified", "evidence": (res or {}).get("evidence"),
                                      "pos": W.target(station, v["p"])}}


def _feasible(arms, cap):
    return lambda p: grasp_ok(p, arms, cap)


def _check(arms, cap=None, pick=True):
    """Live guard of a generated skill: the grasp is feasible for this part, and the hands are empty for a pick."""
    def check(sup, v, prm):
        p = v.get("p")
        if p and cap and not grasp_ok(p, arms, cap):
            return why_not(p, arms, cap)
        if pick:
            full = hands_full(sup.net, arms)
            s = sup.adapter.sensors()
            if full or (s and any(sup._holding(s, a) for a in arms)):
                return "HANDS_FULL", {"arms": arms, "holding": full, "hint": "place what it holds first"}
        return None
    return check


def generate(scene, world=None, extra=None):
    """The cell net for `scene`, as a Recipe the supervisor loads like any other. `world`: a variant of the scene's
    world (other tools, other stations) to generate for instead; its zones are not cached. `extra`: registered skill
    specs to add (registry.py); by default the scene's stored ones (none for a variant world)."""
    from ..recipes import Recipe, SkillT, _generic_arm_skills, need
    m = CellModel(world) if world is not None else model(scene)
    ckey = scene if world is None else None                 # a variant world: computed, never cached
    W = m.W
    skills, report = [], []
    parts = m.parts()

    def skill_zones(steps_for, arm, key=None):
        key = key if ckey else None
        if key and (ckey, key) in _ZCACHE:
            return _ZCACHE[(ckey, key)]
        hit = set()
        for p in parts:
            try:
                steps = steps_for(p)
            except Exception:
                continue
            zs, _ = swept_zones(steps, arm, m.parks, m.zones)
            hit |= set(zs)
        if key:
            _ZCACHE[(ckey, key)] = sorted(hit)
        return sorted(hit)

    for arm in ARMS:
        A = arm.upper()
        for s in m.reach[arm]:
            if m.kind[s] == "table":
                for cap in ("jaws", "cup"):
                    if cap not in m.caps[arm] or not any(grasp_ok(p, [arm], cap) for p in parts):
                        continue
                    tool = "jaws" if cap == "jaws" else "vacuum"
                    at = lambda p, s=s: {**p, "pos": W.target(s, p)}
                    zs = skill_zones(lambda p, s=s, cap=cap: pick_steps(m, arm, s, cap, at(p), {}), arm, ("pick", arm, s, cap))
                    zi, zg, zoi, zoo = _zone_arcs(zs, arm)
                    name = f"{A}_PICK_{s}" + ("_CUP" if cap == "cup" else "")
                    skills.append(need(SkillT(
                        name, [arm], "PICK", s,
                        inputs=[Arc(f"READY@{arm}", "arm"), Arc(f"PART@{s}", "p", {"part": "$part"})] + zi,
                        grants=zg, ok_in=zoi,
                        ok_out=[Out(f"READY@{arm}", "arm"), Out(f"HELD@{arm}", "p"),
                                Out(f"FREE@{s}", token={"kind": "station", "station": s})] + zoo,
                        steps=lambda v, prm, s=s, cap=cap, arm=arm: pick_steps(m, arm, s, cap, v["p"], prm),
                        update=lambda v, res, prm, tool=tool, arm=arm: _held(arm, tool, _dx(arm, v["p"]))(v, res, prm),
                        check=_check([arm], cap), meta={"tool": tool, "feasible": _feasible([arm], cap), "zones": zs,
                                                        "generated": True}), arm, cap))
                    report.append((name, zs))
            # PLACE (a table: into its free slot; a bin: dropped in)
            zs = skill_zones(lambda p, s=s: place_steps(m, arm, s, {**p, "grasp": {"arm": arm, "tool": "jaws"}}), arm,
                             ("place", arm, s))
            zi, zg, zoi, zoo = _zone_arcs(zs, arm)
            free = [Arc(f"FREE@{s}", "st")] if m.kind[s] == "table" else []
            skills.append(SkillT(
                f"{A}_PLACE_{s}", [arm], "PLACE", s,
                inputs=[Arc(f"READY@{arm}", "arm"), Arc(f"HELD@{arm}", "p", {"part": "$part"})] + free + zi,
                grants=zg, ok_in=zoi, ok_out=[Out(f"READY@{arm}", "arm"), Out(f"PART@{s}", "p")] + zoo,
                steps=lambda v, prm, s=s, arm=arm: place_steps(m, arm, s, v["p"]), update=_placed(W, s),
                meta={"zones": zs, "generated": True}))
            report.append((f"{A}_PLACE_{s}", zs))
    # two-arm skills over the shared stations (both arms' jaws); every zone is held from grasp to release
    if all("jaws" in m.caps[a] for a in ARMS) and any(grasp_ok(p, ARMS, "jaws") for p in parts) and m.shared:
        allz = sorted(m.zone_of[s] for s in m.shared)
        both = list(ARMS)
        for s in m.shared:
            zi, zg, _, _ = _zone_arcs(allz, "ab")
            skills.append(need(need(SkillT(
                f"SYNC_GRASP_{s}", both, "SYNC_GRASP", s,
                inputs=[Arc("READY@a", "arm_a"), Arc("READY@b", "arm_b"), Arc(f"PART@{s}", "p", {"part": "$part"})] + zi,
                grants=zg, ok_out=[Out("READY@a", "arm_a"), Out("READY@b", "arm_b"), Out(f"HELD@ab@{s}", "p")],
                steps=lambda v, prm: K.sync_grasp_steps(v["p"], force=prm.get("force", 500.0)),
                update=lambda v, res, prm: {"p": {"grasp": {"arm": "ab"}, "status": "verified",
                                                  "grip_force": prm.get("force", 500.0), "evidence": (res or {}).get("evidence")}},
                check=_check(both, "jaws"), meta={"feasible": _feasible(both, "jaws"), "zones": allz, "generated": True}),
                "a", "jaws"), "b", "jaws"))
            for src in [x for x in m.shared if x != s] + [None]:         # from over another station, or from anywhere
                frm = f"HELD@ab@{src}" if src else "HELD@ab"
                skills.append(need(need(SkillT(
                    f"SYNC_CARRY_{src}_{s}" if src else f"SYNC_CARRY_{s}", both, "SYNC_CARRY", s,
                    inputs=[Arc("READY@a", "arm_a"), Arc("READY@b", "arm_b"), Arc(frm, "p", {"part": "$part"}),
                            Arc(f"FREE@{s}", "st")],
                    ok_out=[Out("READY@a", "arm_a"), Out("READY@b", "arm_b"), Out(f"HELD@ab@{s}", "p")]
                    + ([Out(f"FREE@{src}", token={"kind": "station", "station": src})] if src else []),
                    steps=lambda v, prm, s=s, src=src: K.sync_carry_steps(
                        v["p"], _route(m, src, s, v["p"], prm.get("turn_deg", 25)), prm.get("follower_soft", True), s),
                    update=lambda v, res, prm, s=s: {"p": {"pos": W.target(s, v["p"]), "evidence": (res or {}).get("evidence")}},
                    meta={"generated": True}), "a", "jaws"), "b", "jaws"))
            _, _, zoi, zoo = _zone_arcs(allz, "ab")
            skills.append(need(need(SkillT(
                f"SYNC_RELEASE_{s}", both, "SYNC_RELEASE", s,
                inputs=[Arc("READY@a", "arm_a"), Arc("READY@b", "arm_b"), Arc(f"HELD@ab@{s}", "p", {"part": "$part"})],
                ok_in=zoi, ok_out=[Out("READY@a", "arm_a"), Out("READY@b", "arm_b"), Out(f"PART@{s}", "p")] + zoo,
                steps=lambda v, prm, s=s: K.sync_release_steps(v["p"], s, m.parks),
                update=lambda v, res, prm, s=s: {"p": {"grasp": None, "status": "verified", "evidence": (res or {}).get("evidence"),
                                                       "pos": W.target(s, v["p"])}},
                meta={"generated": True}), "a", "jaws"), "b", "jaws"))
    skills += _process_skills(m)
    skills += _belt_skills(m)
    from . import registry
    for spec in (extra if extra is not None else (registry.registered(scene) if world is None else [])):
        skills.append(registry.build(m, spec, taken={s.name for s in skills}))
    skills += _generic_arm_skills()
    initial = [("READY@a", {"kind": "arm", "arm": "a"}), ("READY@b", {"kind": "arm", "arm": "b"})] + \
              [(f"ZONE_{z}:free", _zone_tok(z)) for z in m.zones]
    belt = W.extra.get("belt_axis") is not None
    r = Recipe(f"cell:{scene}", f"Cell net · {scene} (generated: {len(skills)} skills, {len(m.zones)} zones)",
               m.zones, list(W.stations), initial, skills, W.capacity, list(W.parts), _layout(m, skills),
               goal=lambda c: True, scene=scene,
               notes="generated from the cell: reach, shared stations, zones, tools; the job is a goal (goals.py)")
    r.parks = m.parks
    r.cell = m
    if belt:
        from ..recipes import s3 as recipes_s3
        r.on_tick = recipes_s3.on_tick
        r.belt, r.allocate = m.belt, belt_allocate
        r.skel_internal = [("ALLOCATE_A", {"BELT": 1}, {"QUEUE@a": 1}), ("ALLOCATE_B", {"BELT": 1}, {"QUEUE@b": 1}),
                           ("DEALLOCATE_A", {"QUEUE@a": 1}, {"BELT": 1}), ("DEALLOCATE_B", {"QUEUE@b": 1}, {"BELT": 1}),
                           ("MISS_BELT", {"BELT": 1}, {"PART@bin_end": 1}),
                           ("MISS_QA", {"QUEUE@a": 1}, {"PART@bin_end": 1}), ("MISS_QB", {"QUEUE@b": 1}, {"PART@bin_end": 1})]
        r.skel_initial = [("BELT", 2)]
        goal_places = ("BELT", "QUEUE@a", "QUEUE@b", "HELD@a", "HELD@b", "PART?unverified")
        r.goal = lambda c: all(c.get(p, 0) == 0 for p in goal_places) and not any(v for k, v in c.items() if k.startswith("RUN:"))
    return r


def _route(m, src, t, p, turn):
    if src is None:                                     # held by both somewhere (after a recovery): from where it is
        x, y = p["pos"][0], p["pos"][1]
        tgt = m.W.target(t, p)
        b = m.W.stations[t]["xy"]
        return (([x, y, 1.1], 0), ([(x + b[0]) / 2, (y + b[1]) / 2, 1.2], turn), ([b[0], b[1], 1.1], 0),
                ([tgt[0], tgt[1], round(tgt[2] + 0.003, 4)], 0))
    return carry_route(m, src, t, p, turn)


# ------------------------------------------------------------------ modules: a process point, a conveyor
def _process_skills(m):
    """A process point (W.extra["process"]): the holder PRESENTS a part there, the processor works its sides one
    at a time while the holder is interlocked, the holder INDEXES between sides, and takes the part away again
    (PLACE from PRESENTED). One set of these per (holder, processor) pair the world allows (CellModel.process
    roles), so the planner chooses who holds and who processes. Work orders (one token per side) come from the
    GOAL's process steps, not the net."""
    from ..recipes import SkillT, need
    out = []
    for name, pr in m.process.items():
        roles = pr["roles"]
        n = int(pr.get("sides", 1))
        step_deg = 360.0 / n if n > 1 else 0.0
        accepts = set(pr.get("accepts") or [])
        ok_part = lambda p, accepts=accepts: not accepts or p.get("sku") in accepts
        many = len({h for h, _ in roles}) > 1
        who = (lambda h: {"holder": h}) if many else (lambda h: {})     # which holder presented it, when it matters
        for h in sorted({h for h, _ in roles}):
            H = h.upper()
            out.append(SkillT(
                f"{H}_PRESENT" + ("" if len(m.process) == 1 else f"_{name.upper()}"), [h], "PRESENT", None,
                inputs=[Arc(f"READY@{h}", "arm"), Arc(f"HELD@{h}", "p", {"part": "$part"})],
                ok_out=[Out(f"READY@{h}", "arm"), Out("PRESENTED", "p")],
                steps=lambda v, prm, pr=pr, h=h: [("phase", F.APPROACH), ("pose", h, pr["point"], 0.0, 0.35), ("phase", F.RETREAT)],
                update=lambda v, res, prm, pr=pr, h=h, step_deg=step_deg, name=name: {"p": {
                    "side": 0, "holder": h, "process": name, "index_deg": step_deg,
                    "pos": [pr["point"][0], pr["point"][1], pr["point"][2] - 0.055]}},
                check=lambda sup, v, prm, ok_part=ok_part, accepts=accepts: None if ok_part(v["p"]) else
                ("NOT_PROCESSABLE", {"part": v["p"]["part"], "accepts": sorted(accepts)}),
                meta={"feasible": ok_part, "generated": True, "process": name, "holder": h}))
        for h, b in roles:
            H, B, Z = h.upper(), b.upper(), pr["zone_of"][b]
            sfx = "" if len(roles) == 1 else f"_FOR_{H}"
            out.append(need(SkillT(
                f"{B}_DISPENSE{sfx}", [b], "DISPENSE", None,
                inputs=[Arc(f"READY@{b}", "arm"), Arc(f"READY@{h}", "arm_a"),
                        Arc("PRESENTED", "p", {"part": "$part", "side": "$side", **who(h)}),
                        Arc("SEAM_TODO", "s", {"part": "$part", "side": "$side"}), Arc(f"ZONE_{Z}:free", "z")],
                grants=[Out(f"ZONE_{Z}:{b}", token=_zone_tok(Z, b))], ok_in=[Arc(f"ZONE_{Z}:{b}", "lock")],
                ok_out=[Out(f"READY@{b}", "arm"), Out(f"READY@{h}", "arm_a"), Out("PRESENTED", "p"), Out("SEAM_DONE", "s"),
                        Out(f"ZONE_{Z}:free", token=_zone_tok(Z))],
                steps=lambda v, prm, pr=pr, h=h, b=b: dispense_steps(m, pr, h, b, v["p"], v["s"]),
                update=lambda v, res, prm: {"s": {"done": True, "bead": ((res or {}).get("evidence") or {}).get("seam")}},
                on_fail=dispense_fail(h, b), fail_skel=[{f"READY@{h}": 1, f"FAULT@{b}": 1, "PRESENTED": 1, "SEAM_TODO": 1}],
                meta={"generated": True, "process": name, "holder": h, "processor": b}), b, pr["tool"]))
        for h in sorted({h for h, _ in roles}):
            H = h.upper()
            Zs = sorted({pr["zone_of"][b] for hh, b in roles if hh == h})    # turning the part: every processor stays out
            zi, zg, zoi, zoo = _zone_arcs(Zs, h)
            out.append(SkillT(
                f"{H}_INDEX" + ("" if len(m.process) == 1 else f"_{name.upper()}"), [h], "INDEX", None,
                inputs=[Arc(f"READY@{h}", "arm"), Arc("PRESENTED", "p", {"part": "$part", "side": "$side", **who(h)}),
                        Arc("SEAM_DONE", "s", {"part": "$part", "side": "$side"})] + zi,
                grants=zg, ok_in=zoi,
                ok_out=[Out(f"READY@{h}", "arm"), Out("PRESENTED", "p", set={"side": lambda bb, ctx: bb["p"]["side"] + 1}),
                        Out("SEAM_DONE", "s")] + zoo,
                steps=lambda v, prm, pr=pr, h=h, step_deg=step_deg: index_steps(pr, h, v["p"], step_deg),
                check=lambda sup, v, prm, n=n: check_index(v["p"], n),
                on_fail=lambda v, code, d, h=h: [(f"FAULT@{h}", v["arm"]), ("SEAM_DONE", v["s"]),
                                            ("PART?unverified", {**v["p"], "status": "stale", "last_place": "PRESENTED",
                                                                 "evidence": {"failed": code, **d}})],
                fail_skel=[{f"FAULT@{h}": 1, "SEAM_DONE": 1, "PART?unverified": 1}],
                meta={"generated": True, "process": name, "sides": n, "holder": h}))
            for s in m.reach[h]:
                if m.kind[s] != "table":
                    continue
                out.append(SkillT(
                    f"{H}_PLACE_{s}_FROM_{name.upper()}", [h], "PLACE", s,
                    inputs=[Arc(f"READY@{h}", "arm"), Arc("PRESENTED", "p", {"part": "$part", **who(h)})] + zi
                    + [Arc(f"FREE@{s}", "st")],
                    grants=zg, ok_in=zoi,
                    ok_out=[Out(f"READY@{h}", "arm"), Out(f"PART@{s}", "p")] + zoo,
                    steps=lambda v, prm, s=s, h=h: place_steps(m, h, s, v["p"], presented=True),
                    on_fail=lambda v, code, d, h=h: [(f"FAULT@{h}", v["arm"]),
                                                ("PART?unverified", {**v["p"], "status": "stale", "last_place": "PRESENTED",
                                                                     "evidence": {"failed": code, **d}})],
                    update=lambda v, res, prm, s=s: {"p": {"grasp": None, "status": "verified", "pos": m.W.target(s, v["p"]),
                                                           "holder": None, "evidence": (res or {}).get("evidence")}},
                    meta={"generated": True, "process": name, "holder": h}))
    return out


def dispense_steps(m, pr, h, b, p, s):
    """The processor lays one seam on the edge of the held part that faces it (the executor computes the edge from
    where the holder's tool really is), then goes back to its park and leaves the process zone."""
    pt = pr["point"]
    side = float(np.sign(kin.BASE[b][0, 3] - pt[0]))
    edge_guess = [pt[0] + side * 0.17, pt[1] - 0.1, pt[2] + 0.05]
    return [
        ("phase", F.APPROACH),
        ("seam_guess", b, edge_guess),                       # the shield's dry run checks this; the executor computes
        ("phase", F.ACTION),
        ("dispense_seam", b, h, s["side"], s.get("resume_from", 0.0), p),
        ("phase", F.VERIFY),
        ("phase", F.RETREAT),
        ("pose", b, m.parks[b], 0.0, 0.5),
        ("zone_exit", b),
    ]


def index_steps(pr, h, p, step_deg):
    return [("phase", F.APPROACH), ("pose", h, pr["point"], step_deg * (p["side"] + 1), 0.25), ("phase", F.RETREAT)]


def check_index(p, sides):
    if p.get("side", 0) >= sides - 1:
        return "ALL_SIDES_DONE", {"side": p["side"], "hint": "PLACE the part"}
    return None


def dispense_fail(h, b):
    def on_fail(v, code, detail):
        """A paused seam goes back to the to-do place with how far its bead got; the holder, still holding, is free
        again; the processor needs recovery (its nozzle is down at the part)."""
        prog = float(detail.get("progress", v["s"].get("resume_from", 0.0)) or 0.0)
        return [(f"READY@{h}", v["arm_a"]), (f"FAULT@{b}", v["arm"]), ("PRESENTED", v["p"]),
                ("SEAM_TODO", {**v["s"], "resume_from": round(min(prog, 0.95), 3), "paused": code})]
    return on_fail


def _belt_skills(m):
    """A conveyor (W.extra belt_*): the camera tracking, lane allocation and suction intercept of recipes_s3, with
    the belt as one shared zone. Bins are ordinary place-only stations of the generated net."""
    if m.W.extra.get("belt_axis") is None:
        return []
    from ..recipes import s3 as recipes_s3
    return [st for st in recipes_s3.s3_sort().skills if st.skill == "PICK_BELT"]


def belt_allocate(sup, conv, s_now):
    """The cell net's belt scheduler (called from recipes_s3.on_tick each tick).
      - a part queued for an arm that can no longer take it (the arm faulted, or the part will be past its window
        before it could get there) goes back on the belt, for the other arm or the catch bin;
      - a tracked part goes to an arm that is FREE now (idle, hands empty, nothing queued), reaches a bin its
        class may go to by the job's rule, and will still have the part in its window: the nearer arm of those,
        the most downstream part first. Its target bin is the first such bin of the rule.
    So which arm takes a part is decided when an arm can take it, not by the lane it landed in."""
    from ..recipes import s3 as S3
    net, r = sup.net, sup.recipe
    m, win = r.cell, r.belt["window"]
    rule = S3.sort_rule(sup)
    ahead = conv["speed"] * S3.ALLOC_AHEAD_S
    for a in ARMS:
        for tok in list(net.places.get(f"QUEUE@{a}", [])):
            if tok.get("kind") != "part":
                continue
            faulted = bool(net.places.get(f"FAULT@{a}"))
            late = win[a] is None or S3._pred_at(tok, s_now + ahead)[1] < win[a][0]
            if faulted or late:
                net.apply("DEALLOCATE", [(f"QUEUE@{a}", tok)],
                          [("BELT", {**tok, "lane_arm": None, "target_bin": None})], t_now=sup.now(),
                          note=f"{tok['part']}: {a} {'faulted' if faulted else 'too late'}")
    free = {a for a in ARMS if net.places.get(f"READY@{a}") and not hands_full(net, [a])
            and not net.places.get(f"QUEUE@{a}")}
    if not free:
        return
    cands = sorted((t for p, t in net.find(lambda t: t.get("kind") == "part") if p == "BELT"),
                   key=lambda t: S3._pred_at(t, s_now)[1])
    for tok in cands:
        if not free:
            break
        if tok.get("status") != "verified" or tok.get("n_seen", 0) < S3.MIN_SEEN:
            continue
        y_later = S3._pred_at(tok, s_now + ahead)[1]
        options = []
        for a in sorted(free):
            bins = [b for b in rule.get(tok.get("cls"), []) if b in m.reach[a]]
            if bins and win[a] and y_later >= win[a][0]:
                options.append((abs(float(kin.BASE[a][0, 3]) - tok["pos0"][0]), a, bins[0]))
        if not options:
            continue
        _, a, b = min(options)
        net.apply("ALLOCATE", [("BELT", tok)], [(f"QUEUE@{a}", {**tok, "target_bin": b, "lane_arm": a})],
                  t_now=sup.now(), note=f"{tok['part']} -> {a} ({b})")
        free.discard(a)


# ------------------------------------------------------------------ layout for the live view
def _label(st):
    """A short label for the live view: who, what, where (the full name is in the tooltip)."""
    who = "AB" if len(st.arms) == 2 else st.arms[0].upper()
    what = {"SYNC_GRASP": "GRASP", "SYNC_CARRY": "CARRY", "SYNC_RELEASE": "RELEASE"}.get(st.skill, st.skill)
    cup = " cup" if st.name.endswith("_CUP") else ""
    if st.skill == "SYNC_CARRY":
        src = next((a.place for a in st.inputs if a.var == "p"), "")
        frm = src.split("@")[-1] if src.count("@") == 2 else "?"
        return f"{who} {what} {_short(frm)}→{_short(st.station)}"
    return f"{who} {what}{cup}"


def _short(s):
    return (s or "").replace("stand_", "S").replace("table_", "T").replace("bin_", "")


def _layout(m, skills):
    """Places: stations left to right by who reaches them (A's own, shared, B's own), the hands under them, the
    two-arm holds under the shared stations, arms, zones and faults at the bottom. Transitions: between the part
    places they move a part between, stacked when several share a pair."""
    W = m.W
    own_a = [s for s in m.reach["a"] if s not in m.shared]
    own_b = [s for s in m.reach["b"] if s not in m.shared]
    rest = [s for s in W.stations if s not in own_a + own_b + m.shared]
    cols = own_a + ["HELD@a"] + m.shared + ["HELD@b"] + own_b + rest
    belt = W.extra.get("belt_axis") is not None
    width = max(760, 175 * len(cols))
    P = {}
    x = lambda i: 60 + i * (width - 120) / max(1, len(cols) - 1)
    for i, c in enumerate(cols):
        P[c if c.startswith("HELD@") else f"PART@{c}"] = [round(x(i)), 270 if c.startswith("HELD@") else 50]
    for s in m.shared:
        P[f"HELD@ab@{s}"] = [P[f"PART@{s}"][0], 400]
    if m.shared and any(st.skill == "SYNC_CARRY" for st in skills):
        P["HELD@ab"] = [round(sum(P[f"PART@{s}"][0] for s in m.shared) / len(m.shared)), 520]
    mid = round(width / 2)
    if m.process:
        P["PRESENTED"] = [mid, 400]
        P["SEAM_TODO"], P["SEAM_DONE"] = [mid - 150, 520], [mid + 150, 520]
    if belt:
        P["BELT"], P["QUEUE@a"], P["QUEUE@b"] = [mid, 50], [mid - 170, 160], [mid + 170, 160]
    P["READY@a"], P["READY@b"] = [P["HELD@a"][0], 400], [P["HELD@b"][0], 400]
    bottom = 620
    P["FAULT@a"], P["FAULT@b"], P["PART?unverified"] = [50, bottom], [width - 50, bottom], [mid, bottom]
    zs = list(m.zones)
    for i, z in enumerate(zs):
        P[f"ZONE_{z}:free"] = [round(mid - 150 * (len(zs) - 1) / 2 + 150 * i - (90 if len(zs) == 1 else 0)), bottom - 70]
    T, labels, groups = {}, {}, {}
    for st in skills:
        if st.skill in ("HOME", "MOVE_TO", "TOOL_CHANGE"):
            continue
        src = next((a.place for a in st.inputs if a.var == "p"), None)
        dst = next((o.place for o in st.ok_out if o.var == "p"), None)
        if src not in P or dst not in P:
            continue
        groups.setdefault(tuple(sorted([src, dst])), []).append((st, src, dst))
    for (pa, pb), sts in groups.items():
        n = len(sts)
        for i, (st, src, dst) in enumerate(sts):
            mx, my = (P[src][0] + P[dst][0]) / 2, (P[src][1] + P[dst][1]) / 2
            if src == dst:
                my += 60
            T[st.name] = [round(mx), round(my + (i - (n - 1) / 2) * 30)]
            labels[st.name] = _label(st)
    return {"places": P, "transitions": T, "labels": labels, "size": [width, bottom + 50], "compact": True}


# ================================================================== comparison with the hand-written recipes
def compare(scene):
    """Every hand-written transition of this scene's recipes should have a generated counterpart (same skill, arms,
    station). Differences are listed: what the generated net adds, and anything it lacks."""
    from ..recipes import REGISTRY, _register_scenes
    _register_scenes()
    gen = generate(scene)
    have = {(st.skill, tuple(sorted(st.arms)), st.station) for st in gen.skills}
    out = {}
    for name, mk in REGISTRY.items():
        if name.startswith("cell:"):
            continue
        r = mk()
        if r.scene != scene:
            continue
        hand = {(st.skill, tuple(sorted(st.arms)), st.station) for st in r.skills if "~" not in st.name}
        out[name] = {"hand_written": len(hand), "covered": len(hand & have), "missing": sorted(map(str, hand - have))}
    return {"generated_skills": len(gen.skills), "recipes": out}


def main(argv):
    scenes = argv or list(WORLDS)
    out = {}
    for sc in scenes:
        m = model(sc)
        r = generate(sc)
        out[sc] = {"analysis": m.report(), "skills": [[st.name, st.meta.get("zones", [])] for st in r.skills
                                                      if st.skill not in ("HOME", "MOVE_TO")],
                   "vs_hand_written": compare(sc)}
    print(json.dumps(out, indent=1, default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
