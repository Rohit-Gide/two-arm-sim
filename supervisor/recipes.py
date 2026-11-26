"""Recipe registry: a recipe is a Petri-net topology (generic places; typed part tokens), the zones and stations it
binds to this cell, the skill steps each transition runs, and a layout for the live view.

The net never names a specific part: transitions bind `$part` from the token, so the same recipe runs any part
whose token carries its size and mass (CONTRACT.md §5)."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable

from twoarm import scene as S

from . import skills as K
from .petri import Arc, Out

ARMS = ("a", "b")
PARKS = {"a": [-0.45, 0.35, 1.15], "b": [0.75, -0.35, 1.15]}     # outside zone H, and B reaches table B without crossing it
#: station -> (believed part-centre xy, top z, fixture-name prefix for the virtual presence sensor)
STATIONS = {
    "table_a": ([-0.95, 1.00], 0.75, "table_a"),
    "table_b": ([0.95, -1.00], 0.75, "table_b"),
    "stand_1": ([0.00, 0.55], 0.70, "stand_1"),
    "stand_2": ([0.00, -0.55], 0.70, "stand_2"),
}


def part_token(name, station, sku):
    p = S.PARTS[name]
    xy, top, _ = STATIONS[station]
    if name == "bar" and station == "table_a":
        xy = list(p["pos"][:2])                             # the layout's own number
    return {"kind": "part", "part": name, "sku": sku, "mass": p["mass"], "size": list(p["size"]),
            "pos": [xy[0], xy[1], round(top + p["size"][2] / 2, 4)], "grasp": None, "status": "verified",
            "evidence": {"source": "layout"}, "t": 0.0}


#: the whole cell, whatever recipe runs: every part and where the LAYOUT puts it. This is only a HINT, used after a
#: reset commanded through the supervisor or on a first start; the sensors confirm it before anything trusts it.
WORLD_PARTS = ["bar", "beam"]


def nominal_world():
    return [("PART@table_a", part_token("bar", "table_a", "BAR-500x50")),
            ("PART@stand_1", part_token("beam", "stand_1", "BILLET-1200x80"))]


def station_target(station, p):
    xy, top, _ = STATIONS[station]
    return [xy[0], xy[1], round(top + p["size"][2] / 2, 4)]


@dataclass
class SkillT:
    name: str
    arms: list
    skill: str
    station: str | None
    inputs: list                    # start inputs
    grants: list = field(default_factory=list)      # outputs at start (zone locks)
    ok_in: list = field(default_factory=list)       # consumed at completion (the zone locks)
    ok_out: list = field(default_factory=list)
    steps: Callable = None          # steps(binding_vars, params) -> step list
    update: Callable = None         # update(binding_vars, result, params) -> {var: token fields to set}
    meta: dict = field(default_factory=dict)


@dataclass
class Recipe:
    name: str
    title: str
    zones: dict
    stations: list
    initial: list                   # [(place, token)]
    skills: list
    capacity_stations: list
    parts: list
    layout: dict
    goal: Callable                  # goal(counts) -> bool, for the offline analysis
    notes: str = ""
    # `initial` holds only arms and zones: parts and station occupancy are the WORLD's, not the recipe's


def _zone_tok(z, by=None):
    return {"kind": "zone", "zone": z, **({"by": by} if by else {})}


def _generic_arm_skills():
    """HOME and MOVE_TO for each arm, in every recipe: they move nothing but the arm, so they only need the arm."""
    out = []
    for a in ARMS:
        out.append(SkillT(f"{a.upper()}_HOME", [a], "HOME", None, inputs=[Arc(f"READY@{a}", "arm")],
                          ok_out=[Out(f"READY@{a}", "arm")], steps=lambda v, prm, a=a: K.home_steps(a)))
        out.append(SkillT(f"{a.upper()}_MOVE_TO", [a], "MOVE_TO", None, inputs=[Arc(f"READY@{a}", "arm")],
                          ok_out=[Out(f"READY@{a}", "arm")],
                          steps=lambda v, prm, a=a: K.move_to_steps(a, prm["pos"], prm.get("yaw", 0.0), prm.get("speed", 0.5))))
    return out


# ------------------------------------------------------------------ S2: hand-over through stand pair 2
def s2_handover() -> Recipe:
    Z = "H"
    zones = {Z: {"x": [-0.55, 0.55], "y": [-0.95, -0.15], "z": [0.0, 1.6]}}

    def held(arm, dx, tool="jaws"):
        def upd(v, res, prm):
            t = prm.get("tool", tool)
            return {"p": {"grasp": {"arm": arm, "dx": 0.0 if t == "vacuum" else dx, "tool": t}, "status": "verified",
                          "grip_force": prm.get("force", 500.0), "evidence": res["evidence"]}}
        return upd

    def a_pick(v, prm):        # S2 as in the architecture document: arm A picks by SUCTION (jaws if asked)
        if prm.get("tool", "vacuum") == "vacuum":
            return K.vac_pick_steps("a", v["p"], PARKS["a"])
        return K.pick_steps("a", v["p"], -0.15, PARKS["a"], prm.get("force", 500.0))

    def a_place(v, prm):
        if (v["p"].get("grasp") or {}).get("tool") == "vacuum":
            return K.vac_place_steps("a", v["p"], station_target("stand_2", v["p"]), "stand_2", PARKS["a"])
        return K.place_steps("a", v["p"], station_target("stand_2", v["p"]), "stand_2", PARKS["a"])

    def placed(station):
        return lambda v, res, prm: {"p": {"grasp": None, "status": "verified", "evidence": res["evidence"],
                                          "pos": station_target(station, v["p"])}}

    skills = [
        SkillT("A_PICK", ["a"], "PICK", "table_a",
               inputs=[Arc("READY@a", "arm"), Arc("PART@table_a", "p", {"part": "$part"})],
               ok_out=[Out("READY@a", "arm"), Out("HELD@a", "p"),
                       Out("FREE@table_a", token={"kind": "station", "station": "table_a"})],
               steps=a_pick, update=held("a", -0.15, "vacuum")),
        SkillT("A_PLACE", ["a"], "PLACE", "stand_2",
               inputs=[Arc("READY@a", "arm"), Arc("HELD@a", "p", {"part": "$part"}), Arc(f"ZONE_{Z}:free", "z"),
                       Arc("FREE@stand_2", "st")],
               grants=[Out(f"ZONE_{Z}:a", token=_zone_tok(Z, "a"))],
               ok_in=[Arc(f"ZONE_{Z}:a", "lock")],
               ok_out=[Out("READY@a", "arm"), Out("PART@stand_2", "p"), Out(f"ZONE_{Z}:free", token=_zone_tok(Z))],
               steps=a_place, update=placed("stand_2")),
        SkillT("B_PICK", ["b"], "PICK", "stand_2",
               inputs=[Arc("READY@b", "arm"), Arc("PART@stand_2", "p", {"part": "$part"}), Arc(f"ZONE_{Z}:free", "z")],
               grants=[Out(f"ZONE_{Z}:b", token=_zone_tok(Z, "b"))],
               ok_in=[Arc(f"ZONE_{Z}:b", "lock")],
               ok_out=[Out("READY@b", "arm"), Out("HELD@b", "p"), Out(f"ZONE_{Z}:free", token=_zone_tok(Z)),
                       Out("FREE@stand_2", token={"kind": "station", "station": "stand_2"})],
               steps=lambda v, prm: K.pick_steps("b", v["p"], 0.15, PARKS["b"], prm.get("force", 500.0)),
               update=held("b", 0.15)),
        SkillT("B_PLACE", ["b"], "PLACE", "table_b",
               inputs=[Arc("READY@b", "arm"), Arc("HELD@b", "p", {"part": "$part"}), Arc("FREE@table_b", "st")],
               ok_out=[Out("READY@b", "arm"), Out("PART@table_b", "p")],
               steps=lambda v, prm: K.place_steps("b", v["p"], station_target("table_b", v["p"]), "table_b", PARKS["b"]),
               update=placed("table_b")),
    ] + _generic_arm_skills()

    initial = [("READY@a", {"kind": "arm", "arm": "a"}), ("READY@b", {"kind": "arm", "arm": "b"}),
               (f"ZONE_{Z}:free", _zone_tok(Z))]
    layout = {
        "places": {"PART@table_a": [40, 60], "HELD@a": [196, 60], "PART@stand_2": [352, 60], "HELD@b": [508, 60],
                   "PART@table_b": [664, 60], "READY@a": [196, 175], "FREE@stand_2": [352, 165],
                   "FREE@table_a": [40, 165], "FREE@table_b": [664, 165],
                   f"ZONE_{Z}:a": [262, 240], f"ZONE_{Z}:free": [352, 262], f"ZONE_{Z}:b": [442, 240],
                   "READY@b": [508, 175], "FAULT@a": [40, 262], "FAULT@b": [664, 262], "PART?unverified": [560, 290]},
        "transitions": {"A_PICK": [118, 60], "A_PLACE": [274, 60], "B_PICK": [430, 60], "B_PLACE": [586, 60]},
        "size": [700, 335],
    }
    return Recipe("s2_handover", "S2 · hand-over through stand pair 2", zones, list(STATIONS),
                  initial, skills, list(STATIONS), ["bar"], layout,
                  goal=lambda c: c.get("PART@table_b", 0) >= 1,
                  notes="bar: table A → arm A → stand pair 2 (zone H) → arm B → table B")


# ------------------------------------------------------------------ S1: two arms carry the beam
ROUTE = (([0, 0.55, 1.1], 0), ([0, 0, 1.2], 25), ([0, -0.55, 1.1], 0), ([0, -0.55, 0.743], 0))


def route(turn_deg=25):
    """The carry, turning the beam turn_deg about the vertical at mid-way."""
    return tuple((p, turn_deg if y else 0) for p, y in ROUTE)


def s1_beam() -> Recipe:
    Z = "S"
    zones = {Z: {"x": [-0.75, 0.75], "y": [-0.9, 0.9], "z": [0.0, 1.0]}}
    both = ["a", "b"]
    skills = [
        SkillT("SYNC_GRASP", both, "SYNC_GRASP", "stand_1",
               inputs=[Arc("READY@a", "arm_a"), Arc("READY@b", "arm_b"), Arc("PART@stand_1", "p", {"part": "$part"}),
                       Arc(f"ZONE_{Z}:free", "z")],
               grants=[Out(f"ZONE_{Z}:ab", token=_zone_tok(Z, "ab"))],
               ok_out=[Out("READY@a", "arm_a"), Out("READY@b", "arm_b"), Out("HELD@ab", "p"),
                       Out("FREE@stand_1", token={"kind": "station", "station": "stand_1"})],
               steps=lambda v, prm: K.sync_grasp_steps(v["p"], force=prm.get("force", 500.0)),
               update=lambda v, res, prm: {"p": {"grasp": {"arm": "ab"}, "status": "verified",
                                                  "grip_force": prm.get("force", 500.0), "evidence": res["evidence"]}}),
        SkillT("SYNC_CARRY", both, "SYNC_CARRY", "stand_2",
               inputs=[Arc("READY@a", "arm_a"), Arc("READY@b", "arm_b"), Arc("HELD@ab", "p", {"part": "$part"}),
                       Arc("FREE@stand_2", "st")],
               ok_out=[Out("READY@a", "arm_a"), Out("READY@b", "arm_b"), Out("HELD@ab@stand_2", "p")],
               steps=lambda v, prm: K.sync_carry_steps(v["p"], route(prm.get("turn_deg", 25)), prm.get("follower_soft", True),
                                                       "stand_2"),
               update=lambda v, res, prm: {"p": {"pos": station_target("stand_2", v["p"]), "evidence": res["evidence"]}}),
        SkillT("SYNC_RELEASE", both, "SYNC_RELEASE", "stand_2",
               inputs=[Arc("READY@a", "arm_a"), Arc("READY@b", "arm_b"), Arc("HELD@ab@stand_2", "p", {"part": "$part"})],
               ok_in=[Arc(f"ZONE_{Z}:ab", "lock")],
               ok_out=[Out("READY@a", "arm_a"), Out("READY@b", "arm_b"), Out("PART@stand_2", "p"),
                       Out(f"ZONE_{Z}:free", token=_zone_tok(Z))],
               steps=lambda v, prm: K.sync_release_steps(v["p"], "stand_2", PARKS),
               update=lambda v, res, prm: {"p": {"grasp": None, "status": "verified", "evidence": res["evidence"]}}),
    ] + _generic_arm_skills()
    initial = [("READY@a", {"kind": "arm", "arm": "a"}), ("READY@b", {"kind": "arm", "arm": "b"}),
               (f"ZONE_{Z}:free", _zone_tok(Z))]
    layout = {
        "places": {"PART@stand_1": [35, 60], "HELD@ab": [230, 60], "HELD@ab@stand_2": [430, 60], "PART@stand_2": [655, 60],
                   "READY@a": [230, 180], "READY@b": [430, 180], "FREE@stand_2": [330, 160], "FREE@stand_1": [35, 160],
                   f"ZONE_{Z}:free": [130, 250], f"ZONE_{Z}:ab": [545, 250], "FAULT@a": [35, 250], "FAULT@b": [655, 250],
                   "PART?unverified": [330, 285]},
        "transitions": {"SYNC_GRASP": [130, 60], "SYNC_CARRY": [330, 60], "SYNC_RELEASE": [545, 60]},
        "size": [700, 335],
    }
    return Recipe("s1_beam", "S1 · two arms carry the beam (soft follower)", zones, list(STATIONS), initial,
                  skills, list(STATIONS), ["beam"], layout, goal=lambda c: c.get("PART@stand_2", 0) >= 1,
                  notes="beam 20.7 kg: stand pair 1 → both arms, B in soft float → stand pair 2")


def with_reentry(recipe: Recipe) -> Recipe:
    """For every skill that claims a zone (consumes ZONE_Z:free, grants ZONE_Z:<arms>), add a re-entry variant that
    takes the lock the arm(s) still hold instead. Without it, an arm that faults inside a zone while holding a part
    keeps the lock (correctly) and can then never finish the job: the offline analysis finds that trap."""
    extra = []
    for st in recipe.skills:
        for g in st.grants:
            if not (g.token and g.token.get("kind") == "zone"):
                continue
            free = f"ZONE_{g.token['zone']}:free"
            if not any(a.place == free for a in st.inputs):
                continue
            inputs = [Arc(g.place, a.var, a.where) if a.place == free else a for a in st.inputs]
            extra.append(SkillT(st.name + "~reentry", st.arms, st.skill, st.station, inputs, st.grants, st.ok_in,
                                st.ok_out, st.steps, st.update, {**st.meta, "reentry": True}))
    recipe.skills = recipe.skills + extra
    return recipe


REGISTRY = {"s2_handover": lambda: with_reentry(s2_handover()), "s1_beam": lambda: with_reentry(s1_beam())}
