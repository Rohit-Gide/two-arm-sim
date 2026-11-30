"""S4: asymmetric hold-and-process (scene s4_process).

The architecture document's Scenario 4, on the same engine:
  - arm A picks the 12 kg battery tray by its centre handle and PRESENTS it in front of arm B;
  - arm B seals the edge that faces it (DISPENSE). While it does, arm A is INTERLOCKED: B's run holds A's arm token,
    so nothing can move A (the document's "A holds, B processes");
  - A turns the tray 90 degrees (INDEX) only when the side B just sealed is done and B has left the process zone;
  - four SEAM tokens (one per side) must all be done before A may place the tray on table B: the net counts them;
  - a pressure drop or a lost standoff during a seam is EVT_PROCESS_PAUSE: B stops, the seam goes back to the to-do
    place with its progress, A stays holding; after the fault is cleared and B recovered, the seam RESUMES from where
    the bead stopped.
Coordinated motion is at milestone boundaries (Refinement A): A indexes, then B processes; no shared servo loop.
"""
from __future__ import annotations

from ..engine import fsm as F
from ..execution import skills as K
from ..engine.petri import Arc, Out
from ..cell.world import S4 as W


def tray_pick_steps(p, arm="a", park=None):
    """Take a part by its handle (grasp_local above its centre). The cell net passes the arm and a park to end at."""
    g = [p["pos"][0], p["pos"][1], p["pos"][2] + p.get("grasp_local", [0, 0, 0.055])[2]]
    w = p.get("grasp_width", 0.05)
    return [
        ("phase", F.APPROACH),
        ("grip", arm, "open", None),
        ("pose", arm, [g[0], g[1], g[2] + 0.30], 0.0, 0.5),
        ("line", arm, g, 0.0, 0.15),
        ("phase", F.ACTION),
        ("grip", arm, "close", 500.0),
        ("phase", F.VERIFY),
        ("verify_grasp", arm, w, 500.0),
        ("payload", arm, p["mass"]),
        ("custody", arm, {"width": w, "force": 500.0}),
        ("line", arm, [g[0], g[1], g[2] + 0.03], 0.0, 0.05),
        ("verify_weight", [arm], K.GRIPPER_KG + p["mass"]),
        ("phase", F.RETREAT),
        ("line", arm, [g[0], g[1], g[2] + 0.30], 0.0, 0.15),
    ] + ([("pose", arm, park, 0.0, 0.4)] if park else [])


def present_steps(p):
    return [("phase", F.APPROACH), ("pose", "a", W.extra["present"], 0.0, 0.35), ("phase", F.RETREAT)]


def index_steps(p):
    return [("phase", F.APPROACH), ("pose", "a", W.extra["present"], 90.0 * (p["side"] + 1), 0.25), ("phase", F.RETREAT)]


def dispense_steps(p, s):
    edge_guess = [W.extra["present"][0] + 0.17, W.extra["present"][1] - 0.1, W.extra["present"][2] + 0.05]
    return [
        ("phase", F.APPROACH),
        ("seam_guess", "b", edge_guess),                     # the shield's dry run checks this; the executor computes
        ("phase", F.ACTION),
        ("dispense_seam", "b", "a", s["side"], s.get("resume_from", 0.0), p),
        ("phase", F.VERIFY),
        ("phase", F.RETREAT),
        ("pose", "b", W.parks["b"], 0.0, 0.5),
        ("zone_exit", "b"),
    ]


def tray_place_steps(p, station="table_out", arm="a", park=None, world=None):
    """Put a handled part down on `station`, turned as it was indexed (90 degrees a side)."""
    Wd = world or W
    st = Wd.stations[station]
    gz = st["top"] + p["size"][2] / 2 + p.get("grasp_local", [0, 0, 0.055])[2]
    g = [st["xy"][0], st["xy"][1], gz + 0.004]
    yaw = float(p.get("index_deg") or 90.0) * (p.get("side") or 0)      # the cell net sets index_deg (360 / sides)
    return [
        ("phase", F.APPROACH),
        ("pose", arm, [g[0], g[1], g[2] + 0.30], yaw, 0.35),
        ("verify_clear", station),
        ("line", arm, g, yaw, 0.12),
        ("phase", F.ACTION),
        ("custody", arm, None),
        ("grip", arm, "open", None),
        ("phase", F.VERIFY),
        ("verify_release", arm),
        ("payload", arm, 0.0),
        ("verify_presence", station, True),
        ("phase", F.RETREAT),
        ("line", arm, [g[0], g[1], g[2] + 0.30], yaw, 0.3),
        ("pose", arm, park or Wd.parks[arm], 0.0, 0.6),
    ]


def dispense_fail(v, code, detail):
    """A paused seam goes back to the to-do place with how far its bead got; A, still holding, is free again;
    B needs recovery (its nozzle is down at the tray)."""
    prog = float(detail.get("progress", v["s"].get("resume_from", 0.0)) or 0.0)
    return [("READY@a", v["arm_a"]), ("FAULT@b", v["arm"]), ("PRESENTED", v["p"]),
            ("SEAM_TODO", {**v["s"], "resume_from": round(min(prog, 0.95), 3), "paused": code})]


def check_index(sup, v, prm):
    if v["p"].get("side", 0) >= 3:
        return "ALL_SIDES_DONE", {"side": v["p"]["side"], "hint": "PLACE the tray"}
    return None


def s4_seal():
    from .base import Recipe, SkillT, _generic_arm_skills, _zone_tok, need
    Z = "P"
    zones = {Z: {"x": [0.1, 0.5], "y": [-0.4, 0.4], "z": [0.9, 1.35]}}
    seam_tok = lambda k: {"kind": "seam", "part": "tray", "side": k, "resume_from": 0.0}
    skills = [
        need(SkillT("A_PICK_TRAY", ["a"], "PICK", "table_a",
               inputs=[Arc("READY@a", "arm"), Arc("PART@table_a", "p", {"part": "$part"})],
               ok_out=[Out("READY@a", "arm"), Out("HELD@a", "p"),
                       Out("FREE@table_a", token={"kind": "station", "station": "table_a"})],
               steps=lambda v, prm: tray_pick_steps(v["p"]),
               update=lambda v, res, prm: {"p": {"grasp": {"arm": "a", "dx": 0.0, "tool": "jaws"}, "status": "verified",
                                                 "grip_force": 500.0, "evidence": res["evidence"]}}), "a", "jaws"),
        SkillT("A_PRESENT", ["a"], "PRESENT", None,
               inputs=[Arc("READY@a", "arm"), Arc("HELD@a", "p", {"part": "$part"})],
               ok_out=[Out("READY@a", "arm"), Out("PRESENTED", "p")],
               steps=lambda v, prm: present_steps(v["p"]),
               update=lambda v, res, prm: {"p": {"side": 0, "pos": [W.extra["present"][0], W.extra["present"][1],
                                                                     W.extra["present"][2] - 0.055]}}),
        need(SkillT("B_DISPENSE", ["b"], "DISPENSE", None,
               inputs=[Arc("READY@b", "arm"), Arc("READY@a", "arm_a"), Arc("PRESENTED", "p", {"part": "$part", "side": "$side"}),
                       Arc("SEAM_TODO", "s", {"side": "$side"}), Arc(f"ZONE_{Z}:free", "z")],
               grants=[Out(f"ZONE_{Z}:b", token=_zone_tok(Z, "b"))],
               ok_in=[Arc(f"ZONE_{Z}:b", "lock")],
               ok_out=[Out("READY@b", "arm"), Out("READY@a", "arm_a"), Out("PRESENTED", "p"), Out("SEAM_DONE", "s"),
                       Out(f"ZONE_{Z}:free", token=_zone_tok(Z))],
               steps=lambda v, prm: dispense_steps(v["p"], v["s"]),
               update=lambda v, res, prm: {"s": {"done": True, "bead": res["evidence"].get("seam")}},
               on_fail=dispense_fail,
               fail_skel=[{"READY@a": 1, "FAULT@b": 1, "PRESENTED": 1, "SEAM_TODO": 1}]), "b", "nozzle"),
        SkillT("A_INDEX", ["a"], "INDEX", None,
               inputs=[Arc("READY@a", "arm"), Arc("PRESENTED", "p", {"part": "$part", "side": "$side"}),
                       Arc("SEAM_DONE", "s", {"side": "$side"}), Arc(f"ZONE_{Z}:free", "z")],
               grants=[Out(f"ZONE_{Z}:a", token=_zone_tok(Z, "a"))],          # the tray turns: B stays out
               ok_in=[Arc(f"ZONE_{Z}:a", "lock")],
               ok_out=[Out("READY@a", "arm"), Out("PRESENTED", "p", set={"side": lambda b, ctx: b["p"]["side"] + 1}),
                       Out("SEAM_DONE", "s"), Out(f"ZONE_{Z}:free", token=_zone_tok(Z))],
               steps=lambda v, prm: index_steps(v["p"]), check=check_index,
               on_fail=lambda v, code, d: [("FAULT@a", v["arm"]), ("SEAM_DONE", v["s"]),
                                           ("PART?unverified", {**v["p"], "status": "stale", "last_place": "PRESENTED",
                                                                "evidence": {"failed": code, **d}})],
               fail_skel=[{"FAULT@a": 1, "SEAM_DONE": 1, "PART?unverified": 1}]),
        SkillT("A_PLACE_TRAY", ["a"], "PLACE", "table_out",
               inputs=[Arc("READY@a", "arm"), Arc("PRESENTED", "p", {"part": "$part"})]
               + [Arc("SEAM_DONE", f"s{k}", {"side": k}) for k in range(4)]
               + [Arc(f"ZONE_{Z}:free", "z"), Arc("FREE@table_out", "st")],
               grants=[Out(f"ZONE_{Z}:a", token=_zone_tok(Z, "a"))],
               ok_in=[Arc(f"ZONE_{Z}:a", "lock")],
               ok_out=[Out("READY@a", "arm"), Out("PART@table_out", "p"), Out(f"ZONE_{Z}:free", token=_zone_tok(Z))],
               steps=lambda v, prm: tray_place_steps(v["p"]),
               on_fail=lambda v, code, d: [("FAULT@a", v["arm"])] + [("SEAM_DONE", v[f"s{k}"]) for k in range(4)]
               + [("PART?unverified", {**v["p"], "status": "stale", "last_place": "PRESENTED", "evidence": {"failed": code, **d}})],
               fail_skel=[{"FAULT@a": 1, "SEAM_DONE": 4, "PART?unverified": 1}],
               update=lambda v, res, prm: {"p": {"grasp": None, "status": "verified", "sealed": True,
                                                 "evidence": res["evidence"], "pos": W.target("table_out", v["p"])}}),
    ] + _generic_arm_skills()
    initial = [("READY@a", {"kind": "arm", "arm": "a"}), ("READY@b", {"kind": "arm", "arm": "b"}),
               (f"ZONE_{Z}:free", _zone_tok(Z))] + [("SEAM_TODO", seam_tok(k)) for k in range(4)]
    layout = {
        "places": {"PART@table_a": [30, 60], "HELD@a": [170, 60], "PRESENTED": [330, 60], "PART@table_out": [640, 60],
                   "SEAM_TODO": [330, 250], "SEAM_DONE": [500, 250], "READY@a": [170, 170], "READY@b": [500, 140],
                   f"ZONE_{Z}:free": [640, 200], f"ZONE_{Z}:b": [640, 280], f"ZONE_{Z}:a": [560, 300], "FAULT@a": [30, 200], "FAULT@b": [420, 300],
                   "FREE@table_out": [640, 130], "PART?unverified": [170, 280]},
        "transitions": {"A_PICK_TRAY": [100, 60], "A_PRESENT": [250, 60], "B_DISPENSE": [415, 180],
                        "A_INDEX": [330, 160], "A_PLACE_TRAY": [520, 60]},
        "size": [680, 335],
    }
    return Recipe("s4_seal", "S4 · A holds and indexes the tray, B seals its edges", zones, list(W.stations), initial,
                  skills, ["table_a", "table_out"], ["tray"], layout, goal=lambda c: c.get("PART@table_out", 0) >= 1,
                  notes="tray: table A -> A presents -> B seals 4 edges (A indexes between) -> outfeed table",
                  scene="s4_process")
