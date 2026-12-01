"""S3: parallel pick-and-sort from a shared belt (scene s3_sort).

The architecture document's Scenario 3, on the same engine:
  - the camera publishes detections (class, pose, the belt encoder at capture). The supervisor turns each new one
    into a typed part token in BELT and keeps it in the BELT FRAME: pos0 at encoder s0, predicted now as
    pos0 + axis * (s_now - s0)  (the document's UFRAME_CONVEYOR + v_belt * dt; Flaw 6). Later frames re-anchor it.
  - the net allocates each tracked part to arm A or B by lane (QUEUE@a / QUEUE@b) when its intercept is still
    feasible, with its target bin from the sort rule (class -> bin of that arm).
  - PICK_BELT intercepts the moving part with the suction cup; the belt between the arms is ONE shared zone, so the
    two arms take turns (WAIT_PERMIT, first come first served: deterministic tie-break).
  - a part that runs past every window is MISSED: its token goes to the catch bin, confirmed by that bin's sensor.
The auditor knows which simulated part each token is (nearest at creation; auditor-private) and measures the
tracking error of the prediction against ground truth.
"""
from __future__ import annotations

import math
import time

import numpy as np

from ..engine import fsm as F
from ..execution import skills as K
from ..engine.petri import Arc, Out
from ..cell.world import CATALOG, S3 as W, SKU_OF_CLASS

ARMS = ("a", "b")
TRACKED = ("BELT", "QUEUE@a", "QUEUE@b")
ASSOC_M = 0.04              # a detection belongs to a token predicted within this
STALE_S = 0.8               # a token not seen this long while it should be in view is stale
ALLOC_AHEAD_S = 2.6         # allocate only if the part will still be in the window this far ahead
MIN_SEEN = 2


def _is_part(t):
    return t.get("kind") == "part"


def _belt(sup):
    io = sup.adapter.io() or {}
    return io.get("conveyor") or {"encoder_s": 0.0, "speed": 0.0}, io.get("camera")


def predict(sup, pid, ahead=0.0):
    """(world centre, top z) of part `pid` `ahead` seconds from now, from its belt-frame anchor; None if not tracked."""
    conv, _ = _belt(sup)
    for place, tok in sup.net.find(lambda t: _is_part(t) and t.get("part") == pid):
        if "s0" not in tok:
            return None
        s = conv["encoder_s"] + conv["speed"] * ahead
        pos = np.array(tok["pos0"], float) + np.array(W.extra["belt_axis"]) * (s - tok["s0"])
        return pos, float(pos[2] + tok["size"][2] / 2)
    return None


def _pred_at(tok, s):
    return np.array(tok["pos0"], float) + np.array(W.extra["belt_axis"]) * (s - tok["s0"])


def on_tick(sup):
    ext = sup.ext.setdefault("s3", {"frame": None, "n": 0, "truth": {}, "track_err": [], "wrong_bin": 0,
                                    "sorted": 0, "missed": 0, "created": 0, "seen_bins": set()})
    conv, cam = _belt(sup)
    now = time.monotonic()
    s_now = conv["encoder_s"]
    net = sup.net
    # 1. camera: associate detections to tracked tokens in the belt frame, create tokens for new parts
    if cam and cam["t_capture"] != ext["frame"]:
        ext["frame"] = cam["t_capture"]
        s_cap = cam["encoder_s"]
        tracked = [(p, t) for p, t in net.find(_is_part) if p in TRACKED]
        busy = [t for p, t in net.find(_is_part) if p.startswith(("RUN:", "HELD@")) and "s0" in t]
        used = set()
        for det in cam["detections"]:
            dpos = np.array(det["pos"])
            best = None
            for place, tok in tracked:
                if id(tok) in used or tok.get("cls") != det["class"]:
                    continue
                d = float(np.linalg.norm((_pred_at(tok, s_cap) - dpos)[:2]))
                if d < ASSOC_M and (best is None or d < best[0]):
                    best = (d, tok)
            if best:
                tok = best[1]
                used.add(id(tok))
                tok.update(pos0=det["pos"], s0=s_cap, seen=now, n_seen=tok.get("n_seen", 0) + 1, status="verified",
                           yaw_deg=det["yaw_deg"])
                continue
            if any(float(np.linalg.norm((_pred_at(t, s_cap) - dpos)[:2])) < 0.08 for t in busy):
                continue                                   # the part an arm is taking right now
            ext["n"] += 1
            sku = SKU_OF_CLASS.get(det["class"])
            if not sku:
                continue
            c = CATALOG[sku]
            tok = {"kind": "part", "part": f"p{ext['n']}", "sku": sku, "cls": det["class"], "mass": c["mass"],
                   "size": list(c["size"]), "pos": det["pos"], "pos0": det["pos"], "s0": s_cap, "seen": now,
                   "n_seen": 1, "yaw_deg": det["yaw_deg"], "status": "verified", "grasp": None, "target_bin": None,
                   "evidence": {"source": "camera", "t_capture": cam["t_capture"]}, "t": round(sup.now(), 3)}
            net.apply("CAMERA_DETECT", [], [("BELT", tok)], t_now=sup.now(), note=det["class"])
            ext["created"] += 1
            _audit_map(sup, ext, tok)
    # 2. every tracked token: show it where it is predicted, go stale when the camera loses it, missed past the end
    for place, tok in list(net.find(_is_part)):
        if place not in TRACKED:
            continue
        pos = _pred_at(tok, s_now)
        tok["pos"] = [round(float(v), 4) for v in pos]
        if pos[1] < W.extra["belt_end_y"] - 0.04:
            net.apply("MISSED", [(place, tok)], [("PART@bin_end", {**tok, "status": "unverified", "pos": [0.0, -1.5, 0.05],
                                                                   "evidence": {"source": "prediction: off the belt"}})],
                      t_now=sup.now())
            ext["missed"] += 1
            sup.emit("EVT_PART_MISSED", part=tok["part"], cls=tok["cls"], last=place)
            continue
        in_view = W.extra["fov_y"][0] <= pos[1] <= W.extra["fov_y"][1]
        if in_view and now - tok.get("seen", now) > STALE_S and tok["status"] == "verified":
            tok["status"] = "stale"
            sup.emit("EVT_TRACK_STALE", part=tok["part"], unseen_s=round(now - tok["seen"], 2))
    # 3. allocation (the net's scheduler). The cell net brings its own (cellnet.belt_allocate: whichever arm can
    # take the part, its bin from the job's rule); this recipe allocates by lane, while the intercept is feasible
    alloc = getattr(sup.recipe, "allocate", None)
    for place, tok in ([] if alloc else list(net.find(_is_part))):
        if place != "BELT" or tok["status"] != "verified" or tok.get("n_seen", 0) < MIN_SEEN:
            continue
        arm = "a" if tok["pos0"][0] < 0 else "b"
        y_later = _pred_at(tok, s_now + conv["speed"] * ALLOC_AHEAD_S)[1]
        if y_later < W.extra["window"][arm][0]:
            continue                                       # it will be gone before an arm can be there
        new = {**tok, "target_bin": W.extra["sort"][arm][tok["cls"]], "lane_arm": arm}
        net.apply("ALLOCATE", [(place, tok)], [(f"QUEUE@{arm}", new)], t_now=sup.now(), note=f"{tok['part']} -> {arm}")
    if alloc:
        alloc(sup, conv, s_now)
    # 4. bins and the catch bin: their sensors confirm what the ledger says is in them
    vio = sup.vio.read()
    for place, tok in net.find(_is_part):
        if place.startswith("PART@bin") and tok["status"] != "verified" and vio.get(place[5:]):
            tok["status"] = "verified"
    _audit_s3(sup, ext)


def _audit_map(sup, ext, tok):
    """Auditor only: which simulated part is this token (nearest free one at creation)."""
    tr = sup.adapter.truth()
    if not tr:
        return
    taken = set(ext["truth"].values())
    best = None
    for name, p in tr["parts"].items():
        if name in taken:
            continue
        d = float(np.linalg.norm(np.array(p["pose"]["pos"][:2]) - np.array(tok["pos0"][:2])))
        if d < 0.08 and (best is None or d < best[0]):
            best = (d, name)
    if best:
        ext["truth"][tok["part"]] = best[1]


def _audit_s3(sup, ext):
    tr = sup.adapter.truth()
    if not tr:
        return
    cls_of = sup.ext.setdefault("s3_truth_cls", _truth_classes(sup))
    for place, tok in sup.net.find(_is_part):
        name = ext["truth"].get(tok.get("part"))
        if not name or name not in tr["parts"]:
            continue
        tp = tr["parts"][name]
        if place in TRACKED and tok["status"] == "verified":
            err = float(np.linalg.norm(np.array(tok["pos"][:2]) - np.array(tp["pose"]["pos"][:2])))
            ext["track_err"].append(err)
            del ext["track_err"][:-2000]
        if place.startswith("PART@bin_") and place != "PART@bin_end" and tok["part"] not in ext["seen_bins"]:
            if W.truth_at(tp, place[5:]):
                ext["seen_bins"].add(tok["part"])
                ext["sorted"] += 1
                want = [c for c, bins in sort_rule(sup).items() if place[5:] in bins]
                if cls_of.get(name) not in want:
                    ext["wrong_bin"] += 1
                    sup.emit("AUDIT_WRONG_BIN", part=tok["part"], bin=place[5:], truth_class=cls_of.get(name))


def _truth_classes(sup):
    """Auditor only: the simulated parts' classes, from their colours in the scene description."""
    try:
        parts = sup.adapter.scene()["parts"]
    except Exception:
        return {}
    by_color = {v["color"]: v["cls"] for v in CATALOG.values() if "cls" in v}
    return {k: by_color.get(v["color"]) for k, v in parts.items()}


def sort_rule(sup):
    """{class: [bins]}: the job's rule when a sort goal is set, else the scene's (by arm, for the hand-written
    recipe) or the cell net's default sort job."""
    g = getattr(sup, "goal", None)
    if g is not None and getattr(g, "sort", None):
        return g.sort
    if getattr(sup.recipe, "allocate", None):
        from ..cell import goals as G
        for spec in G.JOBS.get(W.scene, {}).values():
            if (spec.get("rules") or {}).get("sort"):
                return spec["rules"]["sort"]
    out = {}
    for by_cls in W.extra["sort"].values():
        for c, b in by_cls.items():
            out.setdefault(c, []).append(b)
    return out


def stats(sup):
    ext = sup.ext.get("s3")
    if not ext:
        return None
    e = ext["track_err"]
    return {"created": ext["created"], "sorted": ext["sorted"], "missed": ext["missed"], "wrong_bin": ext["wrong_bin"],
            "track_err_mm_mean": round(1000 * float(np.mean(e)), 1) if e else None,
            "track_err_mm_p95": round(1000 * float(np.percentile(e, 95)), 1) if e else None}


# ------------------------------------------------------------------ guards, steps, failures
def check_intercept(sup, v, prm):
    p = v["p"]
    arm_ = p.get("lane_arm")
    s = sup.adapter.sensors()
    if [t for pl, t in sup.net.find(_is_part) if pl.startswith(f"HELD@{arm_}")] or (s and sup._holding(s, arm_)):
        return "HANDS_FULL", {"arm": arm_, "hint": "place what it holds first"}
    if p.get("status") != "verified":
        return "PART_UNVERIFIED", {"part": p["part"], "status": p.get("status")}
    arm = p.get("lane_arm")
    pr = predict(sup, p["part"], K.Executor.HOVER_AHEAD_S)
    if pr is None:
        return "TRACK_LOST", {"part": p["part"]}
    lo, hi = sup.belt_cfg("window")[arm]
    y = float(pr[0][1])
    if y < lo:                                             # it will have passed the window: nobody can take it
        return "INTERCEPT_INFEASIBLE", {"part": p["part"], "predicted_y": round(y, 3), "window": [lo, hi]}
    if y > hi + (getattr(sup.recipe, "belt", None) or {}).get("start_ahead_m", 0.25):   # still far upstream: holding
        return "NOT_YET", {"part": p["part"], "predicted_y": round(y, 3), "window": [lo, hi]}   # the shared zone that long
        # would starve the other arm (the cell net starts only once the part is in reach: start_ahead_m 0)
    return None


def pick_steps(arm, p, sup):
    pr = predict(sup, p["part"], K.Executor.HOVER_AHEAD_S)
    lo, hi = sup.belt_cfg("window")[arm]
    guess = [float(pr[0][0]), min(max(float(pr[0][1]), lo), hi), pr[1] + K.CUP_OFF + K.Executor.HOVER_DZ] if pr else [0.0, 0.0, 1.0]
    return [
        ("phase", F.APPROACH),
        ("vacuum", arm, "extend"),
        ("intercept_hover", arm, p["part"], guess),
        ("phase", F.ACTION),
        ("intercept_descend", arm, p["part"]),
        ("phase", F.VERIFY),
        ("verify_vacuum", arm, K.SEAL_BAR),
        ("payload", arm, p["mass"]),
        ("custody", arm, {"tool": "vacuum", "min_bar": K.HOLD_BAR}),
        ("lift", arm, 0.12, 0.25),
        ("belt_hold", False),                                    # lifted clear: the belt runs again
        ("verify_weight", [arm], K.GRIPPER_KG + p["mass"]),
        ("phase", F.RETREAT),
        ("pose", arm, sup.belt_cfg("stage")[arm], 0.0, K.VAC_SPEED),
        ("zone_exit", arm),
    ]


def place_steps(arm, p, bin_):
    st = W.stations[bin_]
    return [
        ("phase", F.APPROACH),
        ("pose", arm, [st["xy"][0], st["xy"][1], st["drop_z"]], 0.0, K.VAC_SPEED),
        ("phase", F.ACTION),
        ("custody", arm, None),
        ("vacuum", arm, "off"),
        ("await_vent", arm),
        ("phase", F.VERIFY),
        ("verify_release", arm),
        ("payload", arm, 0.0),
        ("verify_presence", bin_, True),
        ("phase", F.RETREAT),
        ("pose", arm, W.extra["stage"][arm], 0.0, 0.6),
    ]


def pick_fail(arm):
    def on_fail(v, code, detail):
        """An intercept that never touched the part leaves it on the belt (stale until the camera sees it again)
        and the arm unharmed; anything after the seal follows the generic rule (fault, part unverified)."""
        arm_tok, p = v["arm"], v["p"]
        if code in ("INTERCEPT_MISSED", "INTERCEPT_INFEASIBLE", "INTERCEPT_TIMEOUT", "TRACK_LOST", "VACUUM_NOT_VERIFIED"):
            return [(f"READY@{arm}", arm_tok), ("BELT", {**p, "status": "stale", "target_bin": None})]
        return [(f"FAULT@{arm}", arm_tok), ("PART?unverified", {**p, "status": "stale", "last_place": f"QUEUE@{arm}",
                                                                 "evidence": {"failed": code, **detail}})]
    return on_fail


# ------------------------------------------------------------------ the recipe
def s3_sort():
    from .base import Recipe, SkillT, _generic_arm_skills, _zone_tok, need
    Z = "C"
    zones = {Z: {"x": [-0.3, 0.3], "y": [-1.35, 1.35], "z": [0.0, 1.2]}}
    skills = []
    for arm in ARMS:
        A = arm.upper()
        skills.append(need(SkillT(
            f"{A}_PICK_BELT", [arm], "PICK_BELT", "belt",
            inputs=[Arc(f"READY@{arm}", "arm"), Arc(f"QUEUE@{arm}", "p", {"part": "$part"}), Arc(f"ZONE_{Z}:free", "z")],
            grants=[Out(f"ZONE_{Z}:{arm}", token=_zone_tok(Z, arm))],
            ok_in=[Arc(f"ZONE_{Z}:{arm}", "lock")],
            ok_out=[Out(f"READY@{arm}", "arm"), Out(f"HELD@{arm}", "p"), Out(f"ZONE_{Z}:free", token=_zone_tok(Z))],
            steps=lambda v, prm, arm=arm: pick_steps(arm, v["p"], prm["_sup"]),
            update=lambda v, res, prm, arm=arm: {"p": {"grasp": {"arm": arm, "dx": 0.0, "tool": "vacuum"}, "status": "verified",
                                                       "evidence": res["evidence"]}},
            check=check_intercept, on_fail=pick_fail(arm),
            fail_skel=[{f"READY@{arm}": 1, "BELT": 1}, {f"FAULT@{arm}": 1, "PART?unverified": 1}]), arm, "cup"))
        for cls, bin_ in W.extra["sort"][arm].items():
            skills.append(SkillT(
                f"{A}_PLACE_{bin_.upper()}", [arm], "PLACE", bin_,
                inputs=[Arc(f"READY@{arm}", "arm"), Arc(f"HELD@{arm}", "p", {"part": "$part", "cls": cls})],
                ok_out=[Out(f"READY@{arm}", "arm"), Out(f"PART@{bin_}", "p")],
                steps=lambda v, prm, arm=arm, bin_=bin_: place_steps(arm, v["p"], bin_),
                update=lambda v, res, prm, bin_=bin_: {"p": {"grasp": None, "status": "verified", "evidence": res["evidence"],
                                                             "pos": W.target(bin_, v["p"])}}))
    skills += _generic_arm_skills()
    initial = [("READY@a", {"kind": "arm", "arm": "a"}), ("READY@b", {"kind": "arm", "arm": "b"}),
               (f"ZONE_{Z}:free", _zone_tok(Z))]
    layout = {
        "places": {"BELT": [330, 40], "QUEUE@a": [150, 110], "QUEUE@b": [510, 110], "HELD@a": [150, 230],
                   "HELD@b": [510, 230], "PART@bin_a1": [30, 300], "PART@bin_a2": [120, 300],
                   "PART@bin_b1": [540, 300], "PART@bin_b2": [630, 300], "PART@bin_end": [330, 300],
                   "READY@a": [30, 170], "READY@b": [630, 170], f"ZONE_{Z}:free": [330, 150],
                   f"ZONE_{Z}:a": [250, 150], f"ZONE_{Z}:b": [410, 150], "FAULT@a": [30, 60], "FAULT@b": [630, 60],
                   "PART?unverified": [330, 225]},
        "transitions": {"A_PICK_BELT": [150, 170], "B_PICK_BELT": [510, 170], "A_PLACE_BIN_A1": [50, 245],
                        "A_PLACE_BIN_A2": [220, 280], "B_PLACE_BIN_B1": [600, 245], "B_PLACE_BIN_B2": [440, 280]},
        "size": [660, 335],
    }
    goal_places = ("BELT", "QUEUE@a", "QUEUE@b", "HELD@a", "HELD@b", "PART?unverified")
    return Recipe("s3_sort", "S3 · parallel pick-and-sort from a shared belt", zones, list(W.stations), initial, skills,
                  [], [], layout, goal=lambda c: all(c.get(p, 0) == 0 for p in goal_places)
                  and not any(v for k, v in c.items() if k.startswith("RUN:")),
                  notes="camera -> belt-frame tokens -> lane allocation -> suction intercept under a shared belt zone -> bins",
                  scene="s3_sort", on_tick=on_tick,
                  skel_internal=[("ALLOCATE_A", {"BELT": 1}, {"QUEUE@a": 1}), ("ALLOCATE_B", {"BELT": 1}, {"QUEUE@b": 1}),
                                 ("MISS_BELT", {"BELT": 1}, {"PART@bin_end": 1}),
                                 ("MISS_QA", {"QUEUE@a": 1}, {"PART@bin_end": 1}),
                                 ("MISS_QB", {"QUEUE@b": 1}, {"PART@bin_end": 1})],
                  skel_initial=[("BELT", 2)])
