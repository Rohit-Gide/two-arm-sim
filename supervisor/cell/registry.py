"""Skill registration: add a skill to a cell's generated net as DATA, checked before it is ever used.

A skill learned or written elsewhere (the WAM, an engineer) is submitted as a spec:

    {"name": "A_PLACE_table_a_HIGH",          # unique, A-Z 0-9 _
     "arm": "a",                              # one arm (two-arm registration is later scope)
     "skill": "PLACE",                        # its kind, as the planner and the page see it
     "from": "HELD@a", "to": "PART@table_a",  # where its part comes from and goes: HELD@<arm> or PART@<station>
     "tool": "jaws" | "cup" | null,           # the capability a pick needs (checked against the arm's tools)
     "steps": [["pose", "a", {"at": "target", "dz": 0.45}, 0, 0.5], ["line", "a", {"at": "target", "dz": 0.004}, 0, 0.12],
               ["custody", "a", null], ["grip", "a", "open", null], ["verify_release", "a"], ["payload", "a", 0],
               ["verify_presence", "table_a", true], ["line", "a", {"at": "target", "dz": 0.3}, 0, 0.3]]}

A position is [x, y, z] or {"at": "part" | "target", "dz": m}: the part's centre now, or where the part goes on the
destination station (World.target), raised by dz. The step kinds are the executor's own (execution/skills.py), minus anything
that drives the other arm or the cell.

What registration checks, in order (the first that fails refuses the skill with its reason code):
  1. the spec itself: name, arm, places, tool, step kinds, and that every step drives only this arm (BAD_SKILL,
     OTHER_ARM, UNKNOWN_STEP, NAME_TAKEN);
  2. reach and capability: the stations are ones this arm reaches, the tool is one it can have (NOT_REACHED,
     NO_CAPABILITY);
  3. verification: a skill that puts a part on a station must verify the release and the station's presence; a pick
     must verify the grasp (jaws) or the vacuum (cup) and the weight (VERIFY_MISSING). A skill that cannot prove its
     result cannot move the ledger;
  4. the path: the dry run from the arm's park, for every part it can carry: unreachable poses refuse it
     (UNREACHABLE); the zones the path enters become its claims;
  5. the proofs: every job of the scene is re-proved on the net with the skill added (analysis.check_cell). A trap or
     an invariant violation refuses it with the counterexample (PROOF_FAILED).
Only then is the skill stored (supervisor/state/skills.json, per scene) and the net version changes. The arcs are
built here, never taken from the spec: custody, capacity and zone locks are the generator's, so a registered skill
cannot express an illegal move, only a new path for a legal one.
"""
from __future__ import annotations

import copy
import hashlib
import json
import re
import threading
from pathlib import Path

from ..engine import fsm as F
from ..execution import kin
from ..engine.petri import Arc, Out

FILE = Path(__file__).resolve().parents[1] / "state" / "skills.json"
ARM_STEPS = {"pose", "line", "grip", "vacuum", "await_vent", "verify_grasp", "verify_vacuum", "verify_release",
             "payload", "custody", "lift", "verify_weight"}            # (kind, arm, ...): must be this skill's arm
CELL_STEPS = {"phase", "verify_presence", "verify_clear"}               # read the cell, move nothing
_REG = None
_LOCK = threading.Lock()                # one registration at a time: each proves against the one before it


class RegistrationError(Exception):
    def __init__(self, reason, detail):
        super().__init__(reason)
        self.reason, self.detail = reason, detail


def _load():
    global _REG
    if _REG is None:
        try:
            _REG = json.loads(FILE.read_text())
        except (OSError, ValueError):
            _REG = {}
    return _REG


def registered(scene):
    return copy.deepcopy(_load().get(scene, []))


def version(scene):
    """The net version: the generator's code is fixed per commit, so the registered specs identify the net."""
    return hashlib.sha256(json.dumps(registered(scene), sort_keys=True).encode()).hexdigest()[:12]


def _save():
    FILE.parent.mkdir(exist_ok=True)
    FILE.write_text(json.dumps(_REG, indent=1))


# ------------------------------------------------------------------ building a skill from a spec
def _pos(v, p, tgt):
    if isinstance(v, dict):
        base = tgt if v.get("at") == "target" else p["pos"]
        return [float(base[0]), float(base[1]), float(base[2]) + float(v.get("dz", 0.0))]
    return [float(x) for x in v]


def _steps_for(spec, m, p, station):
    tgt = m.W.target(station, p) if station else p["pos"]
    out = [("phase", F.APPROACH)]
    for s in spec["steps"]:
        k = s[0]
        if k in ("pose", "line"):
            out.append((k, s[1], _pos(s[2], p, tgt), float(s[3]), float(s[4])))
        elif k == "phase":
            out.append(("phase", getattr(F, s[1])))
        else:
            out.append(tuple(s))
    return out


def build(m, spec, taken=()):
    """The SkillT for a spec on cell model m, or RegistrationError (checks 1 to 4)."""
    from .cellnet import _check, _feasible, _held, _placed, _zone_arcs, from_park, swept_zones
    from ..recipes import SkillT, need
    name, arm = spec.get("name"), spec.get("arm")
    if not isinstance(name, str) or not re.fullmatch(r"[A-Z][A-Z0-9_]{2,63}", name):
        raise RegistrationError("BAD_SKILL", {"name": name, "hint": "A-Z, 0-9 and _, 3 to 64 characters"})
    if name in taken:
        raise RegistrationError("NAME_TAKEN", {"name": name})
    if arm not in ("a", "b"):
        raise RegistrationError("BAD_SKILL", {"arm": arm, "hint": "one arm: a or b"})
    src, dst = spec.get("from"), spec.get("to")
    ok_place = lambda q: isinstance(q, str) and (q == f"HELD@{arm}" or (q.startswith("PART@") and q[5:] in m.W.stations))
    if not ok_place(src) or not ok_place(dst) or src == dst or not (src.startswith("PART@") or dst.startswith("PART@")):
        raise RegistrationError("BAD_SKILL", {"from": src, "to": dst,
                                              "hint": f"PART@<station> -> HELD@{arm} (a pick) or HELD@{arm} -> PART@<station>"})
    pick = dst == f"HELD@{arm}"
    station = (src if pick else dst)[5:]
    if station not in m.reach[arm]:
        raise RegistrationError("NOT_REACHED", {"arm": arm, "station": station, "reaches": m.reach[arm]})
    cap = spec.get("tool")
    if pick and cap not in ("jaws", "cup"):
        raise RegistrationError("BAD_SKILL", {"tool": cap, "hint": "a pick names the capability it grips with: jaws or cup"})
    if cap and cap not in m.caps[arm]:
        raise RegistrationError("NO_CAPABILITY", {"arm": arm, "tool": cap, "can_have": m.caps[arm]})
    steps = spec.get("steps")
    if not isinstance(steps, list) or not steps:
        raise RegistrationError("BAD_SKILL", {"steps": "a non-empty list"})
    for s in steps:
        if not isinstance(s, list) or not s or not isinstance(s[0], str):
            raise RegistrationError("BAD_SKILL", {"step": s})
        if s[0] in ARM_STEPS:
            if len(s) < 2 or s[1] != arm:
                raise RegistrationError("OTHER_ARM", {"step": s, "hint": f"a skill of arm {arm} drives only arm {arm}"})
        elif s[0] not in CELL_STEPS:
            raise RegistrationError("UNKNOWN_STEP", {"step": s[0], "allowed": sorted(ARM_STEPS | CELL_STEPS)})
        if s[0] in ("verify_presence", "verify_clear") and (len(s) < 2 or s[1] not in m.W.stations):
            raise RegistrationError("BAD_SKILL", {"step": s})
        if s[0] == "phase" and (len(s) < 2 or not hasattr(F, str(s[1]))):
            raise RegistrationError("BAD_SKILL", {"step": s, "hint": "phase APPROACH | ACTION | VERIFY | RETREAT"})
    kinds = {s[0] for s in steps}
    if pick:
        need_v = {"verify_weight"} | ({"verify_vacuum"} if cap == "cup" else {"verify_grasp"})
    else:
        need_v = {"verify_release"}
        if not any(s[0] == "verify_presence" and s[1] == station and (len(s) < 3 or s[2]) for s in steps):
            raise RegistrationError("VERIFY_MISSING", {"need": f"verify_presence {station} true", "why":
                                                       "the ledger moves the part only on evidence it arrived"})
    if need_v - kinds:
        raise RegistrationError("VERIFY_MISSING", {"need": sorted(need_v - kinds)})
    # 4. the path, for every part this skill can carry
    parts = [p for p in m.parts() if not cap or _feasible([arm], cap)(p)] if pick else m.parts()
    zones = set()
    for p in parts:
        held = {**p, "pos": m.W.target(station, p) if pick else p["pos"],
                "grasp": None if pick else {"arm": arm, "tool": "vacuum" if cap == "cup" else "jaws"}}
        try:
            zs, bad = swept_zones(from_park(m, arm, _steps_for(spec, m, held, station)), arm, m.parks, m.zones)
        except kin.Unreachable as e:
            raise RegistrationError("UNREACHABLE", {"part": p["part"], "message": str(e)})
        if bad:
            raise RegistrationError("UNREACHABLE", {"part": p["part"], "dry_run": bad})
        zones |= set(zs)
    zones = sorted(zones)
    zi, zg, zoi, zoo = _zone_arcs(zones, arm)
    table = m.kind[station] == "table"
    if pick:
        inputs = [Arc(f"READY@{arm}", "arm"), Arc(src, "p", {"part": "$part"})] + zi
        ok_out = [Out(f"READY@{arm}", "arm"), Out(dst, "p")] + \
            ([Out(f"FREE@{station}", token={"kind": "station", "station": station})] if table else []) + zoo
        tool = "vacuum" if cap == "cup" else "jaws"
        update, check = _held(arm, tool), _check([arm], cap)
    else:
        inputs = [Arc(f"READY@{arm}", "arm"), Arc(src, "p", {"part": "$part"})] + \
            ([Arc(f"FREE@{station}", "st")] if table else []) + zi
        ok_out = [Out(f"READY@{arm}", "arm"), Out(dst, "p")] + zoo
        update, check = _placed(m.W, station), None
    st = SkillT(name, [arm], spec.get("skill") or ("PICK" if pick else "PLACE"), station, inputs=inputs, grants=zg,
                ok_in=zoi, ok_out=ok_out,
                steps=lambda v, prm: from_park(m, arm, _steps_for(spec, m, v["p"], station)),
                update=update, check=check,
                meta={"zones": zones, "generated": True, "registered": True,
                      **({"feasible": _feasible([arm], cap), "tool": "vacuum" if cap == "cup" else "jaws"} if pick else {})})
    return need(st, arm, cap) if pick else st


# ------------------------------------------------------------------ register: checks 1 to 5, then store
def register(scene, spec, jobs=None, persist=True):
    """Check and prove a spec for `scene`; store it when every job still proves. Returns the report."""
    with _LOCK:
        return _register(scene, spec, jobs, persist)


def _register(scene, spec, jobs, persist):
    from .. import analysis
    from . import cellnet, goals as G
    from ..recipes import with_reentry
    reg = _load()
    current = cellnet.generate(scene)
    st = build(cellnet.model(scene), spec, taken={s.name for s in current.skills})
    candidate = reg.get(scene, []) + [spec]
    names = list(jobs) if jobs is not None else list(G.JOBS.get(scene, {}))
    proofs = {}
    for job in names:
        res = analysis.check_cell(scene, job, recipe=with_reentry(cellnet.generate(scene, extra=candidate)))
        proofs[job] = {"proved": res["proved"], "states": res["states"]}
        if not res["proved"]:
            raise RegistrationError("PROOF_FAILED", {"job": job, **{k: res.get(k) for k in
                                                                    ("traps", "trap_examples", "invariant_violations", "cut_off")}})
    if persist:
        reg[scene] = candidate
        _save()
    return {"ok": True, "skill": spec["name"], "zones": st.meta["zones"], "proofs": proofs,
            "version": version(scene) if persist else None, "persisted": persist}


def remove(scene, name, persist=True):
    with _LOCK:
        return _remove(scene, name, persist)


def _remove(scene, name, persist):
    from .. import analysis
    from . import cellnet, goals as G
    from ..recipes import with_reentry
    reg = _load()
    left = [s for s in reg.get(scene, []) if s.get("name") != name]
    if len(left) == len(reg.get(scene, [])):
        raise RegistrationError("NO_SUCH_SKILL", {"name": name})
    for job in G.JOBS.get(scene, {}):                 # a job may have come to rely on it
        res = analysis.check_cell(scene, job, recipe=with_reentry(cellnet.generate(scene, extra=left)))
        if not res["proved"]:
            raise RegistrationError("PROOF_FAILED", {"job": job, "trap_examples": res.get("trap_examples")})
    if persist:
        reg[scene] = left
        _save()
    return {"ok": True, "removed": name, "version": version(scene)}
