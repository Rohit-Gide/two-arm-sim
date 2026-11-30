"""Jobs as goals over the cell net, and the search that checks and plans them.

A goal says where the job's parts must end up, not how:

    {"name": "s1s2",
     "parts": {"bar":  {"to": "table_b", "via": ["stand_2"]},      # through these stations, in this order
               "beam": {"to": "stand_2"},
               "tray": {"to": "table_out", "process": ["seal"]}},  # these process steps done before it arrives
     "order": [["bar", "beam"]],                                    # beam is not moved until bar is done
     "others": "keep",                    # parts the job does not name stay where they are (the default) | "free"
     "rules": {"sort": {"box": ["bin_a1", "bin_b1"], "flat": ["bin_a2", "bin_b2"]}}}   # parts from a camera, by class

The shield then adds, for every proposal (CONTRACT.md):
  - JOB GUARDS: GOAL_NOT_IN_JOB (a part the job does not name is moved; unless "others": "free"), GOAL_ORDER (a part moved before the parts it waits for are done), VIA_INCOMPLETE / PROCESS_INCOMPLETE
    (a part brought to its target before its route or its process steps), GOAL_PART_DONE (a finished part disturbed,
    while no unfinished part needs its station);
  - DEAD-END LOOK-AHEAD: fire the proposal on a copy of the net, assuming it succeeds, and search the net's own
    transitions (each skill atomic, arms assumed recovered, running skills assumed to finish) for any sequence that
    still reaches the goal. None: GOAL_DEAD_END. The same search, breadth first, is the planner (/sup/plan) that the
    goal-directed policy follows.

Process steps are work orders: setting a goal with "process": ["seal"] puts one SEAM_TODO token per side of that
part into the net; the process point's skills consume them.
"""
from __future__ import annotations

import collections
import copy

from ..engine.petri import Net
from .world import CATALOG

RUN_ID = -1
STUB = {"evidence": {"tool_change": {"put": None}, "seam": None, "source": "plan"}}
MOVING = ("HOME", "MOVE_TO")
UNV = "PART?unverified"

JOBS = {
    "default": {
        "s2": {"title": "S2 · the bar to table B through stand pair 2 (no arm reaches both tables: a hand-over)",
               "parts": {"bar": {"to": "table_b", "via": ["stand_2"]}}},
        "s1": {"title": "S1 · the beam (20.7 kg, two arms) to stand pair 2", "parts": {"beam": {"to": "stand_2"}}},
        "s1s2": {"title": "S1 + S2 · the bar to table B through stand 2 first, then the beam to stand 2 (an order)",
                 "parts": {"bar": {"to": "table_b", "via": ["stand_2"]}, "beam": {"to": "stand_2"}},
                 "order": [["bar", "beam"]]},
        "restore": {"title": "Put everything back: bar on table A, beam on stand pair 1",
                    "parts": {"bar": {"to": "table_a"}, "beam": {"to": "stand_1"}}},
    },
    "s4_process": {
        "seal": {"title": "S4 · seal the tray's four edges, then put it on the outfeed table",
                 "parts": {"tray": {"to": "table_out", "process": ["seal"]}}},
    },
    "s3_sort": {
        "sort": {"title": "S3 · every part from the belt into a bin of its class",
                 "rules": {"sort": {"box": ["bin_a1", "bin_b1"], "flat": ["bin_a2", "bin_b2"]}}},
    },
}


def _is_part(t):
    return t.get("kind") == "part"


def _dest(st):
    """Where a skill puts its part (the place of its part output), if anywhere."""
    return next((o.place for o in st.ok_out if o.var == "p"), None)


def _station_of(place):
    if not place:
        return None
    if place.startswith("PART@"):
        return place[5:]
    if place.startswith("HELD@ab@"):
        return place[8:]
    return None


class GoalError(Exception):
    def __init__(self, reason, detail):
        super().__init__(reason)
        self.reason, self.detail = reason, detail


# ================================================================== the goal
class Goal:
    def __init__(self, spec, recipe, world):
        self.spec = copy.deepcopy(spec)
        self.name = spec.get("name", "goal")
        self.title = spec.get("title", "")
        self.parts = {p: {"to": v["to"], "via": list(v.get("via") or []), "process": list(v.get("process") or [])}
                      for p, v in (spec.get("parts") or {}).items()}
        self.order = [tuple(o) for o in spec.get("order") or []]
        self.sort = (spec.get("rules") or {}).get("sort")
        self.keep_others = spec.get("others", "keep") == "keep" and not self.sort
        self.W, self.recipe = world, recipe
        cell = getattr(recipe, "cell", None)
        self.procs = cell.process if cell else (world.extra.get("process") or {})
        self.validate()

    # ------------------------------------------------------------- checks of the spec itself
    def validate(self):
        W, r = self.W, self.recipe
        if not self.parts and not self.sort:
            raise GoalError("BAD_GOAL", "give parts {name: {to, via?, process?}} and/or rules.sort")
        into = {_station_of(_dest(st)) for st in r.skills}
        for p, v in self.parts.items():
            if p not in W.parts:
                raise GoalError("BAD_GOAL", {"part": p, "known_parts": W.parts})
            for s in [v["to"]] + v["via"]:
                if s not in W.stations:
                    raise GoalError("BAD_GOAL", {"part": p, "station": s, "stations": list(W.stations)})
                if s not in into:
                    raise GoalError("GOAL_UNREACHABLE", {"part": p, "station": s,
                                                         "why": "no skill of this net puts a part there"})
            for pr in v["process"]:
                if pr not in self.procs:
                    raise GoalError("BAD_GOAL", {"part": p, "process": pr, "known": list(self.procs)})
        for o in self.order:
            if len(o) != 2 or any(x not in self.parts for x in o):
                raise GoalError("BAD_GOAL", {"order": o, "hint": "pairs of goal parts [first, then]"})
        classes = {c["cls"] for c in CATALOG.values() if "cls" in c}
        for cls, bins in (self.sort or {}).items():
            if cls not in classes:
                raise GoalError("BAD_GOAL", {"rule": cls, "known_classes": sorted(classes)})
            for b in bins:
                if b not in W.stations:
                    raise GoalError("BAD_GOAL", {"rule": cls, "station": b})
            # some arm must both take parts off the belt and reach one of the bins (the cell net knows who does)
            cell = getattr(r, "cell", None)
            if cell is not None and cell.belt:
                belt_arms = {a for st in r.skills if st.skill == "PICK_BELT" for a in st.arms}
                if not any(b in cell.reach[a] for a in belt_arms for b in bins):
                    raise GoalError("GOAL_UNREACHABLE", {"rule": cls, "bins": bins,
                                                         "why": "no arm that picks from the belt reaches any of these bins"})

    # ------------------------------------------------------------- work orders (process steps)
    def work_orders(self, net):
        """SEAM_TODO tokens for every process step of a goal part that has none in the net yet."""
        out = []
        have = {(t.get("part"), t.get("process", "seal")) for _, t in net.find(lambda t: t.get("kind") == "seam")}
        for p, v in self.parts.items():
            for pr in v["process"]:
                if (p, pr) in have:
                    continue
                for k in range(int(self.procs[pr].get("sides", 1))):
                    out.append(("SEAM_TODO", {"kind": "seam", "part": p, "side": k, "resume_from": 0.0, "process": pr}))
        return out

    # ------------------------------------------------------------- state of a part / the goal in a net
    @staticmethod
    def _where(net, part):
        for p, toks in net.places.items():
            for t in toks:
                if _is_part(t) and t.get("part") == part:
                    return p, t
                if t.get("kind") == "run":
                    for v in t.get("vars", {}).values():
                        if isinstance(v, dict) and _is_part(v) and v.get("part") == part:
                            return p, v
        return None, None

    def process_done(self, net, part, pr):
        todo = done = 0
        for place, t in net.find(lambda t: t.get("kind") == "seam" and t.get("part") == part
                                 and t.get("process", "seal") == pr):
            if place == "SEAM_DONE":
                done += 1
            else:
                todo += 1
        return todo == 0 and done >= int(self.procs[pr].get("sides", 1))

    def part_state(self, net, part):
        v = self.parts[part]
        place, tok = self._where(net, part)
        k = int((tok or {}).get("via_k", 0))
        procs = {pr: self.process_done(net, part, pr) for pr in v["process"]}
        at = place == f"PART@{v['to']}" and (tok or {}).get("status") in ("verified", "stale", None)
        return {"place": place, "to": v["to"], "via": v["via"], "via_done": min(k, len(v["via"])),
                "process": procs, "at_target": at, "done": bool(at and k >= len(v["via"]) and all(procs.values()))}

    def part_done(self, net, part):
        return self.part_state(net, part)["done"]

    def done(self, net):
        return bool(self.parts) and all(self.part_done(net, p) for p in self.parts)

    def status(self, net):
        return {"name": self.name, "title": self.title, "spec": self.spec, "others": "keep" if self.keep_others else "free",
                "parts": {p: self.part_state(net, p) for p in self.parts}, "order": self.order,
                "rules": {"sort": self.sort} if self.sort else None, "done": self.done(net)}

    # ------------------------------------------------------------- the job guards
    def guard(self, net, st, v):
        """None, or (reason, detail) why this skill on these bindings breaks the job."""
        p = v.get("p") if isinstance(v.get("p"), dict) else None
        pid = p.get("part") if p else None
        dest = _station_of(_dest(st))
        if pid and pid not in self.parts and self.keep_others and not p.get("unknown") and st.skill not in MOVING:
            return "GOAL_NOT_IN_JOB", {"part": pid, "job": self.name, "parts": list(self.parts),
                                       "hint": "a part the job does not name stays where it is (goal others: free)"}
        if pid in self.parts:
            g = self.parts[pid]
            if self.frozen(net, pid) and st.skill not in MOVING:
                return "GOAL_PART_DONE", {"part": pid, "at": g["to"], "hint": "the job has finished this part"}
            for first, then in self.order:
                if then == pid and not self.part_done(net, first):
                    return "GOAL_ORDER", {"part": pid, "waits_for": first, "state": self.part_state(net, first)}
            if dest == g["to"] and st.skill in ("PLACE", "SYNC_RELEASE", "SYNC_CARRY"):
                k = int(p.get("via_k", 0))
                if k < len(g["via"]):
                    return "VIA_INCOMPLETE", {"part": pid, "to": dest, "next_via": g["via"][k], "via": g["via"]}
                left = [pr for pr in g["process"] if not self.process_done(net, pid, pr)]
                if left:
                    return "PROCESS_INCOMPLETE", {"part": pid, "to": dest, "process_left": left}
        return None

    def frozen(self, net, part):
        """A finished part stays where it is -- unless an unfinished part still needs its station (on its route or
        as its target): then it may be moved out of the way (a failure can leave it there too early)."""
        if not self.part_done(net, part):
            return False
        s = self.parts[part]["to"]
        for q, g in self.parts.items():
            if q != part and not self.part_done(net, q):
                k = int((self._where(net, q)[1] or {}).get("via_k", 0))
                if s in g["via"][k:] or s == g["to"]:
                    return False
        return True

    def note(self, st, v):
        """Book-keeping when a skill completes: a part put down on the next station of its route has passed it."""
        p = v.get("p")
        dest = _dest(st) or ""
        if isinstance(p, dict) and dest.startswith("PART@"):
            v["p"] = self.passed(p, dest[5:])

    def passed(self, tok, station):
        """The token, with its route advanced if `station` is the next on it. Whatever put the part there -- a
        skill, the reconciler, an operator -- it has been there."""
        if tok.get("part") not in self.parts:
            return tok
        via = self.parts[tok["part"]]["via"]
        k = int(tok.get("via_k", 0))
        return {**tok, "via_k": k + 1} if k < len(via) and via[k] == station else tok


# ================================================================== search over the net (look-ahead and planner)
def clone(net):
    c = Net.__new__(Net)
    c.places = {p: [dict(t) for t in v] for p, v in net.places.items()}
    c.transitions, c.invariants = net.transitions, []
    c.trace, c.fired, c._tn = collections.deque(maxlen=1), 0, 0
    return c


def _sig(t):
    k = t.get("kind")
    if k == "part":
        return ("p", t.get("part"), t.get("side"), int(t.get("via_k", 0)), bool(t.get("unknown")))
    if k == "seam":
        return ("s", t.get("part"), t.get("side"))
    if k == "arm":
        return ("a", t["arm"])
    if k == "zone":
        return ("z", t["zone"], t.get("by"))
    if k == "tool":
        return ("t", t.get("tool"))
    if k == "station":
        return ("st", t.get("station"))
    if k == "run":
        return ("r", t.get("transition"), t.get("run_id"))
    return ("?", repr(sorted((kk, repr(vv)) for kk, vv in t.items())))


def key(net):
    return tuple((p, tuple(sorted(_sig(t) for t in v))) for p, v in sorted(net.places.items()) if v)


class Planner:
    """Breadth-first search over the net's own transitions, each skill atomic and successful."""

    def __init__(self, recipe, goal, limit=30000):
        self.r, self.goal, self.limit = recipe, goal, limit
        self.skills = [st for st in recipe.skills if st.skill not in MOVING]
        self.by_name = {st.name: st for st in recipe.skills}
        self.cache = {}

    # ------------------------------------------------------------- state
    def snapshot(self, net):
        """A copy of the live net as the planner sees it: faulted arms recovered, zone locks of empty hands
        released, every running skill finished. (None, why) when it cannot know (a part nobody can place)."""
        c = clone(net)
        for p, toks in c.places.items():
            for t in toks:
                t.pop("evidence", None)
        if c.places.get(UNV):
            return None, {"why": "PART_UNVERIFIED", "parts": [t.get("part") for t in c.places[UNV]]}
        for p in list(c.places):
            if p.startswith("RUN:"):
                for tok in list(c.places[p]):
                    st = self.by_name.get(p[4:])
                    if st is None or not self._complete(c, st, tok):
                        return None, {"why": "RUN_UNKNOWN", "place": p}
        for a in ("a", "b"):
            for t in list(c.places.get(f"FAULT@{a}", [])):
                c.places[f"FAULT@{a}"].remove(t)
                c.places.setdefault(f"READY@{a}", []).append(t)
        held = {a for p, v in c.places.items() if p.startswith("HELD@") and v for a in p.split("@")[1]}
        for p in list(c.places):
            if p.startswith("ZONE_") and not p.endswith(":free"):
                for t in list(c.places[p]):
                    if not set(t.get("by", "")) & held:
                        c.places[p].remove(t)
                        c.places.setdefault(f"ZONE_{t['zone']}:free", []).append({"kind": "zone", "zone": t["zone"]})
        return c, None

    def _complete(self, c, st, tok):
        vars_ = {k: (dict(v) if isinstance(v, dict) else v) for k, v in tok.get("vars", {}).items()}
        if st.update:
            try:
                for var, upd in st.update(vars_, STUB, dict(tok.get("params") or {})).items():
                    vars_[var] = {**vars_[var], **upd}
            except Exception:
                pass
        if self.goal:
            self.goal.note(st, vars_)
        ok, _ = c.fire(st.name + ":ok", {"run_id": tok.get("run_id")}, prebound=vars_)
        return ok

    # ------------------------------------------------------------- moves
    def _bindings(self, n, st):
        arc = next((a for a in st.inputs if a.var == "p"), None)
        if arc is not None:
            seen, out = set(), []
            for t in n.places.get(arc.place, []):
                if _is_part(t) and not t.get("unknown") and t["part"] not in seen:
                    seen.add(t["part"])
                    out.append({"part": t["part"]})
            return out
        if st.skill == "TOOL_CHANGE":
            return [{"tool": t} for t in sorted({t.get("tool") for t in n.places.get(f"RACK@{st.arms[0]}", [])})]
        return [{}]

    def static_check(self, n, st, v):
        """The guards a plan must respect that do not need live sensors (the shield adds those)."""
        from .cellnet import PICK_KINDS, SINGLE_ARM_KG, hands_full
        p = v.get("p") if isinstance(v.get("p"), dict) else None
        feas = st.meta.get("feasible")
        if p and feas and not feas(p):
            return "GRASP_INFEASIBLE"
        if p and len(st.arms) == 1 and float(p.get("mass", 0)) > SINGLE_ARM_KG and st.skill in PICK_KINDS:
            return "PAYLOAD_EXCEEDED"
        if st.skill in PICK_KINDS + ("TOOL_CHANGE",) and hands_full(n, st.arms):
            return "HANDS_FULL"
        if st.skill == "INDEX" and p and int(p.get("side") or 0) >= int(st.meta.get("sides", 4)) - 1:
            return "ALL_SIDES_DONE"
        if self.goal:
            bad = self.goal.guard(n, st, v)
            if bad:
                return bad[0]
        return None

    def fire(self, n, st, params):
        """The state after st fires with params and completes, or None if it cannot."""
        ok, b = n.enabled(st.name, params)
        if not ok:
            return None
        v = {k: x for k, x in b.items() if not k.startswith("_")}
        if self.static_check(n, st, v):
            return None
        c = clone(n)
        ok, _ = c.fire(st.name, {**params, "run_id": RUN_ID})
        if not ok:
            return None
        tok = next(t for t in c.places[f"RUN:{st.name}"] if t.get("run_id") == RUN_ID)
        return c if self._complete(c, st, tok) else None

    def successors(self, n):
        for st in self.skills:
            for prm in self._bindings(n, st):
                nxt = self.fire(n, st, prm)
                if nxt is not None:
                    yield self._step(st, prm), nxt

    @staticmethod
    def _step(st, prm):
        s = {"transition": st.name, "skill": st.skill, "arms": list(st.arms), "station": st.station}
        if prm.get("part"):
            s["part"] = prm["part"]
        if st.skill == "TOOL_CHANGE":
            s["params"] = {"tool": prm["tool"]}
        if st.meta.get("tool") and st.skill == "PICK":
            s["tool"] = st.meta["tool"]
        return s

    # ------------------------------------------------------------- search
    def plan(self, n):
        """Shortest sequence of skills from state n to the goal: (steps, info). steps None: no sequence exists
        (info["exhausted"]) or the search was cut off (info["cut_off"]). For parts from a camera the look-ahead is
    per part: a part put on a one-way station (nothing takes it from there) that the rule does not want it on."""
        if self.goal.done(n):
            return [], {"states": 1}
        k0 = key(n)
        if k0 in self.cache:
            return self.cache[k0]
        seen, q = {k0: None}, collections.deque([(n, k0)])
        while q:
            s, ks = q.popleft()
            for step, nxt in self.successors(s):
                kn = key(nxt)
                if kn in seen:
                    continue
                seen[kn] = (ks, step)
                if self.goal.done(nxt):
                    path, k = [], kn
                    while seen[k] is not None:
                        k, stp = seen[k]
                        path.append(stp)
                    res = (path[::-1], {"states": len(seen)})
                    self.cache[k0] = res
                    return res
                if len(seen) >= self.limit:
                    return None, {"states": len(seen), "cut_off": True}
                q.append((nxt, kn))
        res = (None, {"states": len(seen), "exhausted": True})
        self.cache[k0] = res
        return res

    def lookahead(self, net, st, params):
        """None if, should this skill succeed, the goal can still be reached; else (GOAL_DEAD_END, detail). A goal
        that is already out of reach (or unknowable) is not made worse by one more move: allowed."""
        if self.goal.sort:
            return self._oneway(net, st, params)
        snap, why = self.snapshot(net)
        if snap is None:
            return None
        now, info0 = self.plan(snap)
        if now is None:
            return None
        nxt = self.fire(snap, st, params)
        if nxt is None:
            return None
        after, info = self.plan(nxt)
        if after is None and info.get("exhausted"):
            return "GOAL_DEAD_END", {"step": self._step(st, params), "searched_states": info["states"],
                                     "hint": "should it succeed, no sequence of skills reaches the goal from there",
                                     "a_way_now": now[:3]}
        return None


    def _oneway(self, net, st, params):
        """Parts from a camera (a rule goal): a part put where no skill of the net takes a part from again (a
        one-way station: a bin) is finished there; if that is not where the rule wants it, it never will be."""
        dest = _dest(st) or ""
        if not dest.startswith("PART@"):
            return None
        if any(a.place == dest and a.var == "p" for s in self.r.skills for a in s.inputs):
            return None
        tok = next((t for p, t in net.find(_is_part) if t.get("part") == params.get("part")), None)
        allowed = (self.goal.sort or {}).get((tok or {}).get("cls"))
        if allowed is None or dest[5:] in allowed:
            return None
        return "GOAL_DEAD_END", {"step": self._step(st, params), "part": params.get("part"), "cls": tok.get("cls"),
                                 "to": dest[5:], "allowed": allowed,
                                 "hint": "nothing takes a part out of there again, and the rule wants it elsewhere"}


def rule_plan(sup, goal):
    """For parts that come and go (a camera's): the next PLACE for every part a hand holds, by the goal's rule and
    what that arm reaches. The belt intercepts themselves are timed by the policy against the tracking."""
    steps = []
    for place, tok in sup.net.find(_is_part):
        if not place.startswith("HELD@") or "@" in place[5:]:
            continue
        arm = place.split("@")[1]
        if len(arm) != 1:
            continue
        bins = (goal.sort or {}).get(tok.get("cls"), [])
        ok = [b for b in bins if any(st.skill == "PLACE" and st.station == b and st.arms == [arm] for st in sup.recipe.skills)]
        if ok:
            steps.append({"skill": "PLACE", "arms": [arm], "station": ok[0], "part": tok["part"]})
    return steps


# ================================================================== an offline net (tests, analysis, planning without a cell)
def tool_token(arm, tool, slot=None):
    from twoarm.tools import TOOLS
    caps = TOOLS[tool]
    return {"kind": "tool", "id": f"{arm}.{tool}", "tool": tool, "arm": arm, "jaws": caps["jaws"], "cup": caps["cup"],
            "nozzle": caps["nozzle"], "sensing": caps["sensing"], "slot": slot, "status": "verified"}


def offline_net(recipe, world, parts=None):
    """The net core.load builds, from the world's layout hint and tools instead of the sensors: every station free
    unless a part is on it, the scene's tools fitted and racked."""
    from ..engine.petri import Arc, Out, Transition
    net = Net()
    for a in ("a", "b"):
        net.add_place(f"READY@{a}")
        net.add_place(f"FAULT@{a}")
    net.add_place(UNV)
    for place, tok in recipe.initial:
        net.put(place, tok)
    for st in world.stations:
        net.add_place(f"PART@{st}")
        net.add_place(f"FREE@{st}")
    for place, tok in (parts if parts is not None else world.nominal()):
        net.put(place, dict(tok))
    for st in world.capacity:
        if not net.places.get(f"PART@{st}"):
            net.put(f"FREE@{st}", {"kind": "station", "station": st})
    for arm, tool in world.tools["fitted"].items():
        if tool:
            net.put(f"TOOL@{arm}", tool_token(arm, tool))
    for arm, rack in world.tools["rack"].items():
        for i, tool in enumerate(rack):
            net.put(f"RACK@{arm}", tool_token(arm, tool, f"rack_{arm}/{i}"))
    for st in recipe.skills:
        net.add_transition(Transition(st.name, st.inputs, [Out(f"RUN:{st.name}", run=True)] + st.grants,
                                      meta={"skill": st.skill, "arms": st.arms, "station": st.station}))
        net.add_transition(Transition(st.name + ":ok", [Arc(f"RUN:{st.name}", "run", {"run_id": "$run_id"})] + st.ok_in,
                                      st.ok_out))
    return net


def job(scene, name):
    spec = JOBS[scene][name]
    return {"name": name, **spec}
