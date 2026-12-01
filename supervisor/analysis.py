"""Offline check of a recipe(task specific topology,they are grouped and used for every skills,object,bounds given), before it ever runs: explore every reachable marking of its uncoloured skeleton,
INCLUDING failures, recoveries and reconciliation, and report, this helps our GIDE orchestrator for fault recovery in loop later once deployed in real world.

  - invariant violations (zone mutex, arm exclusivity, custody conservation, station capacity) in any state;
  - traps: states from which the goal can no longer be reached (deadlocks and livelocks), except states where a
    part has ended up somewhere the recipe has no skill for (out of recipe: an operator's or another recipe's job).

Colours and guards are dropped, so the skeleton can do MORE than the real net: a clean result is a proof for the
real net; a violation may be a false alarm to look at.

    python -m supervisor.analysis s2_handover
"""
from __future__ import annotations

import json
import sys

from .engine.petri import explore, product_safe
from twoarm.tools import TOOLS

from .recipes import ARMS, REGISTRY, WORLDS, _register_scenes

_register_scenes()

UNV = "PART?unverified"


def skeleton(recipe):
    W = WORLDS[recipe.scene]
    STATIONS, CAP = W.stations, W.capacity
    skills = [st for st in recipe.skills if st.skill not in ("HOME", "MOVE_TO")]
    places = set()
    trs = []
    part_places = set()

    def add(*ps):
        places.update(ps)

    for st in skills:
        run = f"RUN:{st.name.split('~')[0]}"      # a re-entry variant runs in its skill's RUN place
        cons = {}
        for a in st.inputs:
            cons[a.place] = cons.get(a.place, 0) + 1
            if a.var == "p":
                part_places.add(a.place)
        prod = {run: 1}
        for o in st.grants:
            prod[o.place] = prod.get(o.place, 0) + 1
        trs.append((st.name, cons, prod))
        ok_c = {run: 1}
        for a in st.ok_in:
            ok_c[a.place] = ok_c.get(a.place, 0) + 1
        ok_p = {}
        for o in st.ok_out:
            ok_p[o.place] = ok_p.get(o.place, 0) + 1
            if o.var == "p":
                part_places.add(o.place)
        trs.append((st.name + ":ok", ok_c, ok_p))
        alts = st.fail_skel or [{**{f"FAULT@{a}": 1 for a in st.arms}, UNV: 1}]
        tools_read = [a.place for a in st.inputs if a.place.startswith("TOOL@")]
        alts = [{**alt, **{tp: alt.get(tp, 0) + 1 for tp in tools_read if tp not in alt}} for alt in alts]   # tools come back
        for i, fail_p in enumerate(alts):                  # what a failure leaves: the recipe's rule or the generic one
            trs.append((f"{st.name}:fail{i}", {run: 1}, dict(fail_p)))
            add(*fail_p)
            part_places.update(p for p in fail_p if p.startswith(("PART@", "HELD@", "BELT", "QUEUE", "PRESENTED")))
        add(run, *cons, *prod, *ok_c, *ok_p)
    for a in ARMS:
        trs.append((f"RECOVER@{a}", {f"FAULT@{a}": 1}, {f"READY@{a}": 1}))
        add(f"FAULT@{a}", f"READY@{a}")
    held_places = {p for p in part_places if p.startswith("HELD@")}
    for z in recipe.zones:
        for p in list(places):
            if p.startswith(f"ZONE_{z}:") and not p.endswith(":free"):
                owners = p.split(":")[1]
                need = {f"READY@{o}": 1 for o in owners}
                inhib = [h for h in held_places if set(h.split("@")[1]) & set(owners)]
                trs.append((f"RELEASE_{p}", {p: 1, **need}, {f"ZONE_{z}:free": 1, **need}, inhib))
    for name, cons, prod, *inh in recipe.skel_internal:    # the supervisor's own transitions (allocation, misses)
        trs.append((name, dict(cons), dict(prod), *inh))
        add(*cons, *prod)
        part_places.update(cons)
        part_places.update(prod)
    initial = {}
    for p, _ in recipe.initial + W.nominal():              # the recipe's arms and zones, the WORLD's parts
        initial[p] = initial.get(p, 0) + 1
        add(p)
    for arm, tool in W.tools["fitted"].items():            # the scene's tools: fitted, and in the racks
        if tool:
            initial[f"TOOL@{arm}"] = initial.get(f"TOOL@{arm}", 0) + 1
            add(f"TOOL@{arm}")
    for arm, rack in W.tools["rack"].items():
        initial[f"RACK@{arm}"] = initial.get(f"RACK@{arm}", 0) + len(rack)
        add(f"RACK@{arm}")
    for p, n in recipe.skel_initial:                       # e.g. parts already on a belt
        initial[p] = initial.get(p, 0) + n
        add(p)
        part_places.add(p)
    for p, _ in W.nominal():
        part_places.add(p)
    for st in STATIONS:
        add(f"PART@{st}")
        part_places.add(f"PART@{st}")
        if st in CAP:
            add(f"FREE@{st}")
            if not initial.get(f"PART@{st}"):
                initial[f"FREE@{st}"] = 1
    # reconciliation may put an unverified part anywhere a part can be (the skeleton cannot know where it fell)
    for p in part_places:
        st = p.split("@")[-1]
        if st in CAP and p != f"FREE@{st}":                     # the reconciler drops the station's free token,
            busy = [q for q in places | part_places if q.endswith(f"@{st}") and not q.startswith("FREE")]   # never stacks
            trs.append((f"RECONCILE->{p}+", {UNV: 1, f"FREE@{st}": 1}, {p: 1}, busy))
            trs.append((f"RECONCILE->{p}", {UNV: 1}, {p: 1}, [f"FREE@{st}", *busy]))
        else:
            trs.append((f"RECONCILE->{p}", {UNV: 1}, {p: 1}))
    # a capacity station whose free token was consumed by a failed run gets it back when nothing is on/for it
    for st in CAP:
        free = f"FREE@{st}"
        holders = [p for p in places if p.endswith(f"@{st}") and p != free]
        runs_with = sorted({f"RUN:{s.name.split('~')[0]}" for s in skills
                            if any(a.place == free or (a.var == "p" and a.place.endswith(f"@{st}")) for a in s.inputs)})
        trs.append((f"RESTORE_{free}", {}, {free: 1}, [free, UNV, *holders, *runs_with]))
        add(free)
    add(UNV)
    places = sorted(places)
    return places, initial, trs, part_places


def check(recipe):
    W = WORLDS[recipe.scene]
    places, initial, trs, part_places = skeleton(recipe)
    # an arm's token is in a run whenever that run consumed READY@arm (an interlocked arm counts too)
    runs_of = {a: [p for p in places if p.startswith("RUN:") and any(
        arc.place == f"READY@{a}" for s in recipe.skills if f"RUN:{s.name}" == p for arc in s.inputs)] for a in ARMS}
    part_runs = [f"RUN:{s.name}" for s in recipe.skills if any(a.var == "p" for a in s.inputs)]

    def invariants(c):
        for z in recipe.zones:
            n = sum(v for p, v in c.items() if p.startswith(f"ZONE_{z}:"))
            if n != 1:
                return f"zone {z}: {n} tokens"
        for a in ARMS:
            n = c.get(f"READY@{a}", 0) + c.get(f"FAULT@{a}", 0) + sum(c.get(p, 0) for p in runs_of[a])
            if n != 1:
                return f"arm {a}: {n} tokens"
        n = sum(c.get(p, 0) for p in part_places) + c.get(UNV, 0) + sum(c.get(p, 0) for p in part_runs)
        want = len(W.parts) + sum(k for _, k in recipe.skel_initial)
        if n != want:
            return f"custody: {n} part tokens, expected {want}"
        for st in W.capacity:
            n = c.get(f"FREE@{st}", 0) + sum(v for p, v in c.items() if p.endswith(f"@{st}") and not p.startswith("FREE"))
            if n > 1:
                return f"station {st}: {n} (free + parts)"
        return None

    # a trap with a part somewhere this recipe never takes parts from (and never started with one) is OUT OF
    # RECIPE: e.g. the beam fell onto table B during S1. Only an operator or another recipe can continue from there;
    # that is expected, not a design fault. Any other trap is a design fault.
    consumed = {a.place for st in recipe.skills for a in st.inputs if a.var == "p"}
    outside = [p for p in part_places if p not in consumed and not initial.get(p) and p != UNV]

    def in_recipe(c):
        return not any(c.get(p, 0) for p in outside)

    reach = explore(places, initial, trs, lambda c: recipe.goal(c) or not in_recipe(c))
    bad = product_safe(places, initial, trs, invariants)
    return {"recipe": recipe.name, "places": len(places), "transitions": len(trs), **reach,
            "out_of_recipe_places": sorted(outside),
            "invariant_violations": bad, "proved": not bad and not reach["traps"] and not reach["cut_off"]}


# ================================================================== the generated cell nets, per job
def jobs_of(recipe_name):
    from .cell.goals import JOBS
    return list(JOBS.get(recipe_name.split(":", 1)[1], {}))


def check_cell(scene, job=None, limit=400000, recipe=None):
    """Prove a generated cell net for one job: unfold the colours that matter -- each named part, each tool type --
    and make the job's guards (order, route, process before target, finished parts stay) guards on transitions.
    Explore every reachable state, including failures, recoveries and reconciliation: invariants in every state,
    and no trap (a state from which the job can no longer be finished). Parts that come from a camera (S3) keep the
    uncoloured check of check()."""
    from .cell import goals as G
    from .cell.cellnet import PICK_KINDS, SINGLE_ARM_KG, model
    r = recipe or REGISTRY[f"cell:{scene}"]()          # recipe: a candidate net (a skill being registered)
    W = WORLDS[scene]
    if W.dynamic:
        res = check(r)
        return {**res, "job": job or "sort", "unfolded": False}
    m = model(scene)
    goal = G.Goal(G.job(scene, job), r, W) if job else None
    parts = {t["part"]: t for _, t in W.nominal()}
    ptoken = {**parts}
    skills = [st for st in r.skills if st.skill not in ("HOME", "MOVE_TO")]
    part_base = {"PART?unverified", "PRESENTED"} | {f"PART@{s}" for s in W.stations}
    for st in skills:
        for a in st.inputs:
            if a.var == "p":
                part_base.add(a.place)
        for o in st.ok_out:
            if o.var == "p":
                part_base.add(o.place)
    seam_base = {"SEAM_TODO", "SEAM_DONE"}
    places, trs, took, starts = set(), [], set(), {}

    def P(place, p):
        return f"{place}|{p}" if (place in part_base or place in seam_base) else place

    # tools by capability class: the net only ever reads capabilities, so tools with the same ones are one class
    cls_of = lambda t: "+".join(c for c in ("jaws", "cup", "nozzle") if TOOLS[t][c])
    tclasses = {a: sorted({cls_of(t) for t in m.tools[a]}) for a in ARMS}

    def tool_choices(st):
        """[(tool class assignment {arm: class})] for the TOOL@arm read arcs of st (its capability needs)."""
        need = [(a.place.split("@")[1], next(iter(a.where))) for a in st.inputs if a.place.startswith("TOOL@") and a.where]
        out = [{}]
        for arm, cap in need:
            out = [{**o, arm: t} for o in out for t in tclasses[arm] if cap in t.split("+")]
        return out

    def held_places_of(arms):
        return [f"{h}|{q}" for h in part_base if h.startswith("HELD@") and set(h.split("@")[1]) & set(arms) for q in parts] + \
               [f"PRESENTED|{q}" for q in parts]

    # job predicates over a state (a dict of counts)
    sides = {pr: int(v.get("sides", 1)) for pr, v in m.process.items()}
    dispense_runs = [f"RUN:{st.name.split('~')[0]}" for st in skills if st.skill == "DISPENSE"]

    def done(c, p):
        g = goal.parts[p]
        if not c.get(f"PART@{g['to']}|{p}"):
            return False
        if c.get(f"VK|{p}", 0) < len(g["via"]):
            return False
        for pr in g["process"]:
            if c.get(f"SEAM_TODO|{p}", 0) or c.get(f"SEAM_DONE|{p}", 0) < sides[pr] or \
                    any(c.get(f"{rp}|{p}", 0) for rp in dispense_runs):
                return False
        return True

    def job_ok(st, p, c):
        if not goal:
            return True
        if p not in goal.parts:
            return not goal.keep_others                            # GOAL_NOT_IN_JOB
        if done(c, p):
            s = goal.parts[p]["to"]                                # GOAL_PART_DONE, unless a part still needs its station
            if not any(q != p and not done(c, q) and (s in g2["via"][c.get(f"VK|{q}", 0):] or s == g2["to"])
                       for q, g2 in goal.parts.items()):
                return False
        for first, then in goal.order:
            if then == p and not done(c, first):
                return False                                       # GOAL_ORDER
        dest = next((o.place for o in st.ok_out if o.var == "p"), "")
        g = goal.parts[p]
        if dest.endswith("@" + g["to"]) and st.skill in ("PLACE", "SYNC_RELEASE", "SYNC_CARRY"):
            if c.get(f"VK|{p}", 0) < len(g["via"]):
                return False                                       # VIA_INCOMPLETE
            for pr in g["process"]:
                if c.get(f"SEAM_TODO|{p}", 0) or c.get(f"SEAM_DONE|{p}", 0) < sides[pr]:
                    return False                                   # PROCESS_INCOMPLETE
        return True

    for st in skills:
        base = st.name.split("~")[0]
        binds = any(a.var == "p" for a in st.inputs)
        for p in (parts if binds else [None]):
            tok = ptoken.get(p)
            if p is not None:
                feas = st.meta.get("feasible")
                if feas and not feas(tok):
                    continue
                if len(st.arms) == 1 and st.skill in PICK_KINDS and tok["mass"] > SINGLE_ARM_KG:
                    continue
            pairs = [({}, None)]
            if st.skill == "TOOL_CHANGE":
                arm = st.arms[0]
                pairs = [({arm: old}, new) for old in tclasses[arm] for new in tclasses[arm] if old != new]
            for tc in tool_choices(st) if st.skill != "TOOL_CHANGE" else [None]:
                for told, tnew in pairs:
                    tools = tc if tc is not None else told
                    tag = "|".join([p or "-"] + [f"{a}={t}" for a, t in sorted(tools.items())] + ([f"to={tnew}"] if tnew else []))
                    run = f"RUN:{base}|{tag}"

                    def mp(place, var):
                        if place.startswith("TOOL@"):
                            arm = place.split("@")[1]
                            return f"TOOL@{arm}|{tnew if (tnew and var == 'new') else tools[arm]}"
                        if place.startswith("RACK@"):
                            arm = place.split("@")[1]
                            return f"RACK@{arm}|{tnew if var == 'new' else tools[arm]}"
                        return P(place, p) if p else place

                    cons, prod = {}, {run: 1}
                    for a in st.inputs:
                        q = mp(a.place, a.var)
                        cons[q] = cons.get(q, 0) + 1
                    for o in st.grants:
                        prod[o.place] = prod.get(o.place, 0) + 1
                    inhib = held_places_of(st.arms) if st.skill in PICK_KINDS + ("TOOL_CHANGE",) else []
                    guard = (lambda c, st=st, p=p: job_ok(st, p, c)) if (goal and p and st.skill not in ("HOME", "MOVE_TO")) else None
                    trs.append((st.name + "|" + tag, cons, prod, inhib, guard))
                    starts[st.name + "|" + tag] = (f"{st.name}:ok|{tag}", bool(goal) and st.skill not in ("HOME", "MOVE_TO"))
                    if p:
                        took.update(q for q in cons if q.endswith(f"|{p}"))
                    okc = {run: 1}
                    for a in st.ok_in:
                        okc[a.place] = okc.get(a.place, 0) + 1
                    okp = {}
                    for o in st.ok_out:
                        if st.skill == "TOOL_CHANGE" and o.place.startswith(("TOOL@", "RACK@")):
                            q = f"TOOL@{st.arms[0]}|{tnew}" if o.place.startswith("TOOL@") else f"RACK@{st.arms[0]}|{told[st.arms[0]]}"
                        else:
                            q = mp(o.place, o.var)
                        okp[q] = okp.get(q, 0) + 1
                    via = goal.parts[p]["via"] if (goal and p in goal.parts) else []
                    dest = next((o.place for o in st.ok_out if o.var == "p"), "")
                    s_at = dest[5:] if dest.startswith("PART@") else None
                    ks = [k for k, s in enumerate(via) if s == s_at]
                    if ks:                                     # a route station: passing it advances the route
                        for k in ks:
                            trs.append((f"{st.name}:ok|{tag}|via{k}", okc, {**okp, f"VK|{p}": 1}, [],
                                        lambda c, p=p, k=k: c.get(f"VK|{p}", 0) == k))
                            places.add(f"VK|{p}")
                        trs.append((f"{st.name}:ok|{tag}", okc, okp, [],
                                    lambda c, p=p, ks=ks: c.get(f"VK|{p}", 0) not in ks))
                    else:
                        trs.append((f"{st.name}:ok|{tag}", okc, okp, [], None))
                    # failures: the recipe's rule, or the generic one; read tools come back
                    if st.skill == "TOOL_CHANGE":
                        arm = st.arms[0]
                        alts = [{f"FAULT@{arm}": 1, f"TOOL@{arm}|{told[arm]}": 1, f"RACK@{arm}|{tnew}": 1},
                                {f"FAULT@{arm}": 1, f"TOOL@{arm}|{tnew}": 1, f"RACK@{arm}|{told[arm]}": 1}]
                    else:
                        alts = []
                        for alt in st.fail_skel or [{**{f"FAULT@{a}": 1 for a in st.arms}, UNV: 1}]:
                            u = {}
                            for q, n in alt.items():
                                q2 = q if q.startswith(("FAULT@", "READY@")) else (mp(q, None) if p else q)
                                u[q2] = u.get(q2, 0) + n
                            for a in st.inputs:
                                if a.place.startswith("TOOL@"):
                                    q2 = mp(a.place, a.var)
                                    u[q2] = u.get(q2, 0) + 1
                            alts.append(u)
                    for i, alt in enumerate(alts):
                        trs.append((f"{st.name}:fail{i}|{tag}", {run: 1}, alt, [], None))
                    for q in list(cons) + list(prod) + list(okc) + list(okp) + [x for alt in alts for x in alt]:
                        places.add(q)
    # the supervisor's own transitions: recovery, the zone watcher, reconciliation, restoring station tokens
    for a in ARMS:
        trs.append((f"RECOVER@{a}", {f"FAULT@{a}": 1}, {f"READY@{a}": 1}, [], None))
        places |= {f"FAULT@{a}", f"READY@{a}"}
    part_places = {q for q in places if "|" in q and q.split("|")[0] in part_base}
    for p in parts:
        for b in part_base:
            part_places.add(f"{b}|{p}")
    for z in r.zones:
        for q in list(places):
            if q.startswith(f"ZONE_{z}:") and not q.endswith(":free"):
                owners = q.split(":")[1]
                need = {f"READY@{o}": 1 for o in owners}
                trs.append((f"RELEASE_{q}", {q: 1, **need}, {f"ZONE_{z}:free": 1, **need}, held_places_of(owners), None))
                if len(owners) > 1:                            # the watcher narrows a lock to the arms still holding
                    for keep in owners:
                        let_go = owners.replace(keep, "")
                        nq = f"ZONE_{z}:{keep}"
                        trs.append((f"NARROW_{q}->{keep}", {q: 1, **need}, {nq: 1, **need}, held_places_of(let_go), None))
                        places.add(nq)
    CAP = W.capacity
    runs_from = lambda st: [q for q in places if q.startswith("RUN:") and any(       # runs taking their part from st
        s.name.split("~")[0] == q[4:].split("|")[0] and any(a.var == "p" and a.place == f"PART@{st}" for a in s.inputs)
        for s in skills)]
    at_st = lambda st: [q for q in part_places if q.split("|")[0].endswith(f"@{st}") and not q.startswith("FREE")] + runs_from(st)
    for p in parts:
        unv = f"{UNV}|{p}"
        for q in sorted(part_places):
            b = q.split("|")[0]
            # the reconciler puts a part on a station, in one hand, or in both (never "over a station" or presented)
            if not q.endswith(f"|{p}") or q == unv or q.startswith("RUN:") or b.startswith("HELD@ab@") or b == "PRESENTED":
                continue
            both_jaws = (lambda c: all(any(c.get(f"TOOL@{a}|{t}", 0) for t in tclasses[a] if "jaws" in t) for a in ARMS)) \
                if b == "HELD@ab" else None                    # two holders: both arms' jaws closed on it
            st = b.split("@")[-1]
            via = goal.parts[p]["via"] if (goal and p in goal.parts and b.startswith("PART@")) else []
            ks = [k for k, s in enumerate(via) if s == st]
            variants = [({q: 1}, (lambda c, ks=ks, p=p: c.get(f"VK|{p}", 0) not in ks) if ks else None)] + \
                [({q: 1, f"VK|{p}": 1}, lambda c, k=k, p=p: c.get(f"VK|{p}", 0) == k) for k in ks]   # passing a route station
            for out, g in variants:
                gg = (lambda c, g=g, bj=both_jaws: (g is None or g(c)) and (bj is None or bj(c)))
                if st in CAP:
                    busy = at_st(st)
                    trs.append((f"RECONCILE->{q}+", {unv: 1, f"FREE@{st}": 1}, out, busy, gg))
                    trs.append((f"RECONCILE->{q}", {unv: 1}, out, [f"FREE@{st}", *busy], gg))
                else:
                    trs.append((f"RECONCILE->{q}", {unv: 1}, out, [], gg))
    runs = sorted(q for q in places if q.startswith("RUN:"))
    for st in CAP:
        free = f"FREE@{st}"
        runs_with = [q for q in runs if any(
            s.name.split("~")[0] == q[4:].split("|")[0] and
            any(a.place == free or (a.var == "p" and a.place.endswith(f"@{st}")) for a in s.inputs) for s in skills)]
        trs.append((f"RESTORE_{free}", {}, {free: 1}, [free, *[f"{UNV}|{q}" for q in parts], *at_st(st), *runs_with], None))
        places.add(free)
    # the initial marking: arms, zones, the world's parts, tools, free stations, the job's work orders
    initial = {}
    net0 = G.offline_net(r, W)
    if goal:
        for place, tok in goal.work_orders(net0):
            net0.put(place, tok)
    for place, toks in net0.places.items():
        for t in toks:
            k = t.get("kind")
            q = f"{place}|{t['part']}" if k in ("part", "seam") else f"{place}|{cls_of(t['tool'])}" if k == "tool" else place
            initial[q] = initial.get(q, 0) + 1
            places.add(q)
    places |= part_places | {f"VK|{p}" for p in parts}
    places = sorted(places)
    runs_of = {a: [q for q in runs if any(s.name.split("~")[0] == q[4:].split("|")[0] and
                                          any(arc.place == f"READY@{a}" for arc in s.inputs) for s in skills)] for a in ARMS}

    def invariants(c):
        for z in r.zones:
            n = sum(v for q, v in c.items() if q.startswith(f"ZONE_{z}:"))
            if n != 1:
                return f"zone {z}: {n} tokens"
        for a in ARMS:
            n = c.get(f"READY@{a}", 0) + c.get(f"FAULT@{a}", 0) + sum(c.get(q, 0) for q in runs_of[a])
            if n != 1:
                return f"arm {a}: {n} tokens"
        for p in parts:
            n = sum(v for q, v in c.items() if (q.endswith(f"|{p}") or f"|{p}|" in q) and
                    (q.startswith("RUN:") or q.split("|")[0] in part_base))
            if n != 1:
                return f"custody[{p}]: {n} tokens"
        for st in CAP:
            n = c.get(f"FREE@{st}", 0) + sum(v for q, v in c.items() if "|" in q and not q.startswith("RUN:")
                                              and q.split("|")[0].endswith(f"@{st}") and q.split("|")[0] in part_base)
            if n > 1:
                return f"station {st}: {n} (free + parts)"
        return None

    # a part where no skill that can take IT starts from (the beam fallen on a table only one arm reaches) is out of
    # the net's hands: an operator's job, not a design fault
    outside = [q for q in part_places if q not in took and not initial.get(q) and not q.startswith((UNV, "RUN:"))
               and not q.startswith(("SEAM_", "VK|"))]
    goal_fn = (lambda c: all(done(c, p) for p in goal.parts)) if goal else (lambda c: True)
    res = explore_guarded(places, initial, trs, lambda c: goal_fn(c) or any(c.get(q, 0) for q in outside), invariants, limit,
                          starts=starts)
    return {"recipe": r.name, "job": job, "unfolded": True, "places": len(places), "transitions": len(trs), **res,
            "out_of_recipe_places": sorted(outside),
            "proved": not res["invariant_violations"] and not res["traps"] and not res["cut_off"]}


def explore_guarded(places, initial, trs, goal, check, limit, starts=None):
    """Every reachable count-state (transitions with inhibitor places and guard predicates), invariant checks in
    each, then the states that cannot reach the goal.

    starts: {start transition: (its ok transition, refusable)}. The shield's dead-end look-ahead refuses a start
    whose SUCCESS leads to a state that cannot reach the goal, so such starts are not taken; failures (fail
    branches, reconciliation) are never refused. Computed as a fixpoint: good states -> refused starts -> states
    reachable without them -> good states again."""
    import collections
    idx = {p: i for i, p in enumerate(places)}
    T = [(name, [(idx[p], n) for p, n in cons.items()], [(idx[p], n) for p, n in prod.items()],
          [idx[p] for p in inhib if p in idx], guard) for name, cons, prod, inhib, guard in trs]
    start = tuple(initial.get(p, 0) for p in places)
    seen, order, edges, bad = {start}, [start], collections.defaultdict(list), []
    q = collections.deque([start])
    cut = False
    asdict = lambda s: {places[i]: n for i, n in enumerate(s) if n}
    while q:
        s = q.popleft()
        cs = asdict(s)
        msg = check(cs)
        if msg and len(bad) < 10:
            bad.append({"state": cs, "message": msg})
        for name, cons, prod, inhib, guard in T:
            if any(s[i] < n for i, n in cons) or any(s[i] for i in inhib):
                continue
            if guard is not None and not guard(cs):
                continue
            v = list(s)
            for i, n in cons:
                v[i] -= n
            for i, n in prod:
                v[i] += n
            v = tuple(v)
            edges[s].append((name, v))
            if v not in seen:
                if len(seen) >= limit:
                    cut = True
                    continue
                seen.add(v)
                order.append(v)
                q.append(v)
    goals = {s for s in seen if goal(asdict(s))}
    starts = starts or {}

    def good_set(refused):
        rev = collections.defaultdict(list)
        for s, outs in edges.items():
            for name, v in outs:
                if (s, name) not in refused:
                    rev[v].append(s)
        good, front = set(goals), list(goals)
        while front:
            v = front.pop()
            for s in rev[v]:
                if s not in good:
                    good.add(s)
                    front.append(s)
        return good

    refused, good = set(), good_set(set())
    for _ in range(6):
        new = set()
        for s, outs in edges.items():
            for name, v in outs:
                okn, refusable = starts.get(name, (None, False))
                if refusable:
                    oks = [w for n2, w in edges.get(v, []) if n2.startswith(okn)]
                    if oks and not any(w in good for w in oks):
                        new.add((s, name))
        if new == refused:
            break
        refused, good = new, good_set(new)
    reach, front = {start}, [start]                       # what can happen with those starts refused
    while front:
        s = front.pop()
        for name, v in edges.get(s, []):
            if (s, name) not in refused and v not in reach:
                reach.add(v)
                front.append(v)
    traps = [asdict(s) for s in order if s in reach and s not in good]
    dead = [asdict(s) for s in order if s in reach and not edges.get(s) and s not in good]
    return {"states": len(seen), "reachable_with_shield": len(reach), "refused_starts": len(refused),
            "goal_states": len(goals), "traps": len(traps),
            "trap_examples": traps[:5], "deadlocks": len(dead), "deadlock_examples": dead[:5], "cut_off": cut,
            "invariant_violations": bad}


def main(argv):
    names = argv or [n for n in REGISTRY if not n.startswith("cell:")] + [f"{n}#{j}" for n in REGISTRY
                                                                         if n.startswith("cell:") for j in jobs_of(n)]
    out = {}
    for n in names:
        name, _, job = n.partition("#")
        out[n] = check_cell(name.split(":", 1)[1], job or None) if name.startswith("cell:") else check(REGISTRY[name]())
    print(json.dumps(out, indent=1))
    return 0 if all(v["proved"] for v in out.values()) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
