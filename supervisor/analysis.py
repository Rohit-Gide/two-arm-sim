"""Offline check of a recipe, before it ever runs: explore every reachable marking of its uncoloured skeleton,
INCLUDING failures, recoveries and reconciliation, and report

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

from .petri import explore, product_safe
from .recipes import ARMS, REGISTRY, STATIONS, WORLD_PARTS, nominal_world

UNV = "PART?unverified"


def skeleton(recipe):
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
        fail_p = {f"FAULT@{a}": 1 for a in st.arms}
        fail_p[UNV] = 1
        trs.append((st.name + ":fail", {run: 1}, fail_p))
        add(run, *cons, *prod, *ok_c, *ok_p, *fail_p)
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
    initial = {}
    for p, _ in recipe.initial + nominal_world():          # the recipe's arms and zones, the WORLD's parts
        initial[p] = initial.get(p, 0) + 1
        add(p)
    for p, _ in nominal_world():
        part_places.add(p)
    for st in STATIONS:
        add(f"FREE@{st}", f"PART@{st}")
        part_places.add(f"PART@{st}")
        if not initial.get(f"PART@{st}"):
            initial[f"FREE@{st}"] = 1
    # reconciliation may put an unverified part anywhere a part can be (the skeleton cannot know where it fell)
    for p in part_places:
        st = p.split("@")[-1]
        if st in STATIONS and p != f"FREE@{st}":                # the reconciler drops the station's free token,
            busy = [q for q in places | part_places if q.endswith(f"@{st}") and not q.startswith("FREE")]   # never stacks
            trs.append((f"RECONCILE->{p}+", {UNV: 1, f"FREE@{st}": 1}, {p: 1}, busy))
            trs.append((f"RECONCILE->{p}", {UNV: 1}, {p: 1}, [f"FREE@{st}", *busy]))
        else:
            trs.append((f"RECONCILE->{p}", {UNV: 1}, {p: 1}))
    # a capacity station whose free token was consumed by a failed run gets it back when nothing is on/for it
    for st in STATIONS:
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
    places, initial, trs, part_places = skeleton(recipe)
    runs_of = {a: [p for p in places if p.startswith("RUN:") and a in next(s.arms for s in recipe.skills
                                                                            if f"RUN:{s.name}" == p)] for a in ARMS}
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
        if n != len(WORLD_PARTS):
            return f"custody: {n} part tokens, expected {len(WORLD_PARTS)}"
        for st in STATIONS:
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


def main(argv):
    names = argv or list(REGISTRY)
    out = {n: check(REGISTRY[n]()) for n in names}
    print(json.dumps(out, indent=1))
    return 0 if all(v["proved"] for v in out.values()) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
