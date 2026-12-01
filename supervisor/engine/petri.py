"""A small coloured Petri net: places hold typed tokens (dicts), transitions bind variables to tokens, fire
atomically, and every firing is traced. Invariants are checked after every change.

    net = Net()
    net.add_place("READY@a"); net.put("READY@a", {"kind": "arm", "arm": "a"})
    net.add_transition(Transition("A_PICK", inputs=[Arc("READY@a", "arm"), Arc("PART@table_a", "p", {"part": "$part"})],
                                  outputs=[Out("RUN:A_PICK", run=True)]))
    ok, info = net.fire("A_PICK", {"part": "bar"})

No I/O and no clocks in here: the supervisor passes `t` in. That keeps the net deterministic and testable.
"""
from __future__ import annotations

import collections
import copy
from dataclasses import dataclass, field
from typing import Callable


@dataclass
class Arc:
    """Input arc: take one token from `place` matching `where` and bind it to `var`.
    `where` values starting with "$" refer to bound variables / proposal parameters."""
    place: str
    var: str | None = None
    where: dict = field(default_factory=dict)


@dataclass
class Out:
    """Output arc: put a token into `place`: a copy of variable `var` (updated with `set`), a literal `token`, or
    (run=True) the run token that carries every bound variable."""
    place: str
    var: str | None = None
    token: dict | None = None
    set: dict = field(default_factory=dict)
    run: bool = False


@dataclass
class Transition:
    name: str
    inputs: list
    outputs: list
    guard: Callable | None = None          # guard(binding, ctx) -> (ok, reason, detail)
    meta: dict = field(default_factory=dict)


class NetError(Exception):
    pass


def _resolve(v, env):
    if isinstance(v, str) and v.startswith("$"):
        return env.get(v[1:])
    return v


def _matches(tok, where, env):
    for k, v in where.items():
        want = _resolve(v, env)
        if want is None:                    # unbound parameter: anything goes, and it gets bound below
            continue
        if tok.get(k) != want:
            return False
    return True


class Net:
    def __init__(self, trace_len=500):
        self.places: dict[str, list] = {}
        self.transitions: dict[str, Transition] = {}
        self.invariants: list[tuple[str, Callable]] = []
        self.trace = collections.deque(maxlen=trace_len)
        self.fired = 0
        self._tn = 0

    # ------------------------------------------------------------- structure
    def add_place(self, name):
        self.places.setdefault(name, [])

    def add_transition(self, t: Transition):
        for a in t.inputs:
            self.add_place(a.place)
        for o in t.outputs:
            self.add_place(o.place)
        self.transitions[t.name] = t

    def put(self, place, token):
        self.add_place(place)
        self.places[place].append(dict(token))

    def add_invariant(self, name, fn):
        """fn(marking) -> None if it holds, else a message."""
        self.invariants.append((name, fn))

    # ------------------------------------------------------------- reading
    def marking(self) -> dict:
        return copy.deepcopy(self.places)

    def counts(self) -> dict:
        return {p: len(v) for p, v in self.places.items()}

    def find(self, pred) -> list:
        """[(place, token)] for every token pred(token) is true of, including tokens bound inside run tokens."""
        out = []
        for p, toks in self.places.items():
            for t in toks:
                if pred(t):
                    out.append((p, t))
                if t.get("kind") == "run":
                    for v in t.get("vars", {}).values():
                        if isinstance(v, dict) and pred(v):
                            out.append((p, v))
        return out

    # ------------------------------------------------------------- binding / enabling
    def bind(self, name, params=None, prebound=None):
        """Try to bind every input arc. Returns (binding, None) or (None, missing) where missing lists the input
        places that had no matching token."""
        t = self.transitions.get(name)
        if t is None:
            raise NetError(f"no transition {name}")
        env = dict(params or {})
        binding, taken, missing = dict(prebound or {}), [], []
        env.update({k: v for k, v in binding.items() if not isinstance(v, dict)})
        for arc in t.inputs:
            pool = self.places.get(arc.place, [])
            hit = None
            for i, tok in enumerate(pool):
                if (arc.place, i) in taken:
                    continue
                if _matches(tok, arc.where, env):
                    hit = i
                    break
            if hit is None:
                missing.append(arc.place)
                continue
            taken.append((arc.place, hit))
            tok = pool[hit]
            if arc.var:
                binding[arc.var] = tok
            for k, v in arc.where.items():         # bind parameters an arc filtered on but nobody gave
                if isinstance(v, str) and v.startswith("$") and env.get(v[1:]) is None:
                    env[v[1:]] = tok.get(k)
        if missing:
            return None, missing
        binding["_taken"] = taken
        binding["_env"] = env
        return binding, None

    def enabled(self, name, params=None, ctx=None, prebound=None):
        """(True, binding) or (False, {"reason": ..., ...})."""
        binding, missing = self.bind(name, params, prebound)
        if binding is None:
            return False, {"reason": "NOT_ENABLED", "missing": missing}
        t = self.transitions[name]
        if t.guard:
            ok, reason, detail = t.guard(binding, ctx)
            if not ok:
                return False, {"reason": reason, "detail": detail}
        return True, binding

    # ------------------------------------------------------------- firing
    def fire(self, name, params=None, ctx=None, t_now=0.0, prebound=None, note=None):
        """Atomically consume inputs and produce outputs. Returns (True, record) or (False, why)."""
        ok, b = self.enabled(name, params, ctx, prebound)
        if not ok:
            self._trace(t_now, name, None, params, b, None, "rejected", note)
            return False, b
        before = self.counts()
        tr = self.transitions[name]
        taken = sorted(b.pop("_taken"), key=lambda x: -x[1])
        env = b.pop("_env")
        for place, i in taken:
            self.places[place].pop(i)
        produced = []
        for o in tr.outputs:
            if o.run:
                tok = {"kind": "run", "transition": name, "run_id": env.get("run_id"),
                       "vars": {k: v for k, v in b.items()},
                       "params": {k: v for k, v in env.items() if not isinstance(v, dict)}, **o.set}
            elif o.var:
                src = b.get(o.var)
                if src is None:
                    raise NetError(f"{name}: output needs unbound variable {o.var}")
                tok = dict(src)
                tok.update({k: _resolve(v, env) if not callable(v) else v(b, ctx) for k, v in o.set.items()})
            else:
                tok = {k: _resolve(v, env) if not callable(v) else v(b, ctx) for k, v in (o.token or {}).items()}
            self.places[o.place].append(tok)
            produced.append((o.place, tok))
        self.fired += 1
        rec = self._trace(t_now, name, before, params, {"ok": True}, self.counts(), "fired", note)
        bad = self.check_invariants()
        rec["invariants"] = bad
        return True, {"binding": b, "produced": produced, "env": env, "invariants": bad, "n": self.fired}

    def apply(self, name, consume, produce, t_now=0.0, note=None):
        """A supervisor-internal firing (recovery, reconciliation, operator confirmation): consume exact
        (place, token) pairs and produce (place, token) pairs, traced and invariant-checked like any firing."""
        before = self.counts()
        for place, tok in consume:
            pool = self.places.get(place, [])
            for i, x in enumerate(pool):
                if x is tok or x == tok:
                    pool.pop(i)
                    break
            else:
                raise NetError(f"{name}: token not in {place}: {tok}")
        for place, tok in produce:
            self.put(place, tok)
        self.fired += 1
        rec = self._trace(t_now, name, before, None, {"ok": True}, self.counts(), "applied", note)
        bad = self.check_invariants()
        rec["invariants"] = bad
        return bad

    def check_invariants(self):
        bad = []
        m = self.places
        for name, fn in self.invariants:
            msg = fn(m)
            if msg:
                bad.append({"invariant": name, "message": msg})
        return bad

    def _trace(self, t, name, before, params, guard, after, outcome, note):
        self._tn += 1
        rec = {"n": self._tn, "t": round(t, 3), "transition": name,
               "params": {k: v for k, v in (params or {}).items() if not isinstance(v, dict)},
               "guard": guard, "before": before, "after": after, "outcome": outcome, "note": note}
        self.trace.append(rec)
        return rec


# ------------------------------------------------------------------ offline analysis on the uncoloured skeleton
def explore(places, initial, transitions, goal, limit=50000):
    """Reachability over token COUNTS (colours and guards ignored: a superset of what can really happen).

    transitions: list of (name, {place: n consumed}, {place: n produced}[, inhibitor places that must be empty]).
    goal(counts) -> bool. Returns reachable state count, states violating nothing but unable to reach the goal
    (deadlocks / traps), and whether the search was cut off."""
    idx = {p: i for i, p in enumerate(places)}
    start = tuple(initial.get(p, 0) for p in places)
    seen, edges = {start: 0}, collections.defaultdict(list)
    queue, order = collections.deque([start]), [start]
    cut = False
    while queue:
        s = queue.popleft()
        for tr in transitions:
            name, cons, prod = tr[:3]
            inhib = tr[3] if len(tr) > 3 else ()
            if all(s[idx[p]] >= n for p, n in cons.items()) and all(s[idx[p]] == 0 for p in inhib):
                v = list(s)
                for p, n in cons.items():
                    v[idx[p]] -= n
                for p, n in prod.items():
                    v[idx[p]] += n
                v = tuple(v)
                edges[s].append((name, v))
                if v not in seen:
                    if len(seen) >= limit:
                        cut = True
                        continue
                    seen[v] = len(seen)
                    order.append(v)
                    queue.append(v)
    # backwards: which states can reach a goal state
    rev = collections.defaultdict(list)
    for s, outs in edges.items():
        for _, v in outs:
            rev[v].append(s)
    good = {s for s in seen if goal(dict(zip(places, s)))}
    frontier = list(good)
    while frontier:
        v = frontier.pop()
        for s in rev[v]:
            if s not in good:
                good.add(s)
                frontier.append(s)
    traps = [dict((p, n) for p, n in zip(places, s) if n) for s in order if s not in good]
    dead = [dict((p, n) for p, n in zip(places, s) if n) for s in order if not edges.get(s) and s not in good]
    return {"states": len(seen), "goal_states": sum(1 for s in seen if goal(dict(zip(places, s)))),
            "traps": len(traps), "trap_examples": traps[:5], "deadlocks": len(dead), "deadlock_examples": dead[:5],
            "cut_off": cut}


def product_safe(places, initial, transitions, check, limit=50000):
    """Every reachable count-state satisfies check(counts) -> message|None. Returns the violations found."""
    idx = {p: i for i, p in enumerate(places)}
    start = tuple(initial.get(p, 0) for p in places)
    seen, queue, bad = {start}, collections.deque([start]), []
    while queue and len(seen) < limit:
        s = queue.popleft()
        msg = check(dict(zip(places, s)))
        if msg:
            bad.append({"state": dict((p, n) for p, n in zip(places, s) if n), "message": msg})
        for tr in transitions:
            cons, prod = tr[1], tr[2]
            inhib = tr[3] if len(tr) > 3 else ()
            if all(s[idx[p]] >= n for p, n in cons.items()) and all(s[idx[p]] == 0 for p in inhib):
                v = list(s)
                for p, n in cons.items():
                    v[idx[p]] -= n
                for p, n in prod.items():
                    v[idx[p]] += n
                v = tuple(v)
                if v not in seen:
                    seen.add(v)
                    queue.append(v)
    return bad[:10]

