"""The supervisor: shield + Petri net + arm FSMs + integrity monitors + ground-truth auditor (CONTRACT.md).

Threads: one tick loop (20 Hz: alarms, virtual I/O, WAIT_PERMIT queue, auditor) and one thread per running skill
or recovery. Every change to the net or an FSM happens under `self.lk`; HTTP to the sim happens outside it."""
from __future__ import annotations

import collections
import copy

import numpy as np
import itertools
import json
import statistics
import threading
import time
import traceback

from .engine import fsm as F
from .cell import goals as G
from .execution import kin
from .execution import skills as K
from .execution.adapter import SimAdapter, SimRefused, VirtualIO
from .engine.petri import Arc, Net, Out, Transition
from pathlib import Path

from .recipes import ARMS, REGISTRY, WORLDS, _register_scenes

STALE_S = 3.0               # sensor state older than this: nothing new starts, and the cell suspends (SENSORS_STALE).
                            # The simulator (real-time physics on one machine) stalls up to about 1.5 s during S4's
                            # seams; a real cell sets it (--stale-s) from the measured metrics["sensor_age_max_s"],
                            # with the controller's own communication watchdog stopping the robot well below it

_register_scenes()

UNVERIFIED = "PART?unverified"
LEDGER_FILE = Path(__file__).resolve().parent / "state" / "ledger.json"
SUSPENDED_MODE, AUTO = "SUSPENDED", "AUTO"


def _is_part(t):
    return t.get("kind") == "part"


class Run:
    def __init__(self, rid, st, arms, params, steps, source):
        self.id, self.st, self.arms, self.params, self.steps, self.source = rid, st, arms, params, steps, source
        self.phase = None
        self.started = time.monotonic()
        self.exited = set()
        self.outcome = None


class Supervisor:
    def __init__(self, sim_url="http://127.0.0.1:8700", recipe=None):
        self.adapter = SimAdapter(sim_url)
        self.adapter.start()
        self.lk = threading.RLock()
        self.t0 = time.monotonic()
        self._ids = itertools.count(1)
        self.events = collections.deque(maxlen=300)
        self.proposals = collections.deque(maxlen=60)
        self._stop = threading.Event()
        self.external_reset = False
        self._persisted_n = -1
        self.recovering = set()                            # arms a recovery thread is moving
        self.goal = self.planner = None                    # the job, as a goal over the net (cell/goals.py)
        self._goal_spec, self._goal_reached = None, False
        self.adapter.wait_fresh(0, timeout=5.0)
        scene = (self.adapter.io() or {}).get("scene", "default")
        recipe = recipe or f"cell:{scene}"                 # the scene's generated cell net (cell/cellnet.py)
        world, src = self._read_ledger(scene)
        if world is not None and self._saved_goal:           # the job that was running: it resumes with the ledger
            self._goal_spec = self._saved_goal
        self.load(recipe, world=world, why=f"startup ({src})")
        threading.Thread(target=self._tick_loop, daemon=True).start()

    # ================================================================== setup
    @property
    def parks(self):
        return getattr(self.recipe, "parks", None) or self.W.parks

    def now(self):
        return time.monotonic() - self.t0

    def load(self, name, world=None, why="load"):
        """Build the net for recipe `name` and put the WORLD into it: `world` is [(place, part token)] -- the last
        known ledger -- or None for the layout hint. Either way every part token starts STALE and is verified from
        sensors before anything may use it; nothing is ever assumed back to a reset state."""
        io = self.adapter.io()
        scene = (io or {}).get("scene", "default")
        if name == "cell":
            name = f"cell:{scene}"
        if name not in REGISTRY:
            raise KeyError(f"no recipe {name}; have {list(REGISTRY)}")
        r = REGISTRY[name]()
        if r.scene != scene:
            raise ValueError(f"SCENE_MISMATCH: recipe {name} runs in scene {r.scene}; the simulator runs {scene}")
        with self.lk:
            self.recipe = r
            self.W = WORLDS[r.scene]
            self.zones = r.zones
            net = Net()
            for a in ARMS:
                net.add_place(f"READY@{a}")
                net.add_place(f"FAULT@{a}")
            net.add_place(UNVERIFIED)
            carried = world is not None and any(t.get("kind") == "seam" for _, t in world)
            for place, tok in r.initial:
                if carried and tok.get("kind") == "seam":      # the ledger's work orders, with their progress, win
                    continue
                net.put(place, tok)
            for st in self.W.stations:
                net.add_place(f"PART@{st}")
                net.add_place(f"FREE@{st}")
            hint = world if world is not None else self.W.nominal()
            for place, tok in hint:
                if tok.get("kind") == "seam":                  # a work order: done or still to do (a running one: to do)
                    net.put("SEAM_DONE" if place == "SEAM_DONE" else "SEAM_TODO", tok)
                    continue
                if tok.get("unknown"):
                    continue                                   # unknown objects are re-detected, not remembered
                if self.W.dynamic and not place.startswith(("PART@", "HELD@")):
                    self.emit("EVT_LOST_TRACK", part=tok.get("part"), place=place, why="restart: the camera re-finds it")
                    continue                                   # on a moving belt only the camera knows where it is
                place = place if place in ("HELD@a", "HELD@b", "HELD@ab") or place.startswith(("PART@", "HELD@ab@")) \
                    else tok.get("last_place") or UNVERIFIED
                net.put(place, {**tok, "status": "stale"})
            self.skill_by_name = {}
            for st in r.skills:
                net.add_transition(Transition(st.name, st.inputs, [Out(f"RUN:{st.name}", run=True)] + st.grants,
                                              meta={"skill": st.skill, "arms": st.arms, "station": st.station}))
                net.add_transition(Transition(st.name + ":ok", [Arc(f"RUN:{st.name}", "run", {"run_id": "$run_id"})] + st.ok_in,
                                              st.ok_out))
                self.skill_by_name[st.name] = st
            self._add_invariants(net)
            self.net = net
            self.vio = VirtualIO(self.adapter, {s: self.W.prefix(s) for s in self.W.stations})
            self.ext = {}                                      # recipe-private state (on_tick hooks)
            self.fsm = {a: F.ArmFSM(a) for a in ARMS}
            self.runs: dict[int, Run] = {}
            self.pending = []
            self.mode, self.suspend_reason = AUTO, None
            self.audit = {"desync_events": 0, "desync_seconds": 0.0, "silent_desyncs": 0, "detected_losses": 0,
                          "false_rejects": 0, "current": {}}
            self._desync_since = {}
            self.metrics = {"accepted": 0, "rejected": collections.Counter(), "decision_ms": collections.deque(maxlen=500),
                            "runs_ok": 0, "runs_failed": collections.Counter(), "bypasses": 0, "event_gaps": 0,
                            "invariant_violations": 0, "recoveries": 0}
            self.events.clear()
            self.proposals.clear()
            self.emit("EVT_RECIPE_LOADED", recipe=name, why=why, world="ledger" if world is not None else "layout hint")
            for _ in range(10):                               # let the delayed presence sensors fill
                self.vio.sample()
                time.sleep(self.vio.delay_s / 4 + 0.01)
            self._reconcile_locked(why)
            self._tools_from_sensors(why)
            if world is not None and why.startswith("startup"):
                self._restart_zones()
            if self._goal_spec:                                # the job carries over to the reloaded net
                try:
                    self._apply_goal(self._goal_spec, why, check=False)
                except G.GoalError as e:
                    self.emit("EVT_GOAL_DROPPED", goal=self._goal_spec.get("name"), reason=e.reason, detail=e.detail)
                    self.goal = self.planner = self._goal_spec = None

    def _restart_zones(self):
        """After a restart the ledger does not say which zones were locked. An arm whose body is inside a zone now
        gets that zone's lock (so the other arm cannot be sent in) and goes to FAULT: recovery takes it to its park,
        outside every zone, and the zone watcher then frees the zone. Nothing is assumed free that is occupied."""
        s = self.adapter.sensors()
        if s is None:
            return
        inside = {a: {z for z, box in self.zones.items() if any(kin.in_box(p, box) for p in kin.points(a, s["arms"][a]["joints"]))}
                  for a in ARMS}
        for z in self.zones:
            owners = "".join(a for a in ARMS if z in inside[a])
            free = self.net.places.get(f"ZONE_{z}:free", [])
            if not owners or not free:
                continue
            self.net.apply("RESTART_IN_ZONE", [(f"ZONE_{z}:free", free[0])],
                           [(f"ZONE_{z}:{owners}", {"kind": "zone", "zone": z, "by": owners})], t_now=self.now())
            for a in owners:
                for tok in list(self.net.places.get(f"READY@{a}", [])):
                    self.net.apply("RESTART_IN_ZONE", [(f"READY@{a}", tok)], [(f"FAULT@{a}", tok)], t_now=self.now())
                self.fsm[a].force(F.FAULT, self.now(), f"restart: inside zone {z}")
            self.emit("EVT_RESTART_IN_ZONE", zone=z, arms=owners,
                      hint="recover these arms: recovery takes them to their park, then the zone is free")
        self._check_inv(self.net.check_invariants(), "restart zones")

    # ------------------------------------------------------------------ the job (a goal over the net)
    def _apply_goal(self, spec, why, check=True):
        g = G.Goal(spec, self.recipe, self.W)
        planner = G.Planner(self.recipe, g)
        orders = g.work_orders(self.net)
        if check and g.parts:
            snap, _ = planner.snapshot(self.net)
            if snap is not None:
                for place, tok in orders:
                    snap.put(place, tok)
                steps, info = planner.plan(snap)
                if steps is None and info.get("exhausted"):
                    raise G.GoalError("GOAL_UNREACHABLE", {"why": "no sequence of this net's skills reaches it from the "
                                                                  "cell as it is", "searched_states": info["states"]})
        for place, tok in orders:
            self.net.put(place, tok)
        if orders:
            self.net.apply("WORK_ORDERS", [], [], t_now=self.now(), note=f"{len(orders)} process steps for {g.name}")
        self.goal, self.planner, self._goal_spec = g, planner, spec
        self._goal_reached = g.done(self.net)
        self.emit("EVT_GOAL_SET", goal=g.name, why=why, work_orders=len(orders), done=self._goal_reached)

    def set_goal(self, spec=None, job=None):
        with self.lk:
            if job:
                jobs = G.JOBS.get(self.W.scene, {})
                if job not in jobs:
                    return {"ok": False, "reason": "BAD_GOAL", "detail": {"job": job, "jobs": list(jobs)}}
                spec = G.job(self.W.scene, job)
            if not spec:
                return {"ok": False, "reason": "BAD_GOAL", "detail": "give job or goal"}
            try:
                self._apply_goal(spec, "set")
            except G.GoalError as e:
                return {"ok": False, "reason": e.reason, "detail": e.detail}
            return {"ok": True, "goal": self.goal.status(self.net)}

    def clear_goal(self):
        with self.lk:
            if self.goal:
                todo = [("SEAM_TODO", t) for t in self.net.places.get("SEAM_TODO", []) if t.get("part") in self.goal.parts]
                if todo:                                   # its work orders are withdrawn; done work stays recorded
                    self.net.apply("WORK_ORDERS_WITHDRAWN", todo, [], t_now=self.now())
                self.emit("EVT_GOAL_CLEARED", goal=self.goal.name)
            self.goal = self.planner = self._goal_spec = None
            return {"ok": True}

    def plan(self):
        """The planner's shortest sequence of skills from the cell as the ledger has it (running skills assumed to
        finish, faulted arms assumed recovered)."""
        t0 = time.perf_counter()
        with self.lk:
            if not self.goal:
                return {"ok": False, "reason": "NO_GOAL"}
            st = self.goal.status(self.net)
            if self.goal.sort and not self.goal.parts:
                return {"ok": True, "goal": st, "plan": G.rule_plan(self, self.goal), "kind": "rule"}
            snap, why = self.planner.snapshot(self.net)
            if snap is None:
                return {"ok": True, "goal": st, "plan": None, "blocked": why}
            steps, info = self.planner.plan(snap)
        return {"ok": True, "goal": st, "plan": steps, "search": info, "ms": round((time.perf_counter() - t0) * 1000, 1),
                **({"blocked": {"why": "GOAL_UNREACHABLE"}} if steps is None else {})}

    # ------------------------------------------------------------------ tools (capability tokens)
    def _tool_token(self, arm, tool, slot=None):
        from twoarm.tools import TOOLS
        caps = TOOLS[tool]
        return {"kind": "tool", "id": f"{arm}.{tool}", "tool": tool, "arm": arm, "jaws": caps["jaws"], "cup": caps["cup"],
                "nozzle": caps["nozzle"], "sensing": caps["sensing"], "slot": slot, "status": "verified"}

    def _tools_from_sensors(self, why):
        """Tool tokens = what the tool-ID sensor says is fitted and what the rack slots sense. Tools are cell
        equipment with ID chips: the sensors are authoritative, so the ledger is rebuilt from them."""
        tooling = (self.adapter.io() or {}).get("tooling") or {}
        if "fitted" not in tooling:
            return
        busy = {a for r in self.runs.values() for a in r.arms}
        old = [(p, t) for p, toks in self.net.places.items() if not p.startswith("RUN:") for t in toks
               if t.get("kind") == "tool" and t.get("arm") not in busy]
        new = []
        for arm, tool in tooling["fitted"].items():
            if arm not in busy and tool:
                new.append((f"TOOL@{arm}", self._tool_token(arm, tool)))
        for slot, tool in tooling["slots"].items():
            arm = slot.split("/")[0].split("_")[1]
            if arm not in busy and tool:
                new.append((f"RACK@{arm}", self._tool_token(arm, tool, slot)))
        key = lambda pt: (pt[0], pt[1]["id"], pt[1].get("slot"))
        if sorted(map(key, old)) == sorted(map(key, new)):
            return
        for p, _ in new:
            self.net.add_place(p)
        self.net.apply("TOOLS_SENSED", old, new, t_now=self.now(), note=why)
        self.emit("EVT_TOOLS_SENSED", why=why, fitted=tooling["fitted"])

    def switch_recipe(self, name):
        """Load another workflow over the cell AS IT IS: the world (parts, occupancy) carries over and is re-verified."""
        with self.lk:
            if self.runs or self.pending:
                return {"ok": False, "reason": "RUNS_ACTIVE"}
            world = self._world_tokens()
        self.load(name, world=world, why="recipe switch")
        return {"ok": True, "recipe": name}

    def _world_tokens(self):
        out = []
        for place, tok in self.net.find(_is_part):
            if place.startswith("RUN:"):
                place = tok.get("last_place") or UNVERIFIED
            out.append((place, copy.deepcopy(tok)))
        for place, tok in self.net.find(lambda t: t.get("kind") == "seam"):
            out.append(("SEAM_DONE" if place == "SEAM_DONE" else "SEAM_TODO", copy.deepcopy(tok)))
        return out

    def _read_ledger(self, scene="default"):
        self._saved_goal = None
        try:
            d = json.loads(LEDGER_FILE.read_text())
            if d.get("scene", "default") != scene:
                return None, f"saved ledger is for scene {d.get('scene', 'default')}: layout hint"
            self._saved_goal = d.get("goal")
            return [(p, t) for p, t in d["tokens"]], f"ledger saved at {d.get('saved')}"
        except (OSError, ValueError, KeyError):
            return None, "no saved ledger: layout hint"

    def _persist(self):
        """Write the world ledger whenever the net has changed, so a restart resumes from it, not from a guess."""
        mark = (self.net._tn, (self._goal_spec or {}).get("name"))
        if mark == self._persisted_n:
            return
        self._persisted_n = mark
        try:
            LEDGER_FILE.parent.mkdir(exist_ok=True)
            tmp = LEDGER_FILE.with_suffix(".tmp")
            tmp.write_text(json.dumps({"saved": time.strftime("%Y-%m-%d %H:%M:%S"), "recipe": self.recipe.name,
                                       "scene": self.W.scene, "goal": self._goal_spec,
                                       "tokens": self._world_tokens()}, default=str, indent=1))
            tmp.replace(LEDGER_FILE)
        except OSError as e:
            self.emit("EVT_INTERNAL", message=f"ledger not saved: {e}")

    def _add_invariants(self, net):
        r = self.recipe

        def zone_mutex(m, z):
            n = sum(len(v) for p, v in m.items() if p.startswith(f"ZONE_{z}:"))
            return None if n == 1 else f"zone {z} has {n} tokens (free + locks), expected 1"

        def arm_excl(m, a):
            n = len(net.find(lambda t: t.get("kind") == "arm" and t.get("arm") == a))
            return None if n == 1 else f"arm {a} token appears {n} times"

        def custody(m, part):
            n = len(net.find(lambda t: _is_part(t) and t.get("part") == part))
            return None if n == 1 else f"part {part} appears {n} times in the ledger"

        def capacity(m, st):
            n = sum(len(v) for p, v in m.items() if p == f"FREE@{st}" or (p.endswith(f"@{st}") and not p.startswith("FREE")))
            return None if n <= 1 else f"station {st}: free token and parts total {n} (> 1)"

        for z in r.zones:
            net.add_invariant(f"zone_mutex[{z}]", lambda m, z=z: zone_mutex(m, z))
        for a in ARMS:
            net.add_invariant(f"arm_exclusive[{a}]", lambda m, a=a: arm_excl(m, a))
        for p in self.W.parts:
            net.add_invariant(f"custody[{p}]", lambda m, p=p: custody(m, p))
        for st in self.W.capacity:
            net.add_invariant(f"capacity[{st}]", lambda m, st=st: capacity(m, st))

        def unique(m):
            ids = [t.get("part") for _, t in net.find(_is_part)]
            dup = {i for i in ids if ids.count(i) > 1}
            return f"part ids in the ledger twice: {sorted(dup)}" if dup else None
        net.add_invariant("custody[unique ids]", unique)

        def tools_unique(m):
            ids = [t.get("id") for _, t in net.find(lambda t: t.get("kind") == "tool")]
            dup = {i for i in ids if ids.count(i) > 1}
            return f"tools in the ledger twice: {sorted(dup)}" if dup else None
        net.add_invariant("tools[unique]", tools_unique)

    # ================================================================== events
    def emit(self, kind, **detail):
        detail = {("sim_event" if k == "event" else k): v for k, v in detail.items()}     # never shadow the name
        self.events.append({"t": round(self.now(), 3), "event": kind, **detail})

    def _check_inv(self, bad, where):
        if bad:
            self.metrics["invariant_violations"] += 1
            self.emit("EVT_INVARIANT_VIOLATED", where=where, violations=bad)
            self._suspend_locked("INVARIANT_VIOLATED", {"where": where, "violations": bad})

    # ================================================================== recipe services
    def s3_predict(self, pid, ahead=0.0):
        from .recipes import s3 as recipes_s3
        return recipes_s3.predict(self, pid, ahead)

    def belt_cfg(self, key):
        """A conveyor setting (window, stage): the loaded recipe's own (the cell net derives them from reach), else
        the scene's (the hand-written S3 recipe)."""
        own = (getattr(self.recipe, "belt", None) or {}).get(key)
        return own if own is not None else self.W.extra[key]

    def process_min_bar(self):
        return 3.0

    def belt_hold(self, run_id, on):
        """Conveyor interlock (S3): the belt pauses while a cup is down on a part (descent to lift-off) and resumes
        at the commanded speed when no run holds it. A part pinned on a running belt stops the parts behind it."""
        ext = self.ext.setdefault("belt", {"cmd": 0.0, "holders": set()})
        h = ext["holders"]
        before = bool(h)
        (h.add if on else h.discard)(run_id)
        if bool(h) != before:
            self.adapter.cmd("/api/conveyor", speed=0.0 if h else ext["cmd"])
            self.emit("EVT_BELT_HOLD", on=bool(h), run=run_id)

    def belt_command(self, body):
        ext = self.ext.setdefault("belt", {"cmd": 0.0, "holders": set()})
        if "speed" in body:
            ext["cmd"] = float(body["speed"])
            if ext["holders"]:
                body = {k: v for k, v in body.items() if k != "speed"}      # held: it resumes at the new speed
        return self.adapter.cmd("/api/conveyor", **body) if body else {"ok": True, "held": True}

    # ================================================================== zones
    def _zones_held(self, arm):
        out = set()
        for p, toks in self.net.places.items():
            if p.startswith("ZONE_") and not p.endswith(":free"):
                for t in toks:
                    if arm in (t.get("by") or ""):
                        out.add(t["zone"])
        return out

    def allowed_zones(self, arm, run_id=None):
        with self.lk:
            held = self._zones_held(arm)
            run = self.runs.get(run_id)
            if run and arm in run.exited:
                return set()
            return held

    def zone_exit(self, run_id, arm):
        with self.lk:
            run = self.runs.get(run_id)
            if run:
                run.exited.add(arm)
            for z in self._zones_held(arm):
                self.emit("EVT_ZONE_EXITED", arm=arm, zone=z, run=run_id)

    # ================================================================== shield
    def propose(self, prop: dict) -> dict:
        t0 = time.perf_counter()
        with self.lk:
            try:
                res = self._propose(prop)
            except Exception as e:                       # a malformed proposal must never take the supervisor down
                res = {"ok": False, "reason": "BAD_PROPOSAL", "detail": f"{type(e).__name__}: {e}"}
            ms = (time.perf_counter() - t0) * 1000
            res["decision_ms"] = round(ms, 3)
            self.metrics["decision_ms"].append(ms)
            if res["ok"]:
                self.metrics["accepted"] += 1
            else:
                self.metrics["rejected"][res["reason"]] += 1
            self.proposals.append({"t": round(self.now(), 3), "proposal": {k: v for k, v in prop.items()}, **res})
            return res

    def _propose(self, prop):
        if self.mode != AUTO:
            return {"ok": False, "reason": "SUPERVISOR_SUSPENDED", "detail": self.suspend_reason}
        arms = prop.get("arms") or ([prop["arm"]] if prop.get("arm") else [])
        skill = str(prop.get("skill", "")).upper()
        station, params = prop.get("station"), dict(prop.get("params") or {})
        if prop.get("part"):
            params["part"] = prop["part"]
        if not arms or any(a not in ARMS for a in arms):
            return {"ok": False, "reason": "BAD_PROPOSAL", "detail": "give arm: a|b or arms: [a, b]"}
        known = {st.skill for st in self.recipe.skills}
        if skill not in known:
            return {"ok": False, "reason": "UNKNOWN_SKILL", "detail": {"skill": skill, "known": sorted(known)}}
        cands = [st for st in self.recipe.skills if st.skill == skill and sorted(st.arms) == sorted(arms)
                 and (station is None or st.station == station)]
        if not cands:
            return {"ok": False, "reason": "NO_TRANSITION",
                    "detail": {"skill": skill, "arms": arms, "station": station,
                               "recipe_has": [[st.arms, st.station] for st in self.recipe.skills if st.skill == skill]}}
        want_tool = prop.get("tool") or (params.get("tool") if skill != "TOOL_CHANGE" else None)
        if want_tool and any(st.meta.get("tool") for st in cands):      # "a suction pick", "a jaw pick"
            cands = [st for st in cands if st.meta.get("tool") == want_tool] or cands[:0]
            if not cands:
                return {"ok": False, "reason": "NO_TRANSITION", "detail": {"skill": skill, "tool": want_tool}}
        if skill == "MOVE_TO" and not (isinstance(params.get("pos"), list) and len(params["pos"]) == 3):
            return {"ok": False, "reason": "BAD_PROPOSAL", "detail": "MOVE_TO needs params.pos [x, y, z]"}
        busy = {a: self.fsm[a].state for a in arms if self.fsm[a].state != F.IDLE}
        if busy:
            return {"ok": False, "reason": "ARM_NOT_READY", "detail": busy}
        missing = {}
        for st in cands:
            ok, b = self.net.enabled(st.name, params)
            if ok:
                return self._start(st, b, arms, params, prop)
            missing[st.name] = b
        wait_s = float(prop.get("wait_s") or 0)
        if wait_s > 0:
            entry = {"prop": prop, "cands": cands, "arms": arms, "params": params,
                     "deadline": time.monotonic() + wait_s, "id": next(self._ids)}
            self.pending.append(entry)
            for a in arms:
                self.fsm[a].to(F.WAIT, self.now(), f"waiting for {cands[0].name}")
                self.fsm[a].skill = skill
            self.emit("EVT_WAIT_PERMIT", arms=arms, skill=skill, missing=missing)
            return {"ok": True, "queued": True, "wait": entry["id"], "missing": missing}
        lacks = [m.get("missing", []) for m in missing.values()]        # a running skill holds its arm's tool token: an
        busy_arm = any(p.startswith("READY@") for m in lacks for p in m)    # arm that is not READY may well have the tool
        if not busy_arm and all(any(p.startswith("TOOL@") for p in m) for m in lacks):
            fitted = {a: (self.adapter.sensors() or {"arms": {}})["arms"].get(a, {}).get("tool") for a in arms}
            return {"ok": False, "reason": "TOOL_NOT_FITTED",
                    "detail": {"needs": [st.meta.get("needs") for st in cands], "fitted": fitted,
                               "hint": "TOOL_CHANGE to a tool with that capability"}}
        return {"ok": False, "reason": "NOT_ENABLED", "detail": missing}

    def _start(self, st, b, arms, params, prop):
        vars_ = {k: v for k, v in b.items() if not k.startswith("_")}
        p = vars_.get("p")
        if p and (p.get("unknown") or p.get("status") != "verified"):
            return {"ok": False, "reason": "PART_UNVERIFIED", "detail": {"part": p.get("part"), "status": p.get("status")}}
        if st.skill in ("PLACE", "SYNC_CARRY") and st.station in self.W.capacity and self.vio.read().get(st.station):
            self.emit("EVT_SENSOR_DISAGREES", station=st.station, ledger="free", sensor="occupied")
            return {"ok": False, "reason": "STATION_OCCUPIED",
                    "detail": {"station": st.station, "virtual_presence": True, "ledger_said": "free"}}
        if p and len(arms) == 1 and p["mass"] > 18.0:
            return {"ok": False, "reason": "PAYLOAD_EXCEEDED", "detail": {"part": p["part"], "mass": p["mass"],
                                                                          "limit_kg": 18.0, "hint": "a two-arm skill"}}
        if st.check:
            bad = st.check(self, vars_, params)
            if bad:
                return {"ok": False, "reason": bad[0], "detail": bad[1]}
        if self.goal and st.skill not in G.MOVING:          # the job: its guards, then the dead-end look-ahead
            bad = self.goal.guard(self.net, st, vars_)
            if not bad:
                resolved = {**params, **({"part": p["part"]} if p else {})}
                bad = self.planner.lookahead(self.net, st, resolved)
            if bad:
                return {"ok": False, "reason": bad[0], "detail": bad[1]}
        steps = st.steps(vars_, {**params, "_sup": self})      # recipe step builders may read live state
        sens = self.adapter.sensors()
        if sens is None:
            return {"ok": False, "reason": "NO_SENSORS", "detail": "no state from the cell yet"}
        if self.adapter.age() > STALE_S or self.adapter.io_age() > STALE_S:
            return {"ok": False, "reason": "NO_SENSORS", "detail": {"state_age_s": round(self.adapter.age(), 2),
                                                                   "io_age_s": round(self.adapter.io_age(), 2)}}
        q_now = {a: sens["arms"][a]["joints_cmd"] for a in ARMS}
        granted = {o.token["zone"] for o in st.grants if o.token and o.token.get("kind") == "zone"}
        allowed = {a: self._zones_held(a) | (granted if a in arms else set()) for a in ARMS}
        bad = K.dry_run(steps, q_now, self.zones, allowed)
        if bad:
            return {"ok": False, "reason": bad[0], "detail": bad[1]}
        rid = next(self._ids)
        params = dict(params, run_id=rid)
        ok, info = self.net.fire(st.name, params, t_now=self.now(), note=prop.get("source"))
        if not ok:
            return {"ok": False, "reason": info["reason"], "detail": info}
        self._check_inv(info["invariants"], st.name)
        run = Run(rid, st, arms, params, steps, prop.get("source"))
        self.runs[rid] = run
        for a in arms:
            self.fsm[a].skill, self.fsm[a].run = st.skill, rid
        self.emit("EVT_SKILL_STARTED", run=rid, transition=st.name, arms=arms, skill=st.skill, station=st.station)
        threading.Thread(target=self._exec, args=(run,), daemon=True).start()
        return {"ok": True, "run": rid, "transition": st.name}

    # ================================================================== execution
    def set_phase(self, run_id, state):
        with self.lk:
            if self.mode != AUTO:
                return
            run = self.runs.get(run_id)
            if not run:
                return
            run.phase = state
            for a in run.arms:
                self.fsm[a].to(state, self.now(), f"{run.st.name} run {run_id}")
            self.emit("EVT_PHASE", run=run_id, arms=run.arms, phase=state)

    @property
    def suspended(self):
        return self.mode != AUTO

    def _exec(self, run: Run):
        ex = K.Executor(self, run.id, run.arms, run.steps)
        with self.lk:                                       # an arm that already holds a part keeps being watched
            rt = self._run_token(run)
            held = [v for v in (rt or {}).get("vars", {}).values() if _is_part(v)]
            held += [t for p, t in self.net.find(_is_part) if p.startswith("HELD@")]
            for tok in held:
                g = tok.get("grasp") or {}
                for a in run.arms:
                    if a in (g.get("arm") or "") and g.get("tool") == "vacuum":
                        ex.custody[a] = {"tool": "vacuum", "min_bar": K.HOLD_BAR}
                    elif a in (g.get("arm") or ""):
                        ex.custody[a] = {"width": tok.get("grasp_width", tok["size"][1]), "force": float(tok.get("grip_force", 200.0))}
        try:
            res = ex.run()
        except K.SkillFail as e:
            self._finish_fail(run, e.code, e.detail)
            return
        except Exception as e:                              # a bug in a skill: fail safe, keep the trace
            self._finish_fail(run, "INTERNAL", {"error": repr(e), "trace": traceback.format_exc()[-800:]})
            return
        self._finish_ok(run, res)

    def _run_token(self, run):
        for t in self.net.places.get(f"RUN:{run.st.name}", []):
            if t.get("run_id") == run.id:
                return t
        return None

    def _finish_ok(self, run, res):
        with self.lk:
            suspended = self.mode != AUTO
            tok = self._run_token(run)
            if tok is None:
                return
            vars_ = copy.deepcopy(tok["vars"])
            if run.st.update:
                for var, upd in run.st.update(vars_, res, run.params).items():
                    vars_[var] = {**vars_[var], **upd, "t": round(self.now(), 3)}
            if suspended:                                   # suspended at the very end (a bypass, a gap): the
                for v in vars_.values():                    # skill finished, but nothing it moved is vouched for:
                    if isinstance(v, dict) and v.get("kind") == "part":     # resume reconciles it from sensors
                        v["status"] = "stale"
            if self.goal:
                self.goal.note(run.st, vars_)
            ok, info = self.net.fire(run.st.name + ":ok", {"run_id": run.id}, t_now=self.now(), prebound=vars_,
                                     note="EVT_SKILL_COMPLETE")
            if not ok:
                self.emit("EVT_INTERNAL", message="completion transition not enabled", detail=info)
                return
            self._check_inv(info["invariants"], run.st.name + ":ok")
            run.outcome = "ok"
            self.metrics["runs_ok"] += 1
            for a in run.arms:
                if self.fsm[a].state != F.PAUSED:
                    self.fsm[a].to(F.IDLE, self.now(), f"{run.st.name} complete")
                self.fsm[a].skill = self.fsm[a].run = None
            self.emit("EVT_SKILL_COMPLETE", run=run.id, transition=run.st.name, evidence=res.get("evidence"))
            self.runs.pop(run.id, None)
            if self.goal and not self._goal_reached and self.goal.done(self.net):
                self._goal_reached = True
                self.emit("EVT_GOAL_REACHED", goal=self.goal.name)

    def _finish_fail(self, run, code, detail):
        self._stop_arms(run.arms, code)                     # whatever the arm was doing, it stops (policy above)
        if run.id in self.ext.get("belt", {}).get("holders", ()):
            try:
                self.belt_hold(run.id, False)
            except Exception:
                pass
        io = self.adapter.io() or {}
        for a in run.arms:                                  # a process left running is switched off
            if ((io.get("dispense") or {}).get(a) or {}).get("on"):
                try:
                    self.adapter.cmd(f"/api/arm/{a}/dispense", action="off")
                except Exception:
                    pass
        truth = self.adapter.truth()
        with self.lk:
            tok = self._run_token(run)
            run.outcome = code
            self.metrics["runs_failed"][code] += 1
            self._judge_failure(run, code, detail, tok, truth)
            if tok is not None:
                if run.st.on_fail:                         # the recipe says what this failure leaves behind
                    produce = run.st.on_fail(copy.deepcopy(tok["vars"]), code, detail if isinstance(detail, dict) else {})
                else:
                    produce = []
                    for v in tok["vars"].values():
                        if v.get("kind") == "arm":           # an interlocked arm that was not in the run is unharmed
                            produce.append((f"FAULT@{v['arm']}" if v["arm"] in run.arms else f"READY@{v['arm']}", v))
                        elif _is_part(v):
                            produce.append((UNVERIFIED, {**v, "status": "stale", "last_place": self._input_place(run.st, v),
                                                         "evidence": {"failed": code, **(detail if isinstance(detail, dict) else {})}}))
                given = {id(t) for _, t in produce} | {t.get("id") for _, t in produce if t.get("kind") == "tool"}
                for v in tok["vars"].values():              # a tool a failed skill only READ stays where it was
                    if v.get("kind") == "tool" and v.get("id") not in given:
                        produce.append((f"TOOL@{v['arm']}", v))
                for place, _ in produce:
                    self.net.add_place(place)
                bad = self.net.apply(run.st.name + ":fail", [(f"RUN:{run.st.name}", tok)], produce, t_now=self.now(),
                                     note=code)
                self._check_inv(bad, run.st.name + ":fail")
            for a in run.arms:
                if self.fsm[a].state != F.PAUSED:
                    self.fsm[a].force(F.FAULT, self.now(), code)
                self.fsm[a].skill = self.fsm[a].run = None
            self.emit("EVT_SKILL_FAILED", run=run.id, transition=run.st.name, code=code, detail=_short(detail))
            self.runs.pop(run.id, None)

    @staticmethod
    def _input_place(st, tok):
        for a in st.inputs:
            if a.var and a.var == "p":
                return a.place
        return None

    def _judge_failure(self, run, code, detail, tok, truth):
        """Auditor: was this failure a real loss the guards caught, or a false reject? Judged 1.5 s later, when the
        physics has played out (a leaking cup is caught while the part still hangs on it, a moment before it drops)."""
        if tok is None:
            return
        parts = [v for v in tok["vars"].values() if _is_part(v)]
        if not hasattr(self, "_judgements"):
            self._judgements = []
        self._judgements.append({"due": time.monotonic() + 1.5, "arms": list(run.arms), "code": code,
                                 "parts": [p["part"] for p in parts], "station": run.st.station})

    def _judge_pending(self):
        now = time.monotonic()
        keep = []
        for j in getattr(self, "_judgements", []):
            if now < j["due"]:
                keep.append(j)
                continue
            truth = self.adapter.truth()
            if truth is None:
                continue
            self._judge_now(j, truth)
        self._judgements = keep

    def _judge_now(self, j, truth):
        code = j["code"]
        for name in j["parts"]:
            tp = truth["parts"].get(name, {})
            held_by = set(tp.get("held_by") or [])
            carried = set(j["arms"]) <= held_by and not tp.get("resting_on")    # really in the air, in that hand
            if code in ("CUSTODY_LOST", "WEIGHT_NOT_VERIFIED", "GRASP_NOT_VERIFIED", "VACUUM_NOT_VERIFIED"):
                if carried:
                    self.audit["false_rejects"] += 1
                    self.emit("AUDIT_FALSE_REJECT", code=code, part=name, truth="still held")
                elif code == "VACUUM_NOT_VERIFIED":
                    self.emit("AUDIT_CORRECT_REFUSAL", code=code, part=name, truth="never held: refused before lifting")
                else:
                    self.audit["detected_losses"] += 1
                    self.emit("AUDIT_LOSS_CAUGHT", code=code, part=name, truth=f"on {tp.get('resting_on')}")
            elif code == "PLACE_NOT_VERIFIED":
                st = j["station"]
                if st and st in self.W.stations and self.W.truth_at(tp, st) and not held_by:
                    self.audit["false_rejects"] += 1
                    self.emit("AUDIT_FALSE_REJECT", code=code, part=name, truth=f"really on {st}")

    # ================================================================== recovery & reconciliation
    def recover(self, arms):
        with self.lk:
            arms = [a for a in arms if a in ARMS]
            bad = {a: self.fsm[a].state for a in arms if self.fsm[a].state not in (F.FAULT, F.PAUSED)}
            if bad or not arms:
                return {"ok": False, "reason": "NOT_IN_FAULT", "detail": bad}
            if self.mode != AUTO:
                return {"ok": False, "reason": "SUPERVISOR_SUSPENDED", "detail": "resume first"}
            for a in arms:
                self.fsm[a].force(F.RECOVERY, self.now(), "operator recover")
            self.recovering |= set(arms)
            self.emit("EVT_RECOVERY_STARTED", arms=arms)
        threading.Thread(target=self._recover, args=(arms,), daemon=True).start()
        return {"ok": True, "arms": arms}

    def _rcmd(self, path, **body):
        """A recovery command: refused once the cell is suspended (a suspend stops the arms; recovery must not start
        them again). The recovery then fails and the arms stay in FAULT."""
        if self.mode != AUTO:
            raise K.SkillFail("SUSPENDED_DURING_RECOVERY", {"command": path, "suspend": self.suspend_reason})
        return self.adapter.cmd(path, **body)

    def _holding(self, s, a):
        """Jaws on something, or the cup holding a vacuum (the sensors, not the ledger). Pneumatic jaws report it only
        by their part-gripped switch RI[3]; servo jaws by squeeze force and width."""
        st = s["arms"][a]
        if st.get("tool") == "pneumatic":
            return bool(((st.get("signals") or {}).get("RI") or {}).get("RI[3]")) or self._sucking(s, a)
        g = st["gripper"]
        return (g["squeeze_n"] >= 50 and g["width"] > 0.01) or self._sucking(s, a)

    @staticmethod
    def _sucking(s, a):
        return (s["arms"][a].get("vacuum") or {}).get("pressure_bar", 0.0) <= K.HOLD_BAR

    def _settle_and_reset(self, arms):
        """Make the arms safe to move: release what is not really held, relieve two-arm stress, then clear faults and
        check they STAY clear. Order matters: a fault reset into a still-stressed closed chain, or a payload change
        while a part is still dropping, trips the motors again."""
        ad = self.adapter
        s = ad.sensors()
        for a in arms:                                    # a cup without a real vacuum lets go first; wait for the drop
            v = s["arms"][a].get("vacuum") or {}
            if v.get("on") and not self._sucking(s, a) and s["arms"][a].get("tool") == "vacuum":
                self._rcmd(f"/api/arm/{a}/vacuum", action="off")
        time.sleep(0.8)
        s = ad.sensors()
        both = [a for a in ARMS if self._holding(s, a) and not self._sucking(s, a)]
        if len(both) == 2 and not s["arms"]["b"].get("soft_float"):
            self._rcmd("/api/arm/b/soft_float", enabled=True, stiffness=0.1)    # one part, two arms: the follower yields
            self.emit("EVT_RECOVERY_STEP", step="follower B to soft float before the fault reset")
        for a in arms:
            if not self._holding(s, a) and s["arms"][a]["payload_declared_kg"]:
                self._rcmd(f"/api/arm/{a}/payload", mass=0.0)
        for attempt in range(3):
            for a in arms:
                if ad.sensors()["arms"][a].get("fault"):
                    self._rcmd(f"/api/arm/{a}/reset_fault")
            time.sleep(0.5)
            s = ad.sensors()
            still = {a: s["arms"][a]["fault"] for a in arms if s["arms"][a].get("fault")}
            if not still:
                return s
            self.emit("EVT_RECOVERY_STEP", step=f"fault came back after reset (attempt {attempt + 1})", faults=still)
        raise K.SkillFail("FAULT_PERSISTS", {"faults": still})

    def _supported_station(self, s, a):
        """The station right under arm a's tool whose presence sensor is on: what the jaws hold rests on it."""
        tcp = s["arms"][a]["tcp"]["world"]["pos"]
        vio = self.vio.read()
        for st, v in self.W.stations.items():
            if vio.get(st) and abs(tcp[0] - v["xy"][0]) < 0.35 and abs(tcp[1] - v["xy"][1]) < 0.35 and tcp[2] < v["top"] + 0.25:
                return st
        return None

    def _recover(self, arms):
        ad = self.adapter
        try:
            s = self._settle_and_reset(arms)
            for a in arms:                            # jaws closed on a part that still rests on the station below:
                st = self._supported_station(s, a) if s["arms"][a].get("tool") in ("pneumatic", "jaws", "combo") else None
                if st and self._holding(s, a) and not self._sucking(s, a):      # let go, it stays where it lies
                    self._rcmd(f"/api/arm/{a}/gripper", action="open")
                    self._rcmd(f"/api/arm/{a}/payload", mass=0.0)
                    self.emit("EVT_RECOVERY_STEP", step=f"arm {a} opens: the part rests on {st}")
                    time.sleep(0.8)
                    s = ad.sensors()
            free = [a for a in arms if not self._holding(s, a)]
            for a in free:
                tool = s["arms"][a].get("tool", "jaws")
                if tool in ("jaws", "pneumatic", "combo"):
                    self._rcmd(f"/api/arm/{a}/gripper", action="open")
                if tool == "vacuum" and (s["arms"][a].get("vacuum") or {}).get("on"):
                    self._rcmd(f"/api/arm/{a}/vacuum", action="off")
                self._rcmd(f"/api/arm/{a}/payload", mass=0.0)
                if s["arms"][a].get("soft_float"):
                    self._rcmd(f"/api/arm/{a}/soft_float", enabled=False)
                tcp = s["arms"][a]["tcp"]["world"]["pos"]
                steps = [("line", a, [tcp[0], tcp[1], max(tcp[2], min(K.TRANSIT_Z, tcp[2] + 0.15))], 0.0, 0.2),
                         ("pose", a, self.parks[a], 0.0, 0.4)]
                with self.lk:
                    allowed = {x: self._zones_held(x) for x in ARMS}
                for step in steps:
                    sn = ad.sensors()
                    if K.dry_run([step], {a: sn["arms"][a]["joints_cmd"]}, self.zones, allowed):
                        raise K.SkillFail("RECOVERY_PATH_BLOCKED", {"arm": a, "step": step[0]})
                    try:
                        r = self._rcmd(f"/api/arm/{a}/move_{'line' if step[0] == 'line' else 'pose'}",
                                   pos=step[2], tool_down=0.0, speed=step[4])
                    except SimRefused as e:
                        if step[0] == "line":
                            continue                            # cannot go straight up: try the joint move
                        raise K.SkillFail("RECOVERY_REFUSED", {"arm": a, "error": e.body.get("error")})
                    end = time.monotonic() + 3 * r["duration"] + 5
                    while time.monotonic() < end:
                        sn = ad.sensors()
                        if sn["arms"][a]["last_done_id"] >= r["id"] and sn["arms"][a]["status"] != "moving":
                            break
                        time.sleep(0.03)
            time.sleep(0.2)
            s = ad.sensors()
            with self.lk:
                for a in arms:
                    for tok in list(self.net.places.get(f"FAULT@{a}", [])):
                        self.net.apply("RECOVER", [(f"FAULT@{a}", tok)], [(f"READY@{a}", tok)], t_now=self.now())
                holding = {a for a in ARMS if self._holding(s, a)}
                for p, toks in list(self.net.places.items()):
                    if p.startswith("ZONE_") and not p.endswith(":free"):
                        for tok in list(toks):
                            owners = set(tok.get("by", ""))
                            if owners <= set(arms) | {a for a in ARMS if self.fsm[a].state == F.IDLE} and not (owners & holding) \
                                    and not any(set(r.arms) & owners for r in self.runs.values()):
                                self.net.apply("RELEASE_ZONE", [(p, tok)],
                                               [(f"ZONE_{tok['zone']}:free", {"kind": "zone", "zone": tok["zone"]})],
                                               t_now=self.now())
                                self.emit("EVT_ZONE_EXITED", arm=tok.get("by"), zone=tok["zone"], why="recovery")
                for p, tok in self.net.find(_is_part):  # what these arms held is re-verified after what recovery did
                    if p.startswith("HELD@") and set(p.split("@")[1]) & set(arms):
                        tok["status"] = "stale"
                self._reconcile_locked("recovery", s)
                self._tools_from_sensors("recovery")
                for a in arms:
                    self.fsm[a].to(F.IDLE, self.now(), "recovered")
                self.metrics["recoveries"] += 1
                self.emit("EVT_RECOVERED", arms=arms, holding=sorted(holding))
                self._check_inv(self.net.check_invariants(), "recovery")
        except Exception as e:
            with self.lk:
                for a in arms:
                    self.fsm[a].force(F.FAULT, self.now(), f"recovery failed: {e}")
                self.emit("EVT_RECOVERY_FAILED", arms=arms, error=str(e))
        finally:
            with self.lk:
                self.recovering -= set(arms)

    def _reconcile_locked(self, why, s=None):
        """Make the ledger agree with the sensors for the WHOLE cell (CONTRACT.md §8):
        1. every stale/unverified part: held if a gripper's stroke and force fit it; else where the ledger last had
           it if that station's presence sensor is on; else the one unexplained occupied station, if exactly one;
           else PART?unverified (an operator must say).
        2. an occupied station no part token explains gets an UNKNOWN token: it blocks the station until identified.
        3. FREE@station exists iff nothing is on, bound for, or being taken from that station."""
        s = s or self.adapter.sensors()
        vio = self.vio.read()
        changed = []
        run_places = {p for p in self.net.places if p.startswith("RUN:")}

        def at(place):
            return place[5:] if place.startswith("PART@") else None

        # unknown objects are re-detected, not remembered: a stale part may be what a station's sensor sees
        for place, tok in list(self.net.find(lambda t: _is_part(t) and t.get("unknown"))):
            self.net.apply("RECONCILE_UNKNOWN_RECHECK", [(place, tok)], [], t_now=self.now(), note=why)
            if not vio.get(at(place) or ""):
                changed.append({"part": tok["part"], "from": place, "to": None, "status": "gone"})
        todo = [(p, t) for p, t in self.net.find(_is_part)
                if p not in run_places and not t.get("unknown") and (t.get("status") != "verified" or p == UNVERIFIED)]
        explained = {at(p) for p, t in self.net.find(_is_part) if at(p) and t.get("status") == "verified"}
        for r in self.runs.values():                     # a station a running skill takes its part from is that part's
            src = self._input_place(r.st, None) or ""
            if src.startswith("PART@"):
                explained.add(src[5:])
        later = []
        claimed = {a for p, t in self.net.find(_is_part) if p.startswith("HELD@") and t.get("status") == "verified"
                   for a in p.split("@")[1]}
        todo.sort(key=lambda pt: 0 if pt[0].startswith("HELD@") else 1)   # the ledger's own holder has first claim
        for place, tok in todo:
            w = tok.get("grasp_width", tok["size"][1])        # where the jaws close on it
            last = place if place.startswith("HELD@") else (tok.get("last_place") or "")
            mine = set(last.split("@")[1]) if last.startswith("HELD@") else set()     # the ledger's last holder(s)
            reach = max(tok["size"]) / 2 + 0.25            # a holder must be AT the part, not just holding something

            def near(a):
                if a in mine:
                    return True                           # the ledger's own holder: the part rode with its tool
                tcp = np.array(s["arms"][a]["tcp"]["world"]["pos"])
                return float(np.linalg.norm(tcp - np.array(tok["pos"]))) <= reach
            def fits(a):                                  # pneumatic jaws give no width: their switch says "a part"
                if s["arms"][a].get("tool") == "pneumatic":
                    return True
                return abs(s["arms"][a]["gripper"]["width"] - w) <= 0.01
            holders = [a for a in ARMS if a not in claimed and near(a) and
                       (self._sucking(s, a) or (self._holding(s, a) and fits(a)))]
            if len(holders) == 2 and any(self._sucking(s, a) for a in holders):
                holders = [a for a in holders if a in mine] or holders[:1]      # one cup holds one part
            hint = at(place) or at(tok.get("last_place") or "")
            if len(holders) == 2:
                dest, upd = (place if place.startswith("HELD@ab") else "HELD@ab"), {"grasp": {"arm": "ab"}}
                claimed |= set(holders)
            elif len(holders) == 1:
                h = holders[0]
                claimed.add(h)
                g = tok.get("grasp") or {}
                tool = "vacuum" if self._sucking(s, h) else "jaws"
                dest, upd = f"HELD@{h}", {"grasp": {"arm": h, "tool": tool,
                                                    "dx": g.get("dx", 0.0) if g.get("arm") == h and tool == "jaws" else 0.0}}
            elif hint and vio.get(hint) and hint not in explained:
                dest, upd = f"PART@{hint}", {"grasp": None}
                explained.add(hint)
            else:
                later.append((place, tok, holders))
                continue
            self._move_token(place, tok, dest, {**upd, "status": "verified"}, why, vio, holders, changed)
        unexplained = [st for st in self.W.stations if vio.get(st) and st not in explained
                       and not any(at(p) == st for p, t in self.net.find(_is_part) if t.get("unknown"))]
        for place, tok, holders in later:
            if len(later) == 1 and len(unexplained) == 1:
                st = unexplained.pop()
                self._move_token(place, tok, f"PART@{st}", {"status": "verified", "grasp": None,
                                                             "pos": self.W.target(st, tok)}, why, vio, holders, changed)
                explained.add(st)
            else:
                self._move_token(place, tok, UNVERIFIED, {"status": "unverified", "candidates": unexplained,
                                                          "last_place": place if place != UNVERIFIED else tok.get("last_place")},
                                 why, vio, holders, changed)
        for st in unexplained:                                   # something is there and the ledger cannot say what
            if st in explained:
                continue
            free = list(self.net.places.get(f"FREE@{st}", []))
            tok = {"kind": "part", "part": f"unknown@{st}", "unknown": True, "status": "unverified", "mass": 0.0,
                   "size": [0, 0, 0], "pos": self.W.target(st, {"size": [0, 0, 0]}), "grasp": None,
                   "evidence": {"source": "presence sensor", "why": why}, "t": round(self.now(), 3)}
            self.net.apply("RECONCILE_UNKNOWN", [(f"FREE@{st}", f) for f in free], [(f"PART@{st}", tok)],
                           t_now=self.now(), note=why)
            self.emit("EVT_UNKNOWN_OBJECT", station=st, why=why)
            changed.append({"part": tok["part"], "from": None, "to": f"PART@{st}", "status": "unverified"})
        for st in self.W.capacity:                               # a station is free iff nothing is on, for, or from it
            occupied = vio.get(st) or bool(self.net.places.get(f"PART@{st}")) \
                or any(p.endswith(f"@{st}") and not p.startswith(("FREE", "PART@")) and v for p, v in self.net.places.items()) \
                or any(any(t.get("kind") == "station" and t.get("station") == st for t in r_t.get("vars", {}).values())
                       for p in run_places for r_t in self.net.places.get(p, [])) \
                or any((self._input_place(r.st, None) or "").endswith(f"@{st}") for r in self.runs.values())
            frees = list(self.net.places.get(f"FREE@{st}", []))
            if occupied and frees:
                self.net.apply("RECONCILE_STATION", [(f"FREE@{st}", t) for t in frees], [], t_now=self.now())
            elif not occupied and not frees:
                self.net.apply("RECONCILE_STATION", [], [(f"FREE@{st}", {"kind": "station", "station": st})],
                               t_now=self.now())
            elif len(frees) > 1:
                self.net.apply("RECONCILE_STATION", [(f"FREE@{st}", t) for t in frees[1:]], [], t_now=self.now())
        self._check_inv(self.net.check_invariants(), f"reconcile ({why})")
        if changed:
            self.emit("EVT_RECONCILED", why=why, changes=changed)
        return changed

    def _move_token(self, place, tok, dest, upd, why, vio, holders, changed):
        new = {**tok, **upd, "evidence": {"source": "reconcile", "why": why, "virtual_presence": vio,
                                          "holders": holders}, "t": round(self.now(), 3)}
        if dest.startswith("PART@") and "pos" not in upd and place != dest:
            new["pos"] = self.W.target(dest[5:], tok)          # it moved: the station's nominal spot
        if self.goal and dest.startswith("PART@") and new.get("status") == "verified":
            new = self.goal.passed(new, dest[5:])
        self.net.add_place(dest)
        self.net.apply("RECONCILE", [(place, tok)], [(dest, new)], t_now=self.now(), note=why)
        changed.append({"part": tok["part"], "from": place, "to": dest, "status": new["status"]})

    def operator_confirm(self, part, place):
        with self.lk:
            hits = [(p, t) for p, t in self.net.find(lambda t: _is_part(t) and t.get("part") == part)
                    if not p.startswith("RUN:")]
            if hits and place.startswith("PART@"):         # whatever unknown object sat there IS this part
                st = place[5:]
                for ut in [t for t in self.net.places.get(place, []) if t.get("unknown")]:
                    self.net.apply("OPERATOR_IDENTIFIED", [(place, ut)], [], t_now=self.now())
            if not hits:
                return {"ok": False, "reason": "NO_SUCH_PART_TOKEN"}
            p, t = hits[0]
            new = {**t, "status": "verified", "evidence": {"source": "operator"}, "t": round(self.now(), 3)}
            consume = [(p, t)]
            if place.startswith("PART@"):
                st = place[5:]
                new["pos"], new["grasp"] = self.W.target(st, t), None
                consume += [(f"FREE@{st}", f) for f in self.net.places.get(f"FREE@{st}", [])]   # atomically occupied
                if self.goal:
                    new = self.goal.passed(new, st)
            self.net.add_place(place)
            bad = self.net.apply("OPERATOR_CONFIRM", consume, [(place, new)], t_now=self.now())
            self._check_inv(bad, "operator")
            self.emit("EVT_OPERATOR_CONFIRMED", part=part, place=place)
            return {"ok": True}

    # ================================================================== suspend / resume
    def suspend(self, reason, detail=None):
        with self.lk:
            changed = self._suspend_locked(reason, detail)
        if changed:
            self._stop_arms(list(ARMS), reason)
            if (self.adapter.io() or {}).get("conveyor"):
                try:                                       # the belt is part of the cell: it stops with it
                    self.adapter.cmd("/api/conveyor", speed=0.0, auto=False)
                    self.emit("EVT_STOP_POLICY", device="conveyor", action="stopped, feeder off", why=reason)
                except Exception:
                    pass
        return {"ok": True, "mode": self.mode}

    def _stop_arms(self, arms, why):
        """Stop policy: an arm carrying a part on its suction cup finishes the move it is in (already checked by the
        shield) instead of braking: a hard brake peels the part off the cup (5-13 N.m on a 2.9 N.m cup, measured).
        Every other arm brakes at once. The simulator's stop has one mode; a controlled stop is the real fix."""
        s = self.adapter.sensors()
        for a in arms:
            if s and self._sucking(s, a):
                self.emit("EVT_STOP_POLICY", arm=a, action="finish current move, then hold", why=why,
                          reason="part on suction: a hard brake would drop it")
                continue
            try:
                self.adapter.cmd(f"/api/arm/{a}/stop")
            except Exception:
                pass

    def _suspend_locked(self, reason, detail):
        first = self.mode == AUTO
        self.mode = SUSPENDED_MODE
        self.suspend_reason = {"reason": reason, "detail": detail, "t": round(self.now(), 3)}
        for _, tok in self.net.find(_is_part):
            if tok.get("status") == "verified":
                tok["status"] = "stale"
        for e in self.pending:
            for a in e["arms"]:
                self.fsm[a].force(F.PAUSED, self.now(), reason)
        self.pending = []
        for a in ARMS:
            if self.fsm[a].state not in (F.PAUSED, F.FAULT):
                self.fsm[a].force(F.PAUSED, self.now(), reason)
        self.emit("EVT_SUSPENDED", reason=reason, detail=_short(detail))
        if first and reason == "INVARIANT_VIOLATED":
            threading.Thread(target=lambda: self._stop_arms(list(ARMS), reason), daemon=True).start()
        return first

    def resume(self):
        with self.lk:
            if self.mode == AUTO:
                return {"ok": True, "mode": AUTO}
            if self.runs:
                return {"ok": False, "reason": "RUNS_STILL_STOPPING", "detail": list(self.runs)}
            if self.recovering:
                return {"ok": False, "reason": "RECOVERY_STILL_STOPPING", "detail": sorted(self.recovering)}
            if self.adapter.age() > STALE_S or self.adapter.io_age() > STALE_S:
                return {"ok": False, "reason": "NO_SENSORS", "detail": {"state_age_s": round(self.adapter.age(), 2),
                                                                       "io_age_s": round(self.adapter.io_age(), 2)}}
            self.mode, self.suspend_reason = AUTO, None
            if self.external_reset:                        # parts went back to the layout: re-seed the hint there
                self.external_reset = False
                for place, tok in list(self.net.find(_is_part)):
                    self.net.apply("EXTERNAL_RESET", [(place, tok)], [], t_now=self.now())
                for place, tok in self.W.nominal():
                    self.net.put(place, {**tok, "status": "stale"})
                for a in ARMS:                             # a sim reset also cleared faults and sent the arms home
                    for tok in list(self.net.places.get(f"FAULT@{a}", [])):
                        self.net.apply("EXTERNAL_RESET", [(f"FAULT@{a}", tok)], [(f"READY@{a}", tok)], t_now=self.now())
                for p, toks in list(self.net.places.items()):
                    if p.startswith("ZONE_") and not p.endswith(":free"):
                        for tok in list(toks):
                            self.net.apply("EXTERNAL_RESET", [(p, tok)],
                                           [(f"ZONE_{tok['zone']}:free", {"kind": "zone", "zone": tok["zone"]})],
                                           t_now=self.now())
            changed = self._reconcile_locked("resume")
            self._tools_from_sensors("resume")
            for a in ARMS:
                if self.net.places.get(f"FAULT@{a}"):
                    self.fsm[a].force(F.FAULT, self.now(), "resume: arm needs recovery")
                elif self.fsm[a].state == F.PAUSED:
                    self.fsm[a].to(F.RECOVERY, self.now(), "resume")
                    self.fsm[a].to(F.IDLE, self.now(), "resume: reconciled")
            self.emit("EVT_RESUMED", reconciled=changed)
            return {"ok": True, "mode": AUTO, "reconciled": changed}

    # ================================================================== tick
    def _tick_loop(self):
        while not self._stop.is_set():
            try:
                self.tick()
            except Exception as e:
                self.emit("EVT_INTERNAL", message=f"tick: {e!r}")
            time.sleep(0.05)

    def tick(self):
        for kind, d in self.adapter.drain_alarms():
            if kind == "bypass":
                if d.get("event") == "reset":
                    self.external_reset = True             # the sim put every part back on the layout
                self.metrics["bypasses"] += 1
                self.emit("EVT_BYPASS", **d)
                self.suspend("BYPASS", d)
            elif kind == "gap":
                self.metrics["event_gaps"] += 1
                self.emit("EVT_EVENT_GAP", **d)
                self.suspend("EVENT_GAP", d)
        age, io_age = self.adapter.age(), self.adapter.io_age()
        if age < 1e9:
            self.metrics["sensor_age_max_s"] = round(max(self.metrics.get("sensor_age_max_s", 0.0), age, io_age), 3)
        if self.mode == AUTO and (age > STALE_S or io_age > STALE_S):
            self.suspend("SENSORS_STALE", {"state_age_s": round(age, 2), "io_age_s": round(io_age, 2),
                                           "hint": "the link to the cell is down or slow: nothing is vouched for"})
            return
        self.vio.sample()
        with self.lk:
            if self.recipe.on_tick and self.mode == AUTO:
                self.recipe.on_tick(self)
            self._tick_pending()
            self._judge_pending()
            self._zone_watch()
            self._consistency_watch()
            self._audit()
            self._persist()

    def _consistency_watch(self):
        """Continuous sensor-vs-ledger check, so the ledger follows the cell between tasks too (Flaw 3 in the
        architecture document). For every station and idle gripper not involved in a running skill:
          sensor ON, ledger empty      -> something appeared: an UNKNOWN token blocks the station
          sensor OFF, ledger has a part -> it vanished: the token goes stale and is reconciled (maybe unverified)
          ledger HELD, gripper empty    -> dropped while idle: same
        A disagreement must last 1 s (sensor delay and flicker) before the ledger changes."""
        if self.mode != AUTO or any(f.state == F.RECOVERY for f in self.fsm.values()):
            self._disagree = {}                     # a recovery re-verifies everything when it ends
            return
        if not hasattr(self, "_disagree"):
            self._disagree = {}
        s = self.adapter.sensors()
        if s is None:
            return
        vio = self.vio.read()
        busy_st, busy_arms = set(), set()
        for r in self.runs.values():
            busy_arms |= set(r.arms)
            if r.st.station:
                busy_st.add(r.st.station)
            src = self._input_place(r.st, None) or ""
            if "@" in src:
                busy_st.add(src.split("@")[-1])
        busy_arms |= {a for e in self.pending for a in e["arms"]}
        now, found = time.monotonic(), {}
        for st in self.W.stations:
            if st in busy_st:
                continue
            ledger = bool(self.net.places.get(f"PART@{st}")) or any(
                p.endswith(f"@{st}") and p.startswith("HELD") and v for p, v in self.net.places.items())
            held_there = any(p.startswith("HELD") and p.endswith(f"@{st}") and v for p, v in self.net.places.items())
            if bool(vio.get(st)) != ledger and not held_there:
                found[("station", st)] = {"station": st, "sensor": bool(vio.get(st)), "ledger": ledger}
        for a in ARMS:
            if a in busy_arms or self.fsm[a].state not in (F.IDLE,):
                continue
            held = [t for p, t in self.net.find(_is_part) if p.startswith("HELD@") and a in p.split("@")[1]]
            if held and not self._holding(s, a):
                found[("arm", a)] = {"arm": a, "ledger": "holding " + held[0]["part"], "sensor": "empty gripper"}
        for k in list(self._disagree):
            if k not in found:
                self._disagree.pop(k)
        tooling = (self.adapter.io() or {}).get("tooling") or {}
        if "fitted" in tooling:
            for a in ARMS:
                if a in busy_arms:
                    continue
                led = [t["tool"] for t in self.net.places.get(f"TOOL@{a}", [])]
                if led != ([tooling["fitted"][a]] if tooling["fitted"].get(a) else []):
                    found[("tool", a)] = {"arm": a, "ledger": led, "sensor": tooling["fitted"].get(a)}
        acted = False
        for k, d in found.items():
            t0 = self._disagree.setdefault(k, now)
            if now - t0 < 1.0:
                continue
            self._disagree.pop(k)
            self.emit("EVT_SENSOR_DISAGREES", **d)
            if k[0] == "tool":
                self._tools_from_sensors("tool sensor disagreed with the ledger")
                continue
            if k[0] == "station":
                for tok in list(self.net.places.get(f"PART@{k[1]}", [])):
                    tok["status"] = "stale"
            else:
                for p, tok in self.net.find(_is_part):
                    if p.startswith("HELD@") and k[1] in p.split("@")[1]:
                        tok["status"] = "stale"
            acted = True
        if acted:
            self._reconcile_locked("sensor disagreed with the ledger")

    def _zone_watch(self):
        """EVT_ZONE_EXITED outside a skill: a lock whose arm(s) run nothing, hold nothing, and are physically outside
        the zone (nominal kinematics from the encoders) is released. A lock kept by a holding arm stays."""
        if self.mode != AUTO:
            return
        s = self.adapter.sensors()
        if s is None:
            return
        for p, toks in list(self.net.places.items()):
            if not p.startswith("ZONE_") or p.endswith(":free"):
                continue
            for tok in list(toks):
                owners = set(tok.get("by", ""))
                if any(owners & set(r.arms) for r in self.runs.values()):
                    continue
                holding = {a for a in owners if self._holding(s, a)}
                if holding and holding != owners and len(owners) > 1:
                    # a two-arm lock whose other arm let go (a failed carry): the lock narrows to the arm still holding
                    by = "".join(sorted(holding))
                    bad = self.net.apply("ZONE_NARROWED", [(p, tok)], [(f"ZONE_{tok['zone']}:{by}",
                                                                         {"kind": "zone", "zone": tok["zone"], "by": by})],
                                         t_now=self.now())
                    self.emit("EVT_ZONE_NARROWED", zone=tok["zone"], was=tok.get("by"), now=by)
                    self._check_inv(bad, "zone_watch")
                    continue
                if holding:
                    continue
                if any(self.fsm[a].state not in (F.IDLE,) for a in owners):
                    continue
                box = self.zones[tok["zone"]]
                inside = any(kin.in_box(pt, box) for a in owners for pt in kin.points(a, s["arms"][a]["joints"]))
                if inside:
                    continue
                bad = self.net.apply("ZONE_EXITED", [(p, tok)],
                                     [(f"ZONE_{tok['zone']}:free", {"kind": "zone", "zone": tok["zone"]})], t_now=self.now())
                self.emit("EVT_ZONE_EXITED", arm=tok.get("by"), zone=tok["zone"], why="watcher")
                self._check_inv(bad, "zone_watch")

    def _tick_pending(self):
        keep = []
        for e in self.pending:
            started = None
            for st in e["cands"]:
                ok, b = self.net.enabled(st.name, e["params"])
                if ok:
                    for a in e["arms"]:
                        self.fsm[a].to(F.IDLE, self.now(), "permit granted")
                    started = self._start(st, b, e["arms"], e["params"], e["prop"])
                    if not started["ok"]:
                        self.metrics["rejected"][started["reason"]] += 1
                    self.proposals.append({"t": round(self.now(), 3), "proposal": e["prop"], "from_wait": e["id"],
                                           **started})
                    break
            if started is not None:
                continue
            if time.monotonic() > e["deadline"]:
                for a in e["arms"]:
                    self.fsm[a].to(F.IDLE, self.now(), "PERMIT_TIMEOUT")
                    self.fsm[a].skill = None
                self.metrics["rejected"]["PERMIT_TIMEOUT"] += 1
                self.proposals.append({"t": round(self.now(), 3), "proposal": e["prop"], "from_wait": e["id"],
                                       "ok": False, "reason": "PERMIT_TIMEOUT"})
                self.emit("EVT_PERMIT_TIMEOUT", arms=e["arms"], wait=e["id"])
                continue
            keep.append(e)
        self.pending = keep

    def _audit(self):
        truth = self.adapter.truth()
        if truth is None:
            return
        now = time.monotonic()
        cur = {}
        for place, tok in self.net.find(_is_part):
            if place.startswith("RUN:") or tok.get("status") != "verified" or place == UNVERIFIED:
                continue
            tp = truth["parts"].get(tok["part"])
            if tp is None:
                continue
            held = set(tp.get("held_by") or [])
            resting = tp.get("resting_on")
            if place.startswith("HELD@"):
                want = set(place.split("@")[1])
                ok = held == want                          # carried, or clamped while resting: both are "in hand"
                truth_says = f"held by {sorted(held)}" if held else f"on {tp.get('resting_on')}"
            elif place.startswith("PART@"):
                if place[5:] not in self.W.stations:
                    continue
                ok = self.W.truth_at(tp, place[5:])           # lying there, even if loose jaws still touch it
                truth_says = f"held by {sorted(held)}" if held else f"on {tp.get('resting_on')}"
            else:
                continue
            if ok:
                self._desync_since.pop(tok["part"], None)
                continue
            since = self._desync_since.setdefault(tok["part"], {"t": now, "counted": False})
            dur = now - since["t"]
            if dur > 0.5 and not since["counted"]:
                since["counted"] = True
                self.audit["desync_events"] += 1
                silent = self.mode == AUTO and all(self.fsm[a].state not in (F.FAULT, F.PAUSED) for a in ARMS)
                if silent:
                    self.audit["silent_desyncs"] += 1
                self.emit("AUDIT_DESYNC", part=tok["part"], ledger=place, truth=truth_says, silent=silent)
            if dur > 0.5:
                self.audit["desync_seconds"] += 0.05
            cur[tok["part"]] = {"ledger": place, "truth": truth_says, "for_s": round(dur, 2)}
        for part in list(self._desync_since):
            if part not in cur:
                self._desync_since.pop(part, None)
        self.audit["current"] = cur

    # ================================================================== view
    def reset_cell(self, recipe=None, seed=None, ideal=None, job=None, keep_goal=False):
        """Reset the simulated cell and load a net. The job is cleared unless `job` names a new one (or keep_goal)."""
        with self.lk:
            if self.runs:
                return {"ok": False, "reason": "RUNS_ACTIVE", "detail": list(self.runs)}
            if not keep_goal:
                self.goal = self.planner = self._goal_spec = None
        body = {}
        if seed is not None:
            body["seed"] = seed
        if ideal is not None:
            body["ideal"] = ideal
        self.adapter.cmd("/api/reset", **body)
        time.sleep(0.3)
        self.load(recipe or self.recipe.name, world=None, why="commanded reset")
        if job:
            r = self.set_goal(job=job)
            if not r["ok"]:
                return r
        return {"ok": True, "recipe": self.recipe.name, "goal": self.goal.name if self.goal else None}

    def view(self):
        with self.lk:
            net = self.net
            trans = []
            for st in self.recipe.skills:
                running = [t["run_id"] for t in net.places.get(f"RUN:{st.name}", [])]
                b, missing = net.bind(st.name, {})
                trans.append({"name": st.name, "skill": st.skill, "arms": st.arms, "station": st.station,
                              "status": "running" if running else ("enabled" if b else "blocked"),
                              "missing": missing or [], "runs": running,
                              "inputs": [a.place for a in st.inputs], "grants": [o.place for o in st.grants],
                              "ok_in": [a.place for a in st.ok_in], "ok_out": [o.place for o in st.ok_out]})
            dm = list(self.metrics["decision_ms"])
            lat = list(self.adapter.latency_ms)
            s = self.adapter.sensors()
            return {
                "t": round(self.now(), 3), "mode": self.mode, "suspend_reason": self.suspend_reason,
                "recipe": {"name": self.recipe.name, "title": self.recipe.title, "notes": self.recipe.notes,
                           "layout": self.recipe.layout, "zones": self.zones, "stations": self.recipe.stations,
                           "parks": self.parks, "generated": bool(self.recipe.cell)},
                "places": {p: [_slim(t) for t in v] for p, v in net.places.items()},
                "world": [{"place": p, "part": t["part"], "status": t.get("status"), "unknown": bool(t.get("unknown"))}
                          for p, t in net.find(_is_part)],
                "tools": [{"place": p, "id": t["id"], "tool": t["tool"], "slot": t.get("slot")}
                          for p, t in net.find(lambda t: t.get("kind") == "tool")],
                "transitions": trans,
                "fsm": {a: f.view() for a, f in self.fsm.items()},
                "runs": [{"id": r.id, "transition": r.st.name, "arms": r.arms, "phase": r.phase,
                          "age_s": round(time.monotonic() - r.started, 2)} for r in self.runs.values()],
                "pending": [{"wait": e["id"], "arms": e["arms"], "skill": e["prop"].get("skill"),
                             "left_s": round(e["deadline"] - time.monotonic(), 1)} for e in self.pending],
                "proposals": list(self.proposals)[-25:],
                "events": list(self.events)[-60:],
                "trace": list(net.trace)[-30:],
                "vio": {"virtual": self.vio.virtual, "read": self.vio.read(), "delay_s": self.vio.delay_s,
                        "dropout": self.vio.dropout, "forced": self.vio.forced,
                        "sim_io": (self.adapter.io() or {}).get("injected")},
                "sensors": None if s is None else {a: {"status": v["status"], "width_mm": round(v["gripper"]["width"] * 1000, 1),
                                                         "squeeze_n": v["gripper"]["squeeze_n"], "load_kg": v["load_kg"],
                                                         "soft": v.get("soft_float"), "tcp": v["tcp"]["world"]["pos"],
                                                         "vacuum": v.get("vacuum"), "tool": v.get("tool"),
                                                         "ri": ((v.get("signals") or {}).get("RI"))}
                                                     for a, v in s["arms"].items()},
                "metrics": {"accepted": self.metrics["accepted"], "rejected": dict(self.metrics["rejected"]),
                            "runs_ok": self.metrics["runs_ok"], "runs_failed": dict(self.metrics["runs_failed"]),
                            "bypasses": self.metrics["bypasses"], "event_gaps": self.metrics["event_gaps"],
                            "invariant_violations": self.metrics["invariant_violations"],
                            "recoveries": self.metrics["recoveries"],
                            "sensor_age_max_s": self.metrics.get("sensor_age_max_s"),
                            "decision_ms_p50": round(statistics.median(dm), 3) if dm else None,
                            "decision_ms_p99": round(sorted(dm)[int(0.99 * (len(dm) - 1))], 3) if dm else None,
                            "sim_http_ms_p50": round(statistics.median(lat), 2) if lat else None,
                            "fsm_illegal": sum(f.illegal for f in self.fsm.values())},
                "audit": {k: (round(v, 2) if isinstance(v, float) else v) for k, v in self.audit.items()},
                "invariants": [n for n, _ in net.invariants],
                "goal": self.goal.status(net) if self.goal else None,
                "jobs": {k: v.get("title", "") for k, v in G.JOBS.get(self.W.scene, {}).items()},
                "scene": self.W.scene,
                "conveyor": (self.adapter.io() or {}).get("conveyor"),
                "dispense": (self.adapter.io() or {}).get("dispense"),
                "s3": __import__("supervisor.recipes.s3", fromlist=["stats"]).stats(self) if self.W.scene == "s3_sort" else None,
            }


def _slim(t):
    t = dict(t)
    if t.get("kind") == "run":
        t["vars"] = {k: {kk: vv for kk, vv in v.items() if kk in ("kind", "arm", "part", "zone", "station")}
                     for k, v in t["vars"].items() if isinstance(v, dict)}
    return t


def _short(d, n=400):
    s = repr(d)
    return d if len(s) <= n else s[:n] + "…"
