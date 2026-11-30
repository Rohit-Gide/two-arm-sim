"""The supervisor as a service: http://127.0.0.1:8800/ (live page), /sup/... (API), /overlay.js (3D overlay for the
simulator's viewer). The simulator must already be running (./run.sh).

    python -m supervisor.server [--sim http://127.0.0.1:8700] [--port 8800] [--recipe s2_handover]
"""
from __future__ import annotations

import argparse
import collections
import json
import threading
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qsl, urlparse

from . import analysis, demos
from .cell import cellnet, goals, registry
from .core import Supervisor
from .recipes import REGISTRY

WEB = Path(__file__).resolve().parent / "web"
TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8", ".css": "text/css"}

ENDPOINTS = [
    ("GET", "/sup/state", "everything: mode, marking, transitions, FSMs, runs, proposals, events, trace, audit, metrics"),
    ("GET", "/sup/analysis?recipe=", "offline reachability check of a recipe (invariants, traps)"),
    ("GET", "/sup/recipes", "recipe names"),
    ("GET", "/sup/goal", "the job: its goal, every part's progress, and the jobs of this scene"),
    ("POST", "/sup/goal", "{job} | {goal: {parts: {p: {to, via?, process?}}, order?, rules?}} | {clear: true}"),
    ("GET", "/sup/plan", "the planner's shortest sequence of skills from the ledger to the goal"),
    ("GET", "/sup/cell", "the world analysis behind the generated cell net: reach, shared stations, zones, parks"),
    ("GET", "/sup/skills", "the skills registered on this scene's cell net, and the net version"),
    ("POST", "/sup/skills", "{spec} register a skill (checked, every job re-proved, then the net reloads) | {remove: name}"),
    ("POST", "/sup/propose", "{arm|arms, skill, station?, part?, params?, wait_s?, source?} -> accepted run or rejection"),
    ("POST", "/sup/recover", "{arm|arms} reset fault, safe retreat, release zones, reconcile"),
    ("POST", "/sup/suspend", "{reason?}"),
    ("POST", "/sup/resume", "reconcile every stale token from sensors, then AUTO"),
    ("POST", "/sup/operator/confirm", "{part, place} an operator vouches for where a part is"),
    ("POST", "/sup/conveyor", "{speed?, auto? {period_s, count} | false, feed_one?} the belt (scene s3_sort)"),
    ("POST", "/sup/load", "{recipe} switch workflow over the cell AS IT IS (world carried over, re-verified)"),
    ("POST", "/sup/reset", "{recipe?, seed?, ideal?} reset the cell (through the supervisor) and load a recipe"),
    ("POST", "/sup/inject", "{kind: event_gap|vio_stuck|vio_clear|vio_dropout|bypass_move, ...} fault injection"),
    ("POST", "/sup/demo", "{name} run a demonstration scenario (the scripted stand-in for the Physical AI)"),
    ("GET", "/sup/demo", "the running scenario and its log"),
]

DEMO = {"running": None, "log": collections.deque(maxlen=200), "last": None}


def run_demo(port, name):
    def log(line):
        DEMO["log"].append(line)
    DEMO["running"], DEMO["last"] = name, None
    DEMO["log"].clear()
    log(f"=== {name}: {(demos.SCENARIOS[name].__doc__ or '').strip().splitlines()[0] if demos.SCENARIOS[name].__doc__ else ''}")
    try:
        demos.SCENARIOS[name](demos.Driver(f"http://127.0.0.1:{port}", log=log))
        DEMO["last"] = "done"
    except Exception as e:
        log(f"!! crashed: {e!r}")
        DEMO["last"] = "crashed"
    finally:
        log(f"=== {name} finished")
        DEMO["running"] = None


LOCAL = {"127.0.0.1", "localhost", "::1", "[::1]"}


def _hostname(v):
    """The host part of a Host header or an Origin URL ('127.0.0.1:8800', 'http://localhost:8700')."""
    if not v:
        return None
    if "://" in v:
        v = urlparse(v).hostname
    elif v.startswith("["):                                  # IPv6: [::1] or [::1]:8800, and nothing else after it
        host, end, port = v[1:].partition("]")
        v = host if end and (not port or (port[0] == ":" and port[1:].isdecimal())) else None
    elif v.count(":") == 1:
        v = v.rsplit(":", 1)[0]
    return (v or "").strip("[]").lower() or None


def make_handler(sup: Supervisor, sim_url: str, hosts=frozenset(LOCAL)):
    """Only this machine's pages may command the cell: a request whose Host is not one of `hosts` (DNS rebinding)
    or whose Origin is another site is refused, a POST body must be JSON (so a page cannot send a 'simple'
    cross-site form), and CORS is granted only to local origins (the simulator's viewer overlay). This is not
    authentication: on a real cell the drivers accept commands only from the supervisor's host."""
    hosts = {h.strip("[]").lower() for h in hosts}

    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def _origin_ok(self):
            o = self.headers.get("Origin")
            return o is None or _hostname(o) in hosts

        def _refused(self, write):
            if _hostname(self.headers.get("Host")) not in hosts:
                return self._json(403, {"ok": False, "error": "host_not_allowed"}) or True
            if not self._origin_ok():
                return self._json(403, {"ok": False, "error": "origin_not_allowed"}) or True
            if write and int(self.headers.get("Content-Length") or 0) and \
                    (self.headers.get("Content-Type") or "").split(";")[0].strip().lower() != "application/json":
                return self._json(415, {"ok": False, "error": "content_type", "message": "send application/json"}) or True
            return False

        def _send(self, status, data: bytes, ctype):
            self.send_response(status)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            if self.headers.get("Origin") and self._origin_ok():
                self.send_header("Access-Control-Allow-Origin", self.headers["Origin"])
                self.send_header("Vary", "Origin")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def _json(self, status, obj):
            self._send(status, json.dumps(obj, default=str).encode(), "application/json")

        def do_OPTIONS(self):
            self.send_response(204 if self._origin_ok() else 403)
            if self.headers.get("Origin") and self._origin_ok():
                self.send_header("Access-Control-Allow-Origin", self.headers["Origin"])
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.send_header("Content-Length", "0")
            self.end_headers()

        def do_GET(self):
            if self._refused(False):
                return
            u = urlparse(self.path)
            q = dict(parse_qsl(u.query))
            if u.path == "/sup":
                return self._json(200, {"endpoints": [{"method": m, "path": p, "what": w} for m, p, w in ENDPOINTS]})
            if u.path == "/sup/state":
                return self._json(200, sup.view())
            if u.path == "/sup/demo":
                return self._json(200, {"running": DEMO["running"], "last": DEMO["last"], "log": list(DEMO["log"]),
                                        "scenarios": {k: (v.__doc__ or "").strip() for k, v in demos.SCENARIOS.items()}})
            if u.path == "/sup/recipes":
                return self._json(200, {"recipes": list(REGISTRY), "loaded": sup.recipe.name, "scene": sup.W.scene,
                                        "scene_of": {n: n.split(":", 1)[1] if n.startswith("cell:") else REGISTRY[n]().scene
                                                     for n in REGISTRY}})
            if u.path == "/sup/analysis":
                name = q.get("recipe", sup.recipe.name)
                if name not in REGISTRY:
                    return self._json(404, {"ok": False, "error": "no_such_recipe"})
                if name.startswith("cell:"):                 # a generated net is proved per job (its goal)
                    job = q.get("job") or (sup.goal.name if sup.goal and sup.goal.name in analysis.jobs_of(name) else None)
                    return self._json(200, analysis.check_cell(name.split(":", 1)[1], job))
                return self._json(200, analysis.check(REGISTRY[name]()))
            if u.path == "/sup/goal":
                with sup.lk:
                    return self._json(200, {"goal": sup.goal.status(sup.net) if sup.goal else None,
                                            "jobs": goals.JOBS.get(sup.W.scene, {})})
            if u.path == "/sup/plan":
                r = sup.plan()
                return self._json(200 if r["ok"] else 409, r)
            if u.path == "/sup/skills":
                sc = sup.W.scene
                return self._json(200, {"scene": sc, "version": registry.version(sc), "registered": registry.registered(sc),
                                        "net": sup.recipe.name})
            if u.path == "/sup/cell":
                return self._json(200, cellnet.model(sup.W.scene).report() | {"compare": cellnet.compare(sup.W.scene)})
            name = "index.html" if u.path in ("/", "") else u.path.lstrip("/")
            f = (WEB / name).resolve()
            if WEB.resolve() in f.parents and f.is_file():
                return self._send(200, f.read_bytes(), TYPES.get(f.suffix, "application/octet-stream"))
            self._json(404, {"ok": False, "error": "not_found", "path": u.path})

        def do_POST(self):
            if self._refused(True):
                return
            u = urlparse(self.path)
            n = int(self.headers.get("Content-Length") or 0)
            try:
                b = json.loads(self.rfile.read(n) or b"{}") if n else {}
                if not isinstance(b, dict):
                    raise ValueError("body must be a JSON object")
            except ValueError as e:
                return self._json(400, {"ok": False, "error": "bad_json", "message": str(e)})
            p = u.path
            try:
                if p == "/sup/propose":
                    r = sup.propose(b)
                    return self._json(200 if r["ok"] else 409, r)
                if p == "/sup/recover":
                    r = sup.recover(b.get("arms") or [b.get("arm")])
                    return self._json(200 if r["ok"] else 409, r)
                if p == "/sup/suspend":
                    return self._json(200, sup.suspend("OPERATOR", b.get("reason")))
                if p == "/sup/resume":
                    r = sup.resume()
                    return self._json(200 if r["ok"] else 409, r)
                if p == "/sup/operator/confirm":
                    r = sup.operator_confirm(b["part"], b["place"])
                    return self._json(200 if r["ok"] else 409, r)
                if p == "/sup/conveyor":                  # the belt and its feeder belong to the cell: through here
                    body = {k: b[k] for k in ("speed", "auto", "feed_one") if k in b}
                    return self._json(200, sup.belt_command(body))
                if p == "/sup/skills":
                    return self._json(*register_skill(sup, b))
                if p == "/sup/load":
                    r = sup.switch_recipe(b["recipe"])
                    return self._json(200 if r["ok"] else 409, r)
                if p == "/sup/reset":
                    r = sup.reset_cell(b.get("recipe"), b.get("seed"), b.get("ideal"), job=b.get("job"),
                                       keep_goal=bool(b.get("keep_goal")))
                    return self._json(200 if r["ok"] else 409, r)
                if p == "/sup/goal":
                    r = sup.clear_goal() if b.get("clear") else sup.set_goal(b.get("goal"), b.get("job"))
                    return self._json(200 if r["ok"] else 409, r)
                if p == "/sup/demo":
                    name = b.get("name")
                    if name not in demos.SCENARIOS:
                        return self._json(404, {"ok": False, "error": "no_such_scenario", "have": list(demos.SCENARIOS)})
                    if DEMO["running"]:
                        return self._json(409, {"ok": False, "error": "demo_running", "running": DEMO["running"]})
                    threading.Thread(target=run_demo, args=(self.server.server_address[1], name), daemon=True).start()
                    return self._json(200, {"ok": True, "started": name})
                if p == "/sup/inject":
                    return self._json(200, inject(sup, sim_url, b))
            except KeyError as e:
                return self._json(400, {"ok": False, "error": "bad_request", "message": f"missing {e}"})
            self._json(404, {"ok": False, "error": "not_found", "path": p})
    return H


def inject(sup: Supervisor, sim_url: str, b: dict):
    """Fault injection (milestone 5). Each one is something that really happens in a cell."""
    k = b.get("kind")
    if k == "event_gap":                     # a lost batch of controller events (network drop, ring overrun)
        sup.adapter.inject_event_gap(int(b.get("k", 3)))
        return {"ok": True, "injected": k}
    if k == "vio_stuck":                     # a presence sensor stuck on/off: in the simulator when it has sensors
        if sup.adapter.io() is not None:
            fixtures = [f for f in sup.adapter.io()["presence"] if f.startswith(b["station"])]
            for f in fixtures:
                sup.adapter.cmd("/api/inject", kind="presence_stuck", sensor=f, value=bool(b.get("value", False)))
            return {"ok": True, "injected": k, "sim_sensors": fixtures}
        sup.vio.forced[b["station"]] = bool(b.get("value", False))
        return {"ok": True, "injected": k, "forced": sup.vio.forced}
    if k == "vio_clear":
        sup.vio.forced.clear()
        sup.vio.dropout = 0.0
        if sup.adapter.io() is not None:
            sup.adapter.cmd("/api/inject", kind="clear")
        return {"ok": True, "cleared": True}
    if k == "dispense_pressure_drop":        # the sealant supply drops (in the physics)
        sup.adapter.cmd("/api/inject", kind="dispense_pressure_drop", arm=b.get("arm", "b"), to_bar=float(b.get("to_bar", 1.0)))
        return {"ok": True, "injected": k}
    if k == "vacuum_leak":                   # the cup's seal or hose leaks (in the physics)
        sup.adapter.cmd("/api/inject", kind="vacuum_leak", arm=b.get("arm", "a"), fraction=float(b.get("fraction", 0.85)))
        return {"ok": True, "injected": k}
    if k == "vio_dropout":                   # a flickering sensor
        sup.vio.dropout = float(b.get("p", 0.5))
        return {"ok": True, "injected": k, "dropout": sup.vio.dropout}
    if k == "bypass_move":                   # someone drives an arm without asking the supervisor
        arm = b.get("arm", "b")
        q = b.get("joints_deg", [25, 10, -10, 0, -80, 0])
        if arm not in ("a", "b") or not (isinstance(q, list) and len(q) == 6 and
                                         all(isinstance(x, (int, float)) and abs(x) <= 360 for x in q)):
            return {"ok": False, "error": "bad_bypass", "hint": "arm a|b, joints_deg: 6 numbers in degrees"}
        body = json.dumps({"joints_deg": q, "speed": 0.3}).encode()
        req = urllib.request.Request(f"{sim_url}/api/arm/{arm}/move_joint", data=body, method="POST",
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=10) as r:
                return {"ok": True, "injected": k, "sim": json.loads(r.read())}
        except Exception as e:
            return {"ok": True, "injected": k, "sim_error": str(e)}
    return {"ok": False, "error": "unknown_kind", "kinds": ["event_gap", "vio_stuck", "vio_clear", "vio_dropout",
                                                            "bypass_move", "vacuum_leak"]}


def register_skill(sup, b):
    """Register (or remove) a skill on the scene's cell net: checks and proofs run here, outside the supervisor's
    lock; on success the cell net is reloaded over the cell as it is (refused while skills run: retry when idle)."""
    sc = sup.W.scene
    try:
        if b.get("remove"):
            rep = registry.remove(sc, b["remove"])
        else:
            rep = registry.register(sc, b["spec"])            # every job of the scene is re-proved
    except registry.RegistrationError as e:
        return 422, {"ok": False, "reason": e.reason, "detail": e.detail}
    if sup.recipe.name == f"cell:{sc}":
        rep["activated"] = sup.switch_recipe(f"cell:{sc}")
    else:
        rep["activated"] = {"ok": False, "reason": "NOT_ON_CELL_NET", "hint": "load recipe cell to use it"}
    return 200, rep


def main():
    ap = argparse.ArgumentParser(description="Supervisor (shield + Petri net + FSMs) for two-arm-sim")
    ap.add_argument("--sim", default="http://127.0.0.1:8700")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8800)
    ap.add_argument("--recipe", default=None, help="default: the one for the simulator's scene")
    ap.add_argument("--stale-s", type=float, default=None, help="suspend when sensor data is older than this (default 3 s, the simulator's; a real cell: from metrics.sensor_age_max_s)")
    a = ap.parse_args()
    if a.stale_s:
        from . import core
        core.STALE_S = a.stale_s
    sup = Supervisor(a.sim, a.recipe)
    httpd = ThreadingHTTPServer((a.host, a.port), make_handler(sup, a.sim.rstrip("/"), LOCAL | {a.host}))
    httpd.daemon_threads = True
    print(f"supervisor   live page http://127.0.0.1:{a.port}/   API /sup   sim {a.sim}   recipe {a.recipe}", flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
