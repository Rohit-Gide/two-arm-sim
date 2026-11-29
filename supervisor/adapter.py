"""Layer 3a: the simulator adapter. The only code that talks to two-arm-sim, and only through its standard /api.

It keeps two views apart (CONTRACT.md §1):
  sensors()  what a real controller interface would give: joints, gripper stroke and force, wrist, faults ...
  truth()    the simulator's ground truth: for the virtual I/O and the auditor only, never for a guard.

It also watches the event log for commands the supervisor did not send (bypass) and for missing events (gap).
"""
from __future__ import annotations

import collections
import json
import random
import threading
import time
import urllib.error
import urllib.request

SENSOR_ARM_KEYS = ("status", "fault", "warnings", "joints", "joints_deg", "joints_cmd", "tcp", "tcp_speed",
                   "load_kg", "payload_kg", "payload_declared_kg", "soft_float", "queued_moves", "queued_s", "last_done_id",
                   "motor_load", "following_error_deg")
CONTROLLER_EVENTS = {"move_start", "move_done", "gripper", "payload", "soft_float", "stop", "fault", "fault_reset",
                     "reset", "vacuum", "inject", "conveyor", "dispense", "tool"}
#: events that a command of ours is expected to cause, per (arm, event)
COUNTED = {"gripper", "payload", "soft_float", "stop", "fault_reset", "reset", "vacuum", "inject", "conveyor", "dispense", "tool"}


class SimRefused(Exception):
    def __init__(self, status, body):
        super().__init__(f"{status} {body.get('error')}: {body.get('message')}")
        self.status, self.body = status, body


class SimAdapter:
    def __init__(self, url="http://127.0.0.1:8700", state_hz=30.0, events_hz=10.0):
        self.url = url.rstrip("/")
        self.state_dt, self.events_dt = 1.0 / state_hz, 1.0 / events_hz
        self.lock = threading.Lock()
        self._state = None
        self._state_t = 0.0
        self._io = None                   # GET /api/io: presence sensors, suction cup and vacuum (sim extension)
        self._io_t, self.had_io = 0.0, False   # when the I/O image last arrived; whether this cell has one at all
        self.since = 0                    # last event number processed
        self._skip_next = 0               # fault injection: pretend the next k events were lost
        self.events = collections.deque(maxlen=300)      # controller-side events, for the page
        self.issued_moves = {"a": set(), "b": set()}
        self.expected = collections.Counter()            # (arm, event) -> commands sent, not yet seen
        self.inflight = 0
        self._suspect = []                               # unknown events seen while a command was in flight
        self.alarms = collections.deque(maxlen=100)      # ("bypass"|"gap", detail) for the supervisor to drain
        self.latency_ms = collections.deque(maxlen=200)
        self._stop = threading.Event()
        self._threads = []

    # ------------------------------------------------------------------ HTTP
    def _req(self, method, path, body=None, timeout=30):
        data = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(self.url + path, data=data, method=method,
                                     headers={"Content-Type": "application/json"} if data else {})
        t0 = time.perf_counter()
        try:
            with urllib.request.urlopen(req, timeout=timeout) as r:
                out = json.loads(r.read())
        except urllib.error.HTTPError as e:
            raise SimRefused(e.code, json.loads(e.read() or b"{}")) from None
        finally:
            self.latency_ms.append((time.perf_counter() - t0) * 1000)
        return out

    def get(self, path):
        return self._req("GET", path)

    def scene(self):
        return self.get("/api/scene")

    # ------------------------------------------------------------------ commands (all of ours go through here)
    def cmd(self, path, **body):
        """POST a command; remember what it will cause so the event watcher can tell ours from a bypass."""
        parts = path.strip("/").split("/")
        arm = parts[2] if len(parts) > 3 and parts[1] == "arm" else None
        verb = parts[-1]
        # outputs written as signals cause the events of the actions they drive
        port_event = {"RO[1]": "gripper", "RO[2]": "gripper", "RO[3]": "vacuum", "RO[5]": "vacuum", "RO[6]": "dispense"}
        caused = [port_event[p] for p in (body.get("set") or {}) if p in port_event] if verb == "io" and arm else []
        with self.lock:
            self.inflight += 1
            for ev in caused:
                self.expected[(arm, ev)] += 1
            if verb in ("gripper", "payload", "soft_float", "stop", "vacuum", "dispense", "tool") and arm:
                self.expected[(arm, verb)] += 1
            elif verb in ("inject", "conveyor"):
                self.expected[(None, verb)] += 1
            elif verb == "stop" and parts[1] == "stop":
                for p in "ab":
                    self.expected[(p, "stop")] += 1
            elif verb == "reset":
                self.expected[(None, "reset")] += 1
            elif verb == "reset_fault" and arm:
                self.expected[(arm, "fault_reset")] += 1
        try:
            out = self._req("POST", path, body)
        except SimRefused:
            with self.lock:                                     # refused: nothing happened, nothing to expect
                for ev in caused:
                    self.expected[(arm, ev)] -= 1
                if verb in ("gripper", "payload", "soft_float", "vacuum", "dispense", "tool") and arm:
                    self.expected[(arm, verb)] -= 1
                elif verb in ("inject", "conveyor"):
                    self.expected[(None, verb)] -= 1
                elif verb == "reset_fault" and arm:
                    self.expected[(arm, "fault_reset")] -= 1
            raise
        finally:
            with self.lock:
                self.inflight -= 1
        with self.lock:
            if "id" in out and arm:
                self.issued_moves[arm].add(out["id"])
            for p, m in (out.get("moves") or {}).items():
                self.issued_moves[p].add(m["id"])
            if verb == "reset":
                self.issued_moves = {"a": set(), "b": set()}
                self.since = 0
        return out

    # ------------------------------------------------------------------ polling
    def start(self):
        """Start watching from NOW: events that happened before the supervisor existed are history, not bypasses."""
        try:
            self.since = self.get("/api/events?since=0")["last_event"]
        except Exception:
            self.since = 0
        self._stop.clear()
        for fn in (self._poll_state, self._poll_events):
            th = threading.Thread(target=fn, daemon=True)
            th.start()
            self._threads.append(th)

    def stop(self):
        self._stop.set()

    def _poll_state(self):
        while not self._stop.is_set():
            try:
                st = self.get("/api/state")
                try:
                    io = self.get("/api/io")
                except Exception:
                    io = None                   # a simulator without the extension: virtual presence only
                with self.lock:
                    now = time.monotonic()
                    self._state, self._state_t = st, now
                    if io is not None:            # a failed /api/io keeps the last image; its age says how old it is
                        self._io, self._io_t, self.had_io = io, now, True
                    elif not self.had_io:
                        self._io = None
            except Exception:
                pass
            time.sleep(self.state_dt)

    def _poll_events(self):
        while not self._stop.is_set():
            try:
                self.poll_events_once()
            except Exception:
                pass
            time.sleep(self.events_dt)

    def poll_events_once(self):
        with self.lock:
            expected_since = self.since
            skip = self._skip_next                      # an injection that lands mid-poll waits for the next poll
            ask = self.since + skip
        r = self.get(f"/api/events?since={ask}")
        evs, last = r["events"], r["last_event"]
        with self.lock:
            if last < expected_since:                   # the sim was reset: numbering restarted. Read from 0;
                self.since = 0                          # the "reset" event itself is judged ours or a bypass then
                return
            if last > expected_since and skip:
                self._skip_next = max(0, self._skip_next - skip)    # this poll really lost those events
            first = evs[0]["n"] if evs else last + 1    # events expected_since+1 .. first-1 never reached us
            if last > expected_since and first > expected_since + 1:
                self.alarms.append(("gap", {"expected": expected_since + 1, "got": evs[0]["n"] if evs else None,
                                            "last": last, "lost": first - expected_since - 1}))
            for e in evs:
                self.since = max(self.since, e["n"])
                if e["event"] not in CONTROLLER_EVENTS:
                    continue                            # grasp/release/landed: contact truth, not a sensor
                self.events.append(e)
                self._judge(e)
            if self.inflight == 0 and self._suspect:
                for e in self._suspect:
                    if not self._known(e):
                        self.alarms.append(("bypass", {"event": e["event"], "arm": e.get("arm"), "n": e["n"],
                                                       "id": e.get("id")}))
                self._suspect = []
            if not evs:
                self.since = max(self.since, last)

    def _known(self, e):
        arm, ev = e.get("arm"), e["event"]
        if ev == "move_start":
            return e.get("id") in self.issued_moves.get(arm, set())
        if ev in COUNTED:
            key = (None, ev) if ev in ("reset", "inject", "conveyor") else (arm, ev)
            if self.expected[key] > 0:
                self.expected[key] -= 1
                return True
            return False
        return True                                     # move_done, fault: consequences, not commands

    def _judge(self, e):
        if e["event"] == "reset":
            if self.expected[(None, "reset")] > 0:
                self.expected[(None, "reset")] -= 1
            else:
                self.alarms.append(("bypass", {"event": "reset", "n": e["n"]}))
            return
        if not self._known(e):
            if self.inflight > 0:
                self._suspect.append(e)                 # our reply may not have arrived yet: judge it later
            else:
                self.alarms.append(("bypass", {"event": e["event"], "arm": e.get("arm"), "n": e["n"],
                                               "id": e.get("id")}))

    def drain_alarms(self):
        with self.lock:
            out = list(self.alarms)
            self.alarms.clear()
        return out

    def inject_event_gap(self, k=3):
        with self.lock:
            self._skip_next = k

    # ------------------------------------------------------------------ views
    def raw(self):
        with self.lock:
            return self._state

    def wait_fresh(self, after: float, timeout=2.0):
        """Block until a state newer than monotonic time `after` has arrived."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                if self._state is not None and self._state_t > after:
                    return self._state
            time.sleep(0.005)
        return self.raw()

    def sensors(self, st=None):
        st = st or self.raw()
        if st is None:
            return None
        arms = {}
        for p, a in st["arms"].items():
            v = {k: a[k] for k in SENSOR_ARM_KEYS if k in a}
            g = a["gripper"]
            v["gripper"] = {"width": g["width"], "target": g["target"], "squeeze_n": g["squeeze_n"],
                            "force_limit_n": g["force_limit_n"]}
            v["wrist"] = a["wrist"]
            io = self._io
            if io and io.get("dispense"):
                v["process"] = io["dispense"].get(p)
            if io and (io.get("tooling") or {}).get("fitted") is not None:
                v["tool"] = io["tooling"]["fitted"].get(p)       # the tool-ID sensor
            if io and io.get("signals"):
                v["signals"] = io["signals"].get(p)               # the FANUC-style I/O image (RO/RI/AI/AO)
            if io:
                vac = io["vacuum"][p]
                v["vacuum"] = {"on": vac["vacuum_on"], "pressure_bar": vac["pressure_bar"],
                               "cup_extended": vac["cup_extended"], "cup_retracted": vac["cup_retracted"]}
            arms[p] = v
        return {"t": st["t"], "arms": arms}

    def io(self):
        with self.lock:
            return self._io

    def age(self):
        """Seconds since the last state arrived from the cell (inf before the first)."""
        return time.monotonic() - self._state_t if self._state is not None else float("inf")

    def io_age(self):
        """Seconds since the last I/O image (presence, vacuum, signals) arrived; 0 for a cell that has none."""
        return time.monotonic() - self._io_t if self.had_io else 0.0

    def truth(self, st=None):
        st = st or self.raw()
        return None if st is None else {"t": st["t"], "parts": st["parts"],
                                        "holding": {p: a["gripper"]["holding"] for p, a in st["arms"].items()},
                                        "touching": st["touching"], "arm_distance": st["arm_distance"]}


class VirtualIO:
    """Station presence sensors. With the simulator's extension (GET /api/io) they are the simulator's own sensors on
    each fixture top (a station is occupied if any of its fixtures reports it). Without it they fall back to the
    VIRTUAL sensors of CONTRACT.md §7a: ground truth through a delay, the only sanctioned path from truth to a guard.
    `forced` and `dropout` stay as supervisor-side faults (a cut cable, a flickering input)."""

    def __init__(self, adapter: SimAdapter, stations: dict, delay_s=0.06, dropout=0.0, seed=0):
        self.adapter, self.stations = adapter, stations      # station -> fixture-name prefix in resting_on
        self.delay_s, self.dropout = delay_s, dropout
        self.rng = random.Random(seed)
        self.hist = collections.deque(maxlen=200)            # (monotonic t, {station: bool})
        self.forced = {}                                      # station -> bool (fault injection: stuck sensor)

    @property
    def virtual(self):
        return self.adapter.io() is None

    def sample(self):
        io = self.adapter.io()
        if io is not None:
            val = {s: any(v for k, v in io["presence"].items() if k.startswith(prefix)) for s, prefix in self.stations.items()}
            self.hist.append((time.monotonic(), val))
            return
        tr = self.adapter.truth()
        if tr is None:
            return
        now = time.monotonic()
        val = {}
        for s, prefix in self.stations.items():
            val[s] = any((p.get("resting_on") or "").startswith(prefix) for p in tr["parts"].values())
        self.hist.append((now, val))

    def read(self):
        """{station: bool} as the sensors report it now (truth delayed by delay_s, then dropout/stuck faults)."""
        now = time.monotonic()
        val = None
        delay = 0.0 if not self.virtual else self.delay_s           # the simulator's sensors carry their own delay
        for t, v in reversed(self.hist):
            if t <= now - delay:
                val = v
                break
        if val is None:
            val = {s: False for s in self.stations}
        out = {}
        for s, v in val.items():
            if s in self.forced:
                out[s] = self.forced[s]
            elif v and self.dropout and self.rng.random() < self.dropout:
                out[s] = False
            else:
                out[s] = v
        return out
