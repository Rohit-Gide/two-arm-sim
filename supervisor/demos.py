"""Demonstration scripts: they stand in for the Physical AI. They only PROPOSE skills to the supervisor (/sup), the
way a policy would, and never touch the simulator's /api (except the bypass scenario, on purpose).

    python -m supervisor.demos s2            # nominal hand-over, with a parallel WAIT_PERMIT and shield probes
    python -m supervisor.demos s1            # two-arm beam carry
    python -m supervisor.demos faults        # every fault scenario
    python -m supervisor.demos all
    python -m supervisor.demos f_weak_grip   # one scenario by name

Results go to supervisor/runs/<scenario>-<time>.json and a summary is printed.
"""
from __future__ import annotations

import json
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

SUP = "http://127.0.0.1:8800"
OUT = Path(__file__).resolve().parent / "runs"


class Driver:
    def __init__(self, url=SUP, log=print):
        self.url, self.log = url, log
        self.steps = []

    def _req(self, method, path, body=None):
        data = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(self.url + path, data=data, method=method,
                                     headers={"Content-Type": "application/json"} if data else {})
        try:
            with urllib.request.urlopen(req, timeout=120) as r:
                return json.loads(r.read())
        except urllib.error.HTTPError as e:
            return json.loads(e.read() or b"{}")

    def state(self):
        return self._req("GET", "/sup/state")

    def post(self, path, **body):
        r = self._req("POST", path, body)
        self.steps.append({"t": time.time(), "post": path, "body": body, "reply": r})
        return r

    def propose(self, expect=None, **prop):
        prop.setdefault("source", "demo")
        r = self.post("/sup/propose", **prop)
        what = f"{prop.get('arm') or prop.get('arms')} {prop['skill']} {prop.get('station') or prop.get('params', {}).get('pos', '')}"
        verdict = ("ACCEPT run " + str(r.get("run"))) if r.get("ok") and not r.get("queued") else \
            ("QUEUED (WAIT_PERMIT)" if r.get("queued") else f"REJECT {r.get('reason')}")
        self.log(f"  propose {what:<34} -> {verdict}   ({r.get('decision_ms')} ms)")
        if expect is not None:
            got = "ACCEPT" if r.get("ok") else r.get("reason")
            if expect != got:
                self.log(f"  !! expected {expect}, got {got}: {json.dumps(r.get('detail'))[:300]}")
        return r

    def await_run(self, run_id, timeout=180):
        """Wait for a run to end; returns ("ok"|code, event)."""
        end = time.time() + timeout
        while time.time() < end:
            st = self.state()
            for e in reversed(st["events"]):
                if e.get("run") == run_id and e["event"] in ("EVT_SKILL_COMPLETE", "EVT_SKILL_FAILED"):
                    res = "ok" if e["event"] == "EVT_SKILL_COMPLETE" else e["code"]
                    self.log(f"    run {run_id} {e.get('transition')}: {res}" +
                             ("" if res == "ok" else f"  {json.dumps(e.get('detail'))[:200]}"))
                    return res, e
            time.sleep(0.15)
        self.log(f"    run {run_id}: TIMEOUT waiting")
        return "TIMEOUT", None

    def run(self, expect_ok=True, **prop):
        r = self.propose(**prop)
        if not r.get("ok") or r.get("queued"):
            return r, None
        res, _ = self.await_run(r["run"])
        if expect_ok and res != "ok":
            self.log(f"  !! {prop['skill']} did not complete: {res}")
        return r, res

    def await_idle(self, arms=("a", "b"), timeout=120):
        end = time.time() + timeout
        while time.time() < end:
            st = self.state()
            if all(st["fsm"][a]["state"] in ("IDLE",) for a in arms) and not st["runs"] and not st["pending"]:
                return st
            time.sleep(0.15)
        return self.state()

    def await_event(self, kind, timeout=30, after=0.0):
        end = time.time() + timeout
        while time.time() < end:
            st = self.state()
            for e in st["events"]:
                if e["event"] == kind and e["t"] >= after:
                    return e
            time.sleep(0.1)
        return None

    def reset(self, recipe, **kw):
        r = self.post("/sup/reset", recipe=recipe, **kw)
        self.log(f"  reset -> {recipe}: {r.get('ok')}")
        time.sleep(0.5)
        return r


# ------------------------------------------------------------------ scenarios
def s2(d: Driver):
    """Nominal S2, with arm B queued in parallel (WAIT_PERMIT) and the shield probed by bad proposals."""
    d.reset("s2_handover")
    # the document's S2: A picks by suction. A starts with jaws fitted: a suction pick is refused until it changes tool
    d.propose(arm="a", skill="PICK", station="table_a", part="bar", tool="vacuum", expect="TOOL_NOT_FITTED")
    d.run(arm="a", skill="TOOL_CHANGE", params={"tool": "vacuum"})
    d.propose(arm="b", skill="PLACE", station="table_b", part="bar", expect="NOT_ENABLED")      # B holds nothing
    d.propose(arm="a", skill="MOVE_TO", params={"pos": [3.0, 0.0, 1.0]}, expect="UNREACHABLE")
    d.propose(arm="a", skill="MOVE_TO", params={"pos": [0.0, -0.55, 1.0]}, expect="ZONE_NOT_HELD")  # into H, unclaimed
    r = d.propose(arm="a", skill="PICK", station="table_a", part="bar", expect="ACCEPT")
    if not r.get("ok"):
        return
    d.propose(arm="b", skill="PICK", station="stand_2", part="bar", wait_s=120, source="demo-parallel")  # waits
    d.await_run(r["run"])
    r = d.propose(arm="a", skill="PLACE", station="stand_2", part="bar", expect="ACCEPT")
    if not r.get("ok"):
        return
    time.sleep(1.0)
    d.propose(arm="b", skill="MOVE_TO", params={"pos": [0.2, -0.5, 1.0]}, expect="ARM_NOT_READY")     # B is waiting
    d.await_run(r["run"])
    # B's queued pick starts by itself when A has put the bar down and left zone H
    st = None
    for _ in range(300):
        st = d.state()
        if st["runs"]:
            break
        time.sleep(0.1)
    run_b = st["runs"][0]["id"] if st and st["runs"] else None
    if run_b:
        d.log(f"  B's queued PICK got its permit: run {run_b}")
        d.propose(arm="a", skill="MOVE_TO", params={"pos": [0.0, -0.55, 1.0]}, expect="ZONE_NOT_HELD")  # B holds H
        d.await_run(run_b)
    d.run(arm="b", skill="PLACE", station="table_b", part="bar")
    d.run(arm="a", skill="HOME")
    d.propose(arm="b", skill="HOME", expect="ZONE_NOT_HELD")      # B's direct swing home clips zone H: refused


def s1(d: Driver):
    d.reset("s1_beam")
    d.propose(arm="a", skill="PICK", station="stand_1", part="beam", expect="UNKNOWN_SKILL")    # no one-arm pick of 20.7 kg here
    d.run(arms=["a", "b"], skill="SYNC_GRASP", station="stand_1", part="beam")
    d.run(arms=["a", "b"], skill="SYNC_CARRY", station="stand_2", part="beam")
    d.run(arms=["a", "b"], skill="SYNC_RELEASE", station="stand_2", part="beam")


def f_weak_grip(d: Driver):
    """A grips the bar with 12 N per jaw: it slips on the test lift. Custody/weight guards must catch it, recovery
    re-finds the bar on table A from the (virtual) presence sensor, and a proper grip finishes the job."""
    d.reset("s2_handover")
    _, res = d.run(expect_ok=False, arm="a", skill="PICK", station="table_a", part="bar",
                   params={"tool": "jaws", "force": 12})
    d.log(f"  weak grip outcome: {res}")
    d.post("/sup/recover", arm="a")
    d.await_idle(("a",))
    d.run(arm="a", skill="PICK", station="table_a", part="bar", params={"tool": "jaws"})
    d.run(arm="a", skill="PLACE", station="stand_2", part="bar")


def f_vacuum_leak(d: Driver):
    """The suction cup's line leaks (in the physics). At the pick the seal never reaches its vacuum: refused before
    lifting. Fixed and re-picked, the leak returns mid-carry: the pressure guard catches the drop as it happens."""
    d.reset("s2_handover")
    d.run(arm="a", skill="TOOL_CHANGE", params={"tool": "vacuum"})
    d.post("/sup/inject", kind="vacuum_leak", arm="a", fraction=0.6)
    _, res = d.run(expect_ok=False, arm="a", skill="PICK", station="table_a", part="bar")
    d.log(f"  pick with a leaking cup: {res}")
    d.post("/sup/recover", arm="a")                  # vacuum off, cup up; THEN the line is repaired
    d.await_idle(("a",))
    d.post("/sup/inject", kind="vio_clear")
    st = d.state()
    d.log(f"  bar in the ledger at {[w['place'] + ' ' + w['status'] for w in st['world'] if w['part'] == 'bar']}")
    d.run(arm="a", skill="PICK", station="table_a", part="bar")
    r = d.propose(arm="a", skill="PLACE", station="stand_2", part="bar")
    time.sleep(0.8)
    d.post("/sup/inject", kind="vacuum_leak", arm="a", fraction=0.9)
    res, _ = d.await_run(r["run"]) if r.get("run") else (None, None)
    d.log(f"  carry with the leak back: {res}")
    d.post("/sup/inject", kind="vio_clear")
    d.post("/sup/recover", arm="a")
    d.await_idle(("a",))
    st = d.state()
    d.log(f"  bar in the ledger at {[w['place'] + ' ' + w['status'] for w in st['world'] if w['part'] == 'bar']} "
          f"(where the sensors found it; unverified if it fell where no sensor looks)")


def f_bypass(d: Driver):
    """Someone drives arm A directly through the simulator while B is working. The supervisor must notice,
    stop the cell, mark the ledger stale, and come back only through reconciliation."""
    d.reset("s2_handover")
    d.run(arm="a", skill="PICK", station="table_a", part="bar")
    d.run(arm="a", skill="PLACE", station="stand_2", part="bar")
    r = d.propose(arm="b", skill="PICK", station="stand_2", part="bar")
    time.sleep(1.5)
    t0 = d.state()["t"]
    d.post("/sup/inject", kind="bypass_move", arm="a", joints_deg=[20, 5, -5, 0, -85, 0])
    e = d.await_event("EVT_BYPASS", after=t0)
    d.log(f"  bypass detected: {bool(e)}  {json.dumps(e)[:160] if e else ''}")
    d.await_run(r["run"]) if r.get("run") else None
    time.sleep(1.0)
    rr = d.post("/sup/resume")
    d.log(f"  resume: {rr.get('ok')} reconciled {rr.get('reconciled')}")
    st = d.state()
    faulted = [a for a in "ab" if st["fsm"][a]["state"] == "FAULT"]
    if faulted:
        d.post("/sup/recover", arms=faulted)
        d.await_idle()
    st = d.state()
    where = [p for p, v in st["places"].items() if any(t.get("part") == "bar" for t in v)]
    d.log(f"  bar is now in the ledger at {where}")
    if "HELD@b" in where:
        d.run(arm="b", skill="PLACE", station="table_b", part="bar")
    elif "PART@stand_2" in where:
        d.run(arm="b", skill="PICK", station="stand_2", part="bar")
        d.run(arm="b", skill="PLACE", station="table_b", part="bar")


def f_stiff_carry(d: Driver):
    """S1 with the follower left stiff and a 45-degree turn: the arms fight through the beam until a motor trips.
    Recover both (they still hold it), reconcile, and finish with a soft follower. (With this cell's calibration
    errors two stiff arms survive the gentle 25-degree carry; the ideal cell does not.)"""
    d.reset("s1_beam")
    d.run(arms=["a", "b"], skill="SYNC_GRASP", station="stand_1", part="beam")
    _, res = d.run(expect_ok=False, arms=["a", "b"], skill="SYNC_CARRY", station="stand_2", part="beam",
                   params={"follower_soft": False, "turn_deg": 45})
    d.log(f"  stiff carry outcome: {res}")
    d.post("/sup/recover", arms=["a", "b"])
    d.await_idle()
    st = d.state()
    where = [p for p, v in st["places"].items() if any(t.get("part") == "beam" for t in v)]
    d.log(f"  beam in the ledger at {where}")
    d.run(arms=["a", "b"], skill="SYNC_CARRY", station="stand_2", part="beam")
    d.run(arms=["a", "b"], skill="SYNC_RELEASE", station="stand_2", part="beam")


def f_event_gap(d: Driver):
    """Controller events are lost (a network drop or the 200-event ring overrunning). The ledger may have missed
    something, so the cell stops until it is reconciled."""
    d.reset("s2_handover")
    d.run(arm="a", skill="PICK", station="table_a", part="bar")
    t0 = d.state()["t"]
    d.post("/sup/inject", kind="event_gap", k=3)
    d.propose(arm="a", skill="HOME")                       # its events arrive after the gap
    e = d.await_event("EVT_EVENT_GAP", after=t0)
    d.log(f"  gap detected: {bool(e)}  {json.dumps(e)[:160] if e else ''}")
    time.sleep(2.0)
    rr = d.post("/sup/resume")
    d.log(f"  resume: {rr.get('ok')} reconciled {rr.get('reconciled')}")
    st = d.state()
    faulted = [a for a in "ab" if st["fsm"][a]["state"] == "FAULT"]
    if faulted:
        d.post("/sup/recover", arms=faulted)
        d.await_idle()
    d.run(arm="a", skill="PLACE", station="stand_2", part="bar")


def f_stuck_sensor(d: Driver):
    """The stand's presence sensor is stuck OFF. A's place cannot be verified, so it fails (a false reject the
    auditor counts); reconciliation cannot place the bar either, so an operator confirms it."""
    d.reset("s2_handover")
    d.post("/sup/inject", kind="vio_stuck", station="stand_2", value=False)
    d.run(arm="a", skill="PICK", station="table_a", part="bar")
    _, res = d.run(expect_ok=False, arm="a", skill="PLACE", station="stand_2", part="bar")
    d.log(f"  place outcome with the sensor stuck: {res}")
    d.post("/sup/recover", arm="a")
    d.await_idle(("a",))
    st = d.state()
    where = [p for p, v in st["places"].items() if any(t.get("part") == "bar" for t in v)]
    d.log(f"  bar in the ledger at {where} (sensor stuck, so unverified is the honest answer)")
    d.post("/sup/inject", kind="vio_clear")
    d.post("/sup/operator/confirm", part="bar", place="PART@stand_2")
    d.run(arm="b", skill="PICK", station="stand_2", part="bar")
    d.run(arm="b", skill="PLACE", station="table_b", part="bar")


def f_zone_conflict(d: Driver):
    """While B holds zone H for its pick, a proposal that would move A into H is refused (ZONE_NOT_HELD), and A's
    HOME, which stays outside H, runs in parallel with B."""
    d.reset("s2_handover")
    d.run(arm="a", skill="PICK", station="table_a", part="bar")
    d.run(arm="a", skill="PLACE", station="stand_2", part="bar")
    r = d.propose(arm="b", skill="PICK", station="stand_2", part="bar")
    time.sleep(0.8)
    d.run(arm="a", skill="HOME")
    d.propose(arm="a", skill="MOVE_TO", params={"pos": [-0.2, -0.45, 1.0]}, expect="ZONE_NOT_HELD")
    d.await_run(r["run"])
    d.run(arm="b", skill="PLACE", station="table_b", part="bar")


# ------------------------------------------------------------------ S3 / S4 (scenes s3_sort, s4_process)
def _sort_loop(d: Driver, speed, period, count, max_s=240):
    """The stand-in policy for S3: whenever an arm is free, place what it holds, else take the most downstream part
    of its queue. It only proposes; the supervisor allocates, guards the intercept and arbitrates the shared zone."""
    d.reset("s3_sort")
    d.post("/sup/conveyor", speed=speed, auto={"period_s": period, "count": count})
    d.log(f"  belt {speed} m/s, a part every {period} s, {count} parts")
    t0, quiet = time.time(), None
    asked = {}
    while time.time() - t0 < max_s:
        st = d.state()
        if st["mode"] != "AUTO":
            d.log(f"  supervisor {st['mode']}: {st['suspend_reason']}")
            break
        places = st["places"]
        busy = {a for r in st["runs"] for a in r["arms"]} | {a for p in st["pending"] for a in p["arms"]}
        for arm in "ab":
            if st["fsm"][arm]["state"] == "FAULT" and arm not in busy:
                d.log(f"  arm {arm} in FAULT: recover (an operator would)")
                d.post("/sup/recover", arm=arm)
                continue
            if arm in busy or st["fsm"][arm]["state"] != "IDLE":
                continue
            held = [t for t in places.get(f"HELD@{arm}", []) if t.get("kind") == "part"]
            if held:
                d.propose(arm=arm, skill="PLACE", part=held[0]["part"])
                continue
            q = sorted(places.get(f"QUEUE@{arm}", []), key=lambda t: t["pos"][1])
            for tok in q:
                if asked.get(tok["part"], 0) >= 2:
                    continue
                r = d.propose(arm=arm, skill="PICK_BELT", part=tok["part"], wait_s=2.5)
                if r.get("reason") == "NOT_YET":
                    break                                  # ask again when it is closer
                asked[tok["part"]] = asked.get(tok["part"], 0) + 1
                break
        live = sum(len(places.get(p, [])) for p in ("BELT", "QUEUE@a", "QUEUE@b", "HELD@a", "HELD@b"))
        feeding = (st.get("conveyor") or {}).get("feeder")
        if not feeding and not live and not st["runs"] and not st["pending"]:
            quiet = quiet or time.time()
            if time.time() - quiet > 3.0:
                break
        else:
            quiet = None
        time.sleep(0.2)
    d.post("/sup/conveyor", speed=0.0, auto=False)
    st = d.state()
    d.log(f"  S3 result: {json.dumps(st['s3'])}")
    d.log(f"  bins: {{{', '.join(f'{p[5:]}: {len(v)}' for p, v in st['places'].items() if p.startswith('PART@bin') and v)}}}")


def s3(d: Driver):
    """S3 nominal: 8 parts at 0.06 m/s, both arms sorting from one belt into class bins."""
    _sort_loop(d, 0.06, 5.0, 8)


def f_s3_rush(d: Driver):
    """S3 overloaded: 0.15 m/s and a part every 2 s, more than two arms sharing one zone can take. The shield refuses
    intercepts that are no longer feasible, the ledger follows every missed part into the catch bin, nothing is lost."""
    _sort_loop(d, 0.15, 2.0, 8)


def s4(d: Driver):
    """S4 nominal: A picks and presents the tray, B seals the four edges while A indexes between them, A places it."""
    d.reset("s4_seal")
    d.propose(arm="a", skill="PLACE", station="table_out", part="tray", expect="NOT_ENABLED")    # not even picked
    d.run(arm="a", skill="PICK", station="table_a", part="tray")
    d.run(arm="a", skill="PRESENT", part="tray")
    for side in range(4):
        r = d.propose(arm="b", skill="DISPENSE", part="tray")
        if side == 0 and r.get("ok"):
            time.sleep(2.0)
            d.propose(arm="a", skill="INDEX", part="tray", expect="NOT_ENABLED")     # A is interlocked while B works
        if r.get("run"):
            d.await_run(r["run"])
        if side < 3:
            d.run(arm="a", skill="INDEX", part="tray")
    d.propose(arm="a", skill="INDEX", part="tray", expect="ALL_SIDES_DONE")
    d.run(arm="a", skill="PLACE", station="table_out", part="tray")
    _report_s4(d)


def f_s4_pressure_drop(d: Driver):
    """S4 with the sealant supply dropping mid-seam: B pauses (EVT_PROCESS_PAUSE), the seam keeps its progress, A keeps
    holding; supply restored and B recovered, the seam resumes where the bead stopped and the tray is finished."""
    d.reset("s4_seal")
    d.run(arm="a", skill="PICK", station="table_a", part="tray")
    d.run(arm="a", skill="PRESENT", part="tray")
    d.run(arm="b", skill="DISPENSE", part="tray")
    d.run(arm="a", skill="INDEX", part="tray")
    r = d.propose(arm="b", skill="DISPENSE", part="tray")
    time.sleep(6.0)
    d.post("/sup/inject", kind="dispense_pressure_drop", arm="b", to_bar=1.0)
    res, _ = d.await_run(r["run"])
    st = d.state()
    seam = [t for t in st["places"].get("SEAM_TODO", []) if t.get("paused")]
    d.log(f"  seam after the pause: {seam[0] if seam else None}; A is {st['fsm']['a']['state']}, "
          f"tray in {[p for p, v in st['places'].items() if any(t.get('part') == 'tray' and t.get('kind') == 'part' for t in v)]}")
    d.post("/sup/inject", kind="vio_clear")
    d.post("/sup/recover", arm="b")
    d.await_idle(("b",))
    d.run(arm="b", skill="DISPENSE", part="tray")                 # resumes from the progress
    for side in (2, 3):
        d.run(arm="a", skill="INDEX", part="tray")
        d.run(arm="b", skill="DISPENSE", part="tray")
    d.run(arm="a", skill="PLACE", station="table_out", part="tray")
    _report_s4(d)


def _report_s4(d: Driver):
    st = d.state()
    seams = [e.get("evidence", {}).get("seam") for e in st["events"] if e["event"] == "EVT_SKILL_COMPLETE"
             and e.get("transition", "").startswith("B_DISPENSE")]
    tray = [(p, t.get("sealed")) for p, v in st["places"].items() for t in v if t.get("part") == "tray" and t.get("kind") == "part"]
    d.log(f"  seams laid: {[(s['side'], s['from'], s['bead_m']) for s in seams if s]}  bead total "
          f"{(st.get('dispense') or {}).get('bead_len_m')} m  tray {tray}")


SCENARIOS = {"s2": s2, "s1": s1, "f_weak_grip": f_weak_grip, "f_vacuum_leak": f_vacuum_leak, "f_bypass": f_bypass, "f_stiff_carry": f_stiff_carry,
             "f_event_gap": f_event_gap, "f_stuck_sensor": f_stuck_sensor, "f_zone_conflict": f_zone_conflict}
SCENARIOS.update({"s3": s3, "f_s3_rush": f_s3_rush, "s4": s4, "f_s4_pressure_drop": f_s4_pressure_drop})
#: which simulator scene each scenario needs (the simulator runs one scene: start it with --scene)
SCENE_OF = {k: ("s3_sort" if k in ("s3", "f_s3_rush") else "s4_process" if k in ("s4", "f_s4_pressure_drop") else "default")
            for k in SCENARIOS}
GROUPS = {"faults": [k for k in SCENARIOS if k.startswith("f_") and SCENE_OF[k] == "default"],
          "all": [k for k in SCENARIOS if SCENE_OF[k] == "default"],
          "s3_all": ["s3", "f_s3_rush"], "s4_all": ["s4", "f_s4_pressure_drop"]}


def main(argv):
    names = []
    for a in argv or ["all"]:
        names += GROUPS.get(a, [a])
    OUT.mkdir(exist_ok=True)
    summary = {}
    for n in names:
        print(f"\n=== {n}: {SCENARIOS[n].__doc__.strip().splitlines()[0] if SCENARIOS[n].__doc__ else ''}")
        d = Driver()
        scene = d.state().get("scene", "default")
        if scene != SCENE_OF[n]:
            print(f"  skipped: needs the simulator in scene {SCENE_OF[n]} (it runs {scene}); start it with --scene {SCENE_OF[n]}")
            continue
        t0 = time.time()
        try:
            SCENARIOS[n](d)
            err = None
        except Exception as e:
            err = repr(e)
            print("  !! scenario crashed:", err)
        st = d.state()
        rec = {"scenario": n, "seconds": round(time.time() - t0, 1), "error": err, "metrics": st["metrics"],
               "audit": {k: v for k, v in st["audit"].items() if k != "current"}, "final_places":
               {p: v for p, v in st["places"].items() if v}, "events": st["events"], "proposals": st["proposals"]}
        stamp = time.strftime("%Y%m%d-%H%M%S")
        (OUT / f"{n}-{stamp}.json").write_text(json.dumps(rec, indent=1, default=str))
        summary[n] = {"s": rec["seconds"], "s3": st.get("s3"), "ok_runs": st["metrics"]["runs_ok"], "failed": st["metrics"]["runs_failed"],
                      "rejected": st["metrics"]["rejected"], "bypasses": st["metrics"]["bypasses"],
                      "gaps": st["metrics"]["event_gaps"], "inv": st["metrics"]["invariant_violations"],
                      "audit": rec["audit"], "decision_ms_p99": st["metrics"]["decision_ms_p99"], "error": err}
        print("  final ledger:", {p: [t.get("part") or t.get("arm") or t.get("zone") or t.get("station") for t in v]
                                   for p, v in rec["final_places"].items()})
    print("\n=== summary")
    for n, s in summary.items():
        print(f"{n:<15} {json.dumps(s)}")
    (OUT / "summary-latest.json").write_text(json.dumps(summary, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
