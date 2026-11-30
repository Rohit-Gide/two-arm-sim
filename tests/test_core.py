"""The supervisor (supervisor/core.py), offline: the shield's own refusals and the job guards, what an accepted skill and a failed one do
to the ledger, suspend and resume, bypass and stale-sensor detection, and the restart from a saved ledger.

The real Supervisor and adapter on the real simulator, in this process: the adapter's HTTP call goes straight to the
simulator's Api, nothing polls or ticks on its own, and an accepted skill is not executed (it stays RUNNING until the
test finishes or fails it). The ledger and the registered skills live in tmp_path, never in supervisor/state."""
import time

import pytest

from supervisor import core
from supervisor.cell import registry
from supervisor.engine import fsm as F
from supervisor.execution.adapter import SimAdapter, SimRefused
from twoarm import scenes
from twoarm.api import Api
from twoarm.sim import Sim


@pytest.fixture()
def make(tmp_path, monkeypatch):
    scenes.use("default")
    sim = Sim(realtime=False)
    sim.start()
    api = Api(sim)

    class Link(SimAdapter):
        def _req(self, method, path, body=None, timeout=30):
            p, _, q = path.partition("?")
            status, out = api.handle(method, p, body, dict(kv.split("=") for kv in q.split("&") if kv))
            if status != 200:
                raise SimRefused(status, out)
            return out

        def start(self):
            self.since = self.get("/api/events?since=0")["last_event"]
            self.refresh()

        def refresh(self):
            self._state, self._io, self.had_io = self.get("/api/state"), self.get("/api/io"), True
            self._state_t = self._io_t = time.monotonic()

    monkeypatch.setattr(core, "SimAdapter", Link)
    monkeypatch.setattr(core, "LEDGER_FILE", tmp_path / "state" / "ledger.json")
    monkeypatch.setattr(registry, "FILE", tmp_path / "state" / "skills.json")
    monkeypatch.setattr(core, "STALE_S", 60.0)                   # a slow test machine is not a lost link
    monkeypatch.setattr(core.Supervisor, "_tick_loop", lambda self: None)
    monkeypatch.setattr(core.Supervisor, "_exec", lambda self, run: None)

    def build(recipe="s2_handover"):
        return core.Supervisor("http://unused", recipe)
    build.api = api
    yield build
    sim.stop_thread()


@pytest.fixture()
def sup(make):
    return make()


def marking(sup):
    return {p: sorted(map(repr, toks)) for p, toks in sup.net.places.items() if toks}


def at(sup, place):
    return sup.net.places.get(place, [])


def events(sup):
    return [e["event"] for e in sup.events]


def refused(sup, reason, **prop):
    """The proposal is refused with this reason, counted and logged, and neither the net nor the arms changed."""
    before, fsm = marking(sup), {a: f.state for a, f in sup.fsm.items()}
    r = sup.propose(prop)
    assert not r["ok"] and r["reason"] == reason, r
    assert marking(sup) == before and {a: f.state for a, f in sup.fsm.items()} == fsm and not sup.runs
    assert sup.metrics["rejected"][reason] == 1 and sup.metrics["accepted"] == 0
    assert sup.proposals[-1]["reason"] == reason
    return r


def hold(sup, arm="a", **upd):
    """Put the bar in an arm's hand, in the ledger only (the shield reads the ledger)."""
    tok = at(sup, "PART@table_a")[0]
    sup.net.apply("TEST", [("PART@table_a", tok)], [(f"HELD@{arm}", {**tok, "grasp": {"arm": arm}, **upd}),
                                                    ("FREE@table_a", {"kind": "station", "station": "table_a"})])


PICK = {"arm": "a", "skill": "PICK", "station": "table_a", "part": "bar", "tool": "jaws"}
PLACE = {"arm": "a", "skill": "PLACE", "station": "stand_2", "part": "bar"}


# ------------------------------------------------------------------ the shield's refusals
@pytest.mark.parametrize("reason,prop", [
    ("BAD_PROPOSAL", {"skill": "HOME"}),                                                        # no arm
    ("BAD_PROPOSAL", {"arm": "c", "skill": "HOME"}),                                            # no such arm
    ("BAD_PROPOSAL", {"arm": "a", "skill": "MOVE_TO"}),                                         # no target
    ("BAD_PROPOSAL", {"arm": "a", "skill": "MOVE_TO", "params": {"pos": [0, 1]}}),              # not a position
    ("BAD_PROPOSAL", {"arm": "a", "skill": "HOME", "params": 7}),                               # malformed: not a crash
    ("BAD_PROPOSAL", {**PLACE, "wait_s": "soon"}),
    ("UNKNOWN_SKILL", {"arm": "a", "skill": "DANCE"}),
    ("UNKNOWN_SKILL", {"arm": "a"}),
    ("NO_TRANSITION", {"arm": "b", "skill": "PICK", "station": "table_a"}),                     # B does not reach it
    ("NO_TRANSITION", {"arms": ["a", "b"], "skill": "PICK", "station": "table_a"}),
    ("NO_TRANSITION", {**PICK, "tool": "magnet"}),
    ("TOOL_NOT_FITTED", {**PICK, "tool": "vacuum"}),                                            # jaws are fitted
    ("NOT_ENABLED", PLACE),                                                                     # it holds nothing
    ("NOT_ENABLED", {**PICK, "part": "beam"}),                                                  # it is not there
    ("UNREACHABLE", {"arm": "a", "skill": "MOVE_TO", "params": {"pos": [3.0, 0.0, 1.0]}}),
    ("ZONE_NOT_HELD", {"arm": "a", "skill": "MOVE_TO", "params": {"pos": [0.0, -0.55, 1.0]}}),  # into H, unclaimed
])
def test_the_shield_refuses(sup, reason, prop):
    refused(sup, reason, **prop)


def test_an_unfitted_tool_is_named(sup):
    d = refused(sup, "TOOL_NOT_FITTED", **{**PICK, "tool": "vacuum"})["detail"]
    assert d["needs"] == [{"a": "cup"}] and d["fitted"]["a"] == "pneumatic"


@pytest.mark.parametrize("change", [{"status": "stale"}, {"unknown": True}])
def test_a_part_that_is_not_verified_is_refused(sup, change):
    at(sup, "PART@table_a")[0].update(change)
    refused(sup, "PART_UNVERIFIED", **PICK)


def test_a_part_too_heavy_for_one_arm_is_refused(sup):
    at(sup, "PART@table_a")[0]["mass"] = 18.1
    refused(sup, "PAYLOAD_EXCEEDED", **PICK)


def test_a_station_the_sensor_says_is_occupied_is_refused(sup):
    hold(sup)
    sup.vio.forced["stand_2"] = True                             # the ledger has it free
    refused(sup, "STATION_OCCUPIED", **PLACE)
    assert "EVT_SENSOR_DISAGREES" in events(sup)


def test_an_arm_that_is_not_idle_is_refused(sup):
    sup.fsm["a"].force(F.FAULT, 0.0, "test")
    assert refused(sup, "ARM_NOT_READY", **PICK)["detail"] == {"a": F.FAULT}


def test_a_zone_the_other_arm_holds_is_refused(sup):
    hold(sup)
    free = at(sup, "ZONE_H:free")[0]
    sup.net.apply("TEST", [("ZONE_H:free", free)], [("ZONE_H:b", {"kind": "zone", "zone": "H", "by": "b"})])
    refused(sup, "NOT_ENABLED", **PLACE)


@pytest.mark.parametrize("field", ["_state_t", "_io_t"])
def test_old_sensor_data_is_refused(sup, field):
    setattr(sup.adapter, field, time.monotonic() - 61)
    refused(sup, "NO_SENSORS", **PICK)


def test_no_sensor_data_is_refused(sup):
    sup.adapter._state = None
    refused(sup, "NO_SENSORS", **PICK)


def test_nothing_starts_while_suspended(sup):
    sup.suspend("OPERATOR", "test")
    assert refused(sup, "SUPERVISOR_SUSPENDED", arm="a", skill="HOME")["detail"]["reason"] == "OPERATOR"


# ------------------------------------------------------------------ the job's guards (the generated net)
def test_the_jobs_guards_refuse(make):
    sup = make("cell:default")
    assert sup.set_goal(job="no_such_job")["reason"] == "BAD_GOAL"
    assert sup.set_goal({"parts": {"bar": {"to": "the_moon"}}})["reason"] == "BAD_GOAL"
    assert sup.goal is None
    assert sup.set_goal(job="s1s2")["ok"]
    refused(sup, "GOAL_ORDER", arms=["a", "b"], skill="SYNC_GRASP", station="stand_1", part="beam")   # the bar is first
    assert sup.set_goal(job="s1")["ok"]
    refused(sup, "GOAL_NOT_IN_JOB", **PICK)
    assert sup.clear_goal()["ok"] and sup.plan()["reason"] == "NO_GOAL"
    assert sup.propose(PICK)["ok"]                               # without the job, the same pick is legal


def test_the_generated_net_refuses_the_beam_to_one_arm(make):
    refused(make("cell:default"), "PAYLOAD_EXCEEDED", arm="b", skill="PICK", station="stand_1", part="beam")


# ------------------------------------------------------------------ accepted, finished, failed
def test_an_accepted_skill_takes_its_tokens(sup):
    r = sup.propose(PICK)
    assert r["ok"] and r["transition"] == "A_PICK_JAWS"
    assert not at(sup, "READY@a") and not at(sup, "PART@table_a") and len(at(sup, "RUN:A_PICK_JAWS")) == 1
    again = sup.propose({"arm": "a", "skill": "HOME"})           # one arm, one skill
    assert not again["ok"] and again["reason"] == "NOT_ENABLED"
    assert not sup.propose(PICK)["ok"] and len(sup.runs) == 1
    assert not sup.net.check_invariants()


@pytest.mark.xfail(strict=True, reason="known: refused, but as TOOL_NOT_FITTED: the running skill holds the tool's token")
def test_a_tool_in_use_is_not_reported_as_not_fitted(sup):
    assert sup.propose(PICK)["ok"]
    assert sup.propose(PICK)["reason"] != "TOOL_NOT_FITTED"


def test_a_place_holds_the_zone_until_it_is_done(sup):
    hold(sup)
    r = sup.propose(PLACE)
    assert r["ok"] and sup._zones_held("a") == {"H"} and not at(sup, "ZONE_H:free")
    assert sup.propose({"arm": "b", "skill": "MOVE_TO", "params": {"pos": [0.0, -0.55, 1.0]}})["reason"] == "ZONE_NOT_HELD"
    sup._finish_ok(sup.runs[r["run"]], {"evidence": {}})
    assert at(sup, "ZONE_H:free") and at(sup, "READY@a") and at(sup, "PART@stand_2") and not at(sup, "FREE@stand_2")
    assert not sup.runs and sup.metrics["runs_ok"] == 1 and not sup.net.check_invariants()


def test_a_failed_skill_leaves_the_arm_in_fault_and_the_part_unverified(sup):
    r = sup.propose(PICK)
    sup._finish_fail(sup.runs[r["run"]], "GRASP_NOT_VERIFIED", {})
    assert sup.fsm["a"].state == F.FAULT and at(sup, "FAULT@a") and not at(sup, "READY@a")
    part = at(sup, core.UNVERIFIED)[0]
    assert part["part"] == "bar" and part["status"] == "stale"
    assert at(sup, "TOOL@a")                                     # the tool it only read is still fitted
    assert not sup.net.check_invariants() and sup.mode == core.AUTO
    assert sup.propose(PICK)["reason"] == "ARM_NOT_READY"
    assert sup.recover(["b"])["reason"] == "NOT_IN_FAULT"


def test_a_skill_that_finishes_during_a_suspend_is_not_vouched_for(sup):
    hold(sup)
    r = sup.propose(PLACE)
    sup.suspend("OPERATOR")
    sup._finish_ok(sup.runs[r["run"]], {"evidence": {}})
    assert at(sup, "PART@stand_2")[0]["status"] == "stale" and sup.fsm["a"].state == F.PAUSED


# ------------------------------------------------------------------ WAIT_PERMIT
def test_a_queued_proposal_starts_when_its_permit_comes(sup):
    r = sup.propose({**PLACE, "wait_s": 30})
    assert r["ok"] and r["queued"] and sup.fsm["a"].state == F.WAIT and not sup.runs
    sup.tick()
    assert not sup.runs
    hold(sup)
    sup.tick()
    assert [run.st.name for run in sup.runs.values()] == ["A_PLACE"] and not sup.pending


def test_a_queued_proposal_times_out(sup):
    sup.propose({**PLACE, "wait_s": 0.01})
    time.sleep(0.02)
    sup.tick()
    assert sup.fsm["a"].state == F.IDLE and not sup.pending and sup.metrics["rejected"]["PERMIT_TIMEOUT"] == 1


def test_a_suspend_drops_the_queue(sup):
    sup.propose({**PLACE, "wait_s": 30})
    sup.suspend("OPERATOR")
    assert not sup.pending and sup.fsm["a"].state == F.PAUSED


# ------------------------------------------------------------------ suspend and resume
def test_suspend_makes_every_part_stale_and_resume_verifies_them_again(sup):
    sup.suspend("OPERATOR", "test")
    assert {f.state for f in sup.fsm.values()} == {F.PAUSED}
    assert at(sup, "PART@table_a")[0]["status"] == "stale"
    assert sup.recover(["a"])["reason"] == "SUPERVISOR_SUSPENDED"
    assert sup.resume()["ok"] and {f.state for f in sup.fsm.values()} == {F.IDLE}
    assert at(sup, "PART@table_a")[0]["status"] == "verified"


def test_resume_waits_for_runs_recoveries_and_sensors(sup):
    r = sup.propose(PICK)
    sup.suspend("OPERATOR")
    assert sup.resume()["reason"] == "RUNS_STILL_STOPPING"
    assert sup.switch_recipe("s1_beam")["reason"] == "RUNS_ACTIVE"
    sup._finish_fail(sup.runs[r["run"]], "ABORTED", {})
    sup.recovering.add("a")
    assert sup.resume()["reason"] == "RECOVERY_STILL_STOPPING"
    sup.recovering.clear()
    sup.adapter._state_t = time.monotonic() - 61
    assert sup.resume()["reason"] == "NO_SENSORS" and sup.mode == core.SUSPENDED_MODE


def test_a_recovery_command_is_refused_once_suspended(sup):
    sup.suspend("OPERATOR")
    with pytest.raises(core.K.SkillFail) as e:
        sup._rcmd("/api/arm/a/reset_fault")
    assert e.value.code == "SUSPENDED_DURING_RECOVERY"


# ------------------------------------------------------------------ monitors
def test_stale_sensors_suspend_the_cell(sup):
    sup.tick()
    assert sup.mode == core.AUTO
    sup.adapter._io_t = time.monotonic() - 61
    sup.tick()
    assert sup.mode == core.SUSPENDED_MODE and sup.suspend_reason["reason"] == "SENSORS_STALE"


def test_an_arm_driven_past_the_supervisor_suspends_the_cell(make):
    sup = make()
    sup.adapter.poll_events_once()
    sup.tick()
    assert sup.mode == core.AUTO                                 # nothing has happened yet
    status, _ = make.api.handle("POST", "/api/arm/b/move_joint", {"joints_deg": [25, 10, -10, 0, -80, 0], "speed": 0.3})
    assert status == 200
    sup.adapter.poll_events_once()
    sup.tick()
    assert sup.suspend_reason["reason"] == "BYPASS" and sup.metrics["bypasses"] >= 1


def test_the_supervisors_own_command_is_not_a_bypass(sup):
    sup.adapter.cmd("/api/arm/b/move_joint", joints_deg=[25, 10, -10, 0, -80, 0], speed=0.3)
    sup.adapter.poll_events_once()
    sup.tick()
    assert sup.mode == core.AUTO and sup.metrics["bypasses"] == 0


def test_lost_controller_events_suspend_the_cell(sup):
    sup.adapter.inject_event_gap(1)
    sup.adapter.cmd("/api/arm/b/stop")
    sup.adapter.cmd("/api/arm/a/stop")
    sup.adapter.poll_events_once()
    sup.tick()
    assert sup.suspend_reason["reason"] == "EVENT_GAP" and sup.metrics["event_gaps"] == 1


def test_a_broken_invariant_suspends_the_cell(sup):
    sup.net.put("PART@table_b", dict(at(sup, "PART@table_a")[0]))            # the bar twice
    bad = sup.net.check_invariants()
    assert bad
    sup._check_inv(bad, "test")
    assert sup.suspend_reason["reason"] == "INVARIANT_VIOLATED" and sup.metrics["invariant_violations"] == 1


# ------------------------------------------------------------------ the operator, recipes, the saved ledger
def test_operator_confirm(sup):
    assert sup.operator_confirm("ghost", "PART@table_b")["reason"] == "NO_SUCH_PART_TOKEN"
    r = sup.propose(PICK)
    sup._finish_fail(sup.runs[r["run"]], "GRASP_NOT_VERIFIED", {})
    assert sup.operator_confirm("bar", "PART@table_b")["ok"]
    tok = at(sup, "PART@table_b")[0]
    assert tok["status"] == "verified" and tok["evidence"] == {"source": "operator"}
    assert not at(sup, "FREE@table_b") and not sup.net.check_invariants()


def test_a_recipe_of_another_scene_is_refused(sup):
    with pytest.raises(ValueError, match="SCENE_MISMATCH"):
        sup.load("s4_seal")
    with pytest.raises(KeyError):
        sup.load("no_such_recipe")


def test_a_restart_resumes_from_the_saved_ledger_and_job(make):
    sup = make("cell:default")
    assert sup.set_goal(job="s2")["ok"]
    sup._persist()
    again = make("cell:default")
    assert again.goal and again.goal.name == sup.goal.name
    assert again.events[0]["world"] == "ledger"
    assert at(again, "PART@table_a")[0]["part"] == "bar"
    assert at(again, "PART@table_a")[0]["status"] == "verified"  # from the sensors, not from the file


def test_a_restart_inside_a_zone_keeps_the_zone_locked(make, monkeypatch):
    make()._persist()
    real = core.kin.points
    monkeypatch.setattr(core.kin, "points", lambda a, q: [(0.0, -0.55, 1.0)] if a == "b" else real(a, q))
    sup = make()
    assert sup._zones_held("b") == {"H"} and not at(sup, "ZONE_H:free")
    assert sup.fsm["b"].state == F.FAULT and sup.fsm["a"].state == F.IDLE
    assert "EVT_RESTART_IN_ZONE" in events(sup)


def test_the_page_view_is_complete(make):
    v = make("cell:default").view()
    assert v["mode"] == core.AUTO and v["scene"] == "default" and "s2" in v["jobs"]
