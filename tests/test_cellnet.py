"""The universal cell net (supervisor/cellnet.py), goals and their search (supervisor/goals.py), and the per-job
proofs (supervisor/analysis.py), offline: no simulator, no supervisor server."""
import pytest

from supervisor import analysis
from supervisor.cell import cellnet
from supervisor.cell import goals as G
from supervisor.recipes import REGISTRY, _register_scenes
from supervisor.cell.world import WORLDS

_register_scenes()


def net_of(scene, job=None, spec=None, parts=None):
    r = REGISTRY[f"cell:{scene}"]()
    W = WORLDS[scene]
    g = G.Goal(spec or G.job(scene, job), r, W) if (job or spec) else None
    n = G.offline_net(r, W, parts)
    if g:
        for place, tok in g.work_orders(n):
            n.put(place, tok)
    return r, g, n


def plan(r, g, n):
    P = G.Planner(r, g)
    steps, info = P.plan(P.snapshot(n)[0])
    return P, steps, info


def binding(n, st, part):
    ok, b = n.enabled(st.name, {"part": part})
    assert ok, (st.name, b)
    return {k: v for k, v in b.items() if not k.startswith("_")}


# ------------------------------------------------------------------ world analysis
def test_reach_shared_stations_zones_and_parks():
    m = cellnet.model("default")
    assert "table_a" in m.reach["a"] and "table_a" not in m.reach["b"]      # no arm reaches both tables
    assert "table_b" in m.reach["b"] and "table_b" not in m.reach["a"]
    assert sorted(m.shared) == ["stand_1", "stand_2"]
    assert set(m.zones) == {"STAND1", "STAND2"}
    for a, p in m.parks.items():                                           # every park outside every zone
        assert not any(cellnet.kin.in_box(p, box) for box in m.zones.values())
    assert "a" in m.park_derived                                           # the given park of A is inside STAND1
    seal = cellnet.model("s4_process").zones["SEAL"]                       # the process zone: on B's side of the tray
    assert seal["x"] == [0.1, 0.5]


def test_every_hand_written_transition_has_a_generated_counterpart():
    for scene in WORLDS:
        for name, v in cellnet.compare(scene)["recipes"].items():
            assert v["missing"] == [], (scene, name, v)


def test_grasp_feasibility_from_the_catalogue():
    bar, beam = [t for _, t in WORLDS["default"].nominal()]
    assert cellnet.grasp_ok(bar, ["a"], "jaws") and cellnet.grasp_ok(bar, ["a"], "cup")
    assert not cellnet.grasp_ok(beam, ["a"], "jaws")                       # 20.7 kg: two arms
    assert cellnet.grasp_ok(beam, ["a", "b"], "jaws") and not cellnet.grasp_ok(bar, ["a", "b"], "jaws")   # 0.5 m: too short
    tray = WORLDS["s4_process"].nominal()[0][1]
    assert cellnet.grasp_ok(tray, ["a"], "jaws") and not cellnet.grasp_ok(tray, ["a"], "cup")             # 12 kg, a handle


# ------------------------------------------------------------------ the planner
def test_the_planner_finds_the_hand_over_and_the_two_arm_carry():
    _, steps, _ = plan(*net_of("default", "s2"))
    assert [s["transition"] for s in steps] == ["A_PICK_table_a", "A_PLACE_stand_2", "B_PICK_stand_2", "B_PLACE_table_b"]
    _, steps, _ = plan(*net_of("default", "s1"))
    assert [s["skill"] for s in steps] == ["SYNC_GRASP", "SYNC_CARRY", "SYNC_RELEASE"]
    _, steps, _ = plan(*net_of("default", "s1s2"))
    assert [s["part"] for s in steps] == ["bar"] * 4 + ["beam"] * 3          # the order: the bar first


def test_process_steps_are_work_orders_and_get_planned():
    r, g, n = net_of("s4_process", "seal")
    assert len(n.places["SEAM_TODO"]) == 4
    _, steps, _ = plan(r, g, n)
    skills = [s["skill"] for s in steps]
    assert skills.count("DISPENSE") == 4 and skills.count("INDEX") == 3 and skills[-1] == "PLACE"


def test_a_finished_part_is_moved_out_of_the_way_when_another_part_needs_its_station():
    spec = {"name": "detour", "parts": {"bar": {"to": "table_b", "via": ["stand_2", "stand_1"]}, "beam": {"to": "stand_1"}}}
    _, steps, _ = plan(*net_of("default", spec=spec))
    beam = [s["transition"] for s in steps if s["part"] == "beam"]
    assert beam[:3] == ["SYNC_GRASP_stand_1", "SYNC_CARRY_stand_1_stand_2", "SYNC_RELEASE_stand_2"]
    assert beam[-1] == "SYNC_RELEASE_stand_1"                              # and back where it belongs


# ------------------------------------------------------------------ job guards and the look-ahead
def test_job_guards():
    r, g, n = net_of("default", "s1s2")
    sk = {st.name: st for st in r.skills}
    assert g.guard(n, sk["SYNC_GRASP_stand_1"], binding(n, sk["SYNC_GRASP_stand_1"], "beam"))[0] == "GOAL_ORDER"
    r, g, n = net_of("default", "s2")
    sk = {st.name: st for st in r.skills}
    assert g.guard(n, sk["SYNC_GRASP_stand_1"], binding(n, sk["SYNC_GRASP_stand_1"], "beam"))[0] == "GOAL_NOT_IN_JOB"
    # B holds the bar that never passed stand 2: putting it on table B is VIA_INCOMPLETE
    bar = dict(n.places["PART@table_a"][0], grasp={"arm": "b", "tool": "jaws"})
    n.places["PART@table_a"].clear()
    n.put("HELD@b", bar)
    assert g.guard(n, sk["B_PLACE_table_b"], binding(n, sk["B_PLACE_table_b"], "bar"))[0] == "VIA_INCOMPLETE"
    assert g.guard(n, sk["B_PLACE_stand_2"], binding(n, sk["B_PLACE_stand_2"], "bar")) is None


def test_process_incomplete_and_a_finished_part_stays():
    r, g, n = net_of("s4_process", "seal")
    sk = {st.name: st for st in r.skills}
    tray = dict(n.places["PART@table_a"].pop(), side=1)
    n.put("PRESENTED", tray)
    st = sk["A_PLACE_table_out_FROM_SEAL"]
    assert g.guard(n, st, binding(n, st, "tray"))[0] == "PROCESS_INCOMPLETE"
    r, g, n = net_of("default", spec={"name": "x", "parts": {"bar": {"to": "table_a"}}})
    sk = {st.name: st for st in r.skills}
    assert g.done(n)
    assert g.guard(n, sk["A_PICK_table_a"], binding(n, sk["A_PICK_table_a"], "bar"))[0] == "GOAL_PART_DONE"


def test_dead_end_look_ahead_on_a_one_way_station():
    box = {"kind": "part", "part": "p1", "cls": "box", "sku": "BOX-100", "mass": 0.9, "size": [0.1, 0.1, 0.08],
           "pos": [0, 0, 1], "status": "verified", "grasp": {"arm": "a", "tool": "vacuum"}}
    r, g, n = net_of("s3_sort", "sort", parts=[("HELD@a", box)])
    P = G.Planner(r, g)
    assert P.lookahead(n, P.by_name["A_PLACE_bin_a2"], {"part": "p1"})[0] == "GOAL_DEAD_END"
    assert P.lookahead(n, P.by_name["A_PLACE_bin_a1"], {"part": "p1"}) is None


def test_a_goal_out_of_reach_is_detected():
    r, g, n = net_of("default", spec={"name": "x", "parts": {"bar": {"to": "table_b", "via": ["stand_2"]}}})
    beam = n.places["PART@stand_1"].pop()                                   # the beam (not in this job) on stand 2
    n.places["FREE@stand_2"].clear()
    n.put("FREE@stand_1", {"kind": "station", "station": "stand_1"})
    n.put("PART@stand_2", beam)
    _, steps, info = plan(r, g, n)
    assert steps is None and info.get("exhausted")
    with pytest.raises(G.GoalError):
        G.Goal({"name": "x", "parts": {"bar": {"to": "bin_end"}}}, r, WORLDS["default"])      # no such station here


# ------------------------------------------------------------------ the proofs
@pytest.mark.parametrize("scene,job", [("default", "s2"), ("s4_process", "seal"), ("s3_sort", "sort")])
def test_the_cell_net_is_proved_for_its_jobs(scene, job):
    res = analysis.check_cell(scene, job)
    assert res["proved"], {k: res[k] for k in ("states", "traps", "trap_examples", "invariant_violations", "cut_off")}


# ------------------------------------------------------------------ S4: who holds and who processes is derived
def test_process_roles_come_from_reach_grip_and_tools():
    pr = cellnet.model("s4_process").process["seal"]
    assert pr["roles"] == [("a", "b")]                                     # A has no nozzle: B seals, A holds
    assert "nozzle" in pr["roles_why"]["a:processor"]
    import dataclasses
    W2 = dataclasses.replace(WORLDS["s4_process"], tools={"fitted": {"a": "pneumatic", "b": "dispenser"},
                                                          "rack": {"a": ["vacuum", "dispenser"], "b": ["pneumatic"]}})
    m2 = cellnet.CellModel(W2)
    assert sorted(m2.process["seal"]["roles"]) == [("a", "b"), ("b", "a")]  # A could seal too: both ways generated
    r2 = cellnet.generate("s4_process", W2)
    names = {st.name for st in r2.skills}
    assert {"B_DISPENSE_FOR_A", "A_DISPENSE_FOR_B", "A_INDEX", "B_INDEX"} <= names
    g = G.Goal(G.job("s4_process", "seal"), r2, W2)
    n = G.offline_net(r2, W2)
    for place, tok in g.work_orders(n):
        n.put(place, tok)
    steps, _ = G.Planner(r2, g).plan(G.Planner(r2, g).snapshot(n)[0])
    assert steps[1]["transition"] == "A_PRESENT"                           # B reaches no table: the planner picks A
    assert {s["transition"] for s in steps if s["skill"] == "DISPENSE"} == {"B_DISPENSE_FOR_A"}


# ------------------------------------------------------------------ S3: which arm takes a part, and its bin
class _Sup:
    def __init__(self, r, n, g=None):
        self.recipe, self.net, self.goal = r, n, g

    def now(self):
        return 0.0


def _belt_part(pid, cls, x, y):
    from supervisor.cell.world import CATALOG, SKU_OF_CLASS
    sku = SKU_OF_CLASS[cls]
    return {"kind": "part", "part": pid, "sku": sku, "cls": cls, "mass": CATALOG[sku]["mass"],
            "size": list(CATALOG[sku]["size"]), "pos": [x, y, 0.79], "pos0": [x, y, 0.79], "s0": 0.0,
            "n_seen": 3, "status": "verified", "grasp": None}


def _s3(spec=None, parts=()):
    r = REGISTRY["cell:s3_sort"]()
    W = WORLDS["s3_sort"]
    g = G.Goal(spec or G.job("s3_sort", "sort"), r, W)
    n = G.offline_net(r, W, list(parts))
    return r, g, n, _Sup(r, n, g)


CONV = {"speed": 0.06, "encoder_s": 0.0}


def _queued(n, arm):
    return [(t["part"], t["target_bin"]) for t in n.places.get(f"QUEUE@{arm}", [])]


def test_belt_windows_come_from_reach():
    w = cellnet.model("s3_sort").belt["window"]
    assert w["a"][0] < -0.8 and w["a"][1] > 0.8                           # wider than the scene's -0.55..0.65


def test_a_belt_part_goes_to_whichever_arm_is_free():
    r, g, n, sup = _s3(parts=[("BELT", _belt_part("p1", "box", -0.09, 0.5)), ("BELT", _belt_part("p2", "box", -0.09, 0.9))])
    cellnet.belt_allocate(sup, CONV, 0.0)
    assert _queued(n, "a") == [("p1", "bin_a1")]                           # the nearer arm takes the downstream part
    assert _queued(n, "b") == [("p2", "bin_b1")]                           # A is taken: B takes A's lane's next part


def test_the_bin_comes_from_the_jobs_rule():
    spec = {"name": "x", "rules": {"sort": {"box": ["bin_b1"], "flat": ["bin_a2"]}}}
    r, g, n, sup = _s3(spec, parts=[("BELT", _belt_part("p1", "box", -0.09, 0.5)), ("BELT", _belt_part("p2", "flat", 0.09, 0.6))])
    cellnet.belt_allocate(sup, CONV, 0.0)
    assert _queued(n, "b") == [("p1", "bin_b1")]                           # only B reaches the bin the rule allows
    assert _queued(n, "a") == [("p2", "bin_a2")]
    with pytest.raises(G.GoalError) as e:
        _s3({"name": "x", "rules": {"sort": {"box": ["bin_end"]}}})
    assert e.value.reason == "GOAL_UNREACHABLE"


def test_a_queued_part_goes_back_when_its_arm_faults():
    r, g, n, sup = _s3(parts=[("QUEUE@a", {**_belt_part("p1", "box", -0.09, 0.5), "lane_arm": "a", "target_bin": "bin_a1"})])
    n.places["FAULT@a"] = n.places.pop("READY@a")
    cellnet.belt_allocate(sup, CONV, 0.0)
    assert _queued(n, "a") == [] and _queued(n, "b") == [("p1", "bin_b1")]


# ------------------------------------------------------------------ skill registration (registry.py)
HIGH_PLACE = {"name": "A_PLACE_TABLE_A_HIGH", "arm": "a", "skill": "PLACE", "from": "HELD@a", "to": "PART@table_a",
              "steps": [["pose", "a", {"at": "target", "dz": 0.45}, 0, 0.5], ["line", "a", {"at": "target", "dz": 0.004}, 0, 0.12],
                        ["phase", "ACTION"], ["custody", "a", None], ["grip", "a", "open", None], ["phase", "VERIFY"],
                        ["verify_release", "a"], ["payload", "a", 0], ["verify_presence", "table_a", True],
                        ["phase", "RETREAT"], ["line", "a", {"at": "target", "dz": 0.3}, 0, 0.3]]}


@pytest.mark.parametrize("change,reason", [
    ({"arm": "b", "from": "HELD@b"}, "NOT_REACHED"),                       # B does not reach table A
    ({"steps": [s for s in HIGH_PLACE["steps"] if s[0] != "verify_presence"]}, "VERIFY_MISSING"),
    ({"steps": HIGH_PLACE["steps"] + [["pose", "b", [0, 0, 1.2], 0, 0.5]]}, "OTHER_ARM"),
    ({"steps": [["pose", "a", [3.0, 0, 1.0], 0, 0.5]] + HIGH_PLACE["steps"]}, "UNREACHABLE"),
    ({"steps": [["reset_cell"]]}, "UNKNOWN_STEP"),
    ({"from": "PART@table_b", "to": "HELD@a", "tool": "jaws"}, "NOT_REACHED"),
])
def test_registration_refuses_a_skill_that_cannot_be_checked(change, reason):
    from supervisor.cell import registry
    with pytest.raises(registry.RegistrationError) as e:
        registry.register("default", {**HIGH_PLACE, **change}, jobs=["restore"], persist=False)
    assert e.value.reason == reason


def test_a_registered_skill_is_proved_and_joins_the_net():
    from supervisor.cell import registry
    rep = registry.register("default", HIGH_PLACE, jobs=["s2", "restore"], persist=False)
    assert rep["ok"] and all(v["proved"] for v in rep["proofs"].values())
    r = cellnet.generate("default", extra=[HIGH_PLACE])
    st = next(s for s in r.skills if s.name == "A_PLACE_TABLE_A_HIGH")
    assert [a.place for a in st.inputs][:3] == ["READY@a", "HELD@a", "FREE@table_a"]   # the arcs are the generator's
