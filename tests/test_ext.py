"""Extensions (dhawan/testing, docs/EXTENSIONS.md): presence sensors, the suction cup, valve lag, sensor noise.
Same style as test_sim.py: everything through the API, assertions about what the physics does.
Run: python -m pytest tests -q"""
import numpy as np
import pytest

from twoarm.api import Api
from twoarm.reality import Reality
from twoarm.sim import Sim

CUP_DOWN = 0.833            # tcp height that puts the extended cup 2 mm into the bar's top face on table A


def make(reality=None):
    sim = Sim(realtime=False, reality=reality)
    sim.start()
    return sim, Api(sim)


@pytest.fixture()
def api():
    sim, a = make()
    yield a
    sim.stop_thread()


def ok(api, path, **body):
    status, r = api.handle("POST", path, body)
    assert status == 200, r
    return r


def io(api):
    return api.handle("GET", "/api/io")[1]


def fit(api, arm, tool):
    ok(api, "/api/inject", kind="fit_tool", arm=arm, tool=tool)      # an operator's manual change (tests only)


def suck_bar(api, x=-0.95):
    fit(api, "a", "vacuum")
    ok(api, "/api/arm/a/vacuum", action="extend")
    ok(api, "/api/arm/a/move_pose", pos=[x, 1.0, 1.0], tool_down=0, wait=True)
    ok(api, "/api/arm/a/move_line", pos=[x, 1.0, CUP_DOWN], speed=0.1, wait=True)
    ok(api, "/api/arm/a/vacuum", action="on")
    ok(api, "/api/wait")
    ok(api, "/api/arm/a/payload", mass=3.4)


def test_presence_sensors_see_the_layout_and_follow_a_part(api):
    on = {k for k, v in io(api)["presence"].items() if v}
    assert on == {"table_a", "stand_1_l", "stand_1_r"}            # bar on table A, beam across stand pair 1
    suck_bar(api)
    ok(api, "/api/arm/a/move_line", pos=[-0.95, 1.0, 1.0], wait=True)
    assert not io(api)["presence"]["table_a"]


def test_a_sealed_cup_holds_the_bar_and_the_wrist_weighs_it(api):
    suck_bar(api)
    v = io(api)["vacuum"]["a"]
    assert v["vacuum_on"] and v["pressure_bar"] < -0.7 and v["cup_extended"]
    ok(api, "/api/arm/a/move_line", pos=[-0.95, 1.0, 1.1], speed=0.4, wait=True)
    st = api.state()
    assert st["parts"]["bar"]["held_by"] == ["a"] and abs(st["parts"]["bar"]["pose"]["pos"][2] - (1.1 - 0.035 - 0.025)) < 0.01
    assert abs(st["arms"]["a"]["load_kg"] - 5.4) < 0.4             # 3.4 kg bar + 2 kg gripper


def test_a_leak_drops_the_part(api):
    suck_bar(api)
    ok(api, "/api/arm/a/move_line", pos=[-0.95, 1.0, 1.1], speed=0.4, wait=True)
    ok(api, "/api/inject", kind="vacuum_leak", arm="a", fraction=0.85)
    ok(api, "/api/wait", timeout=10)
    assert io(api)["vacuum"]["a"]["pressure_bar"] > -0.2
    assert api.state()["parts"]["bar"]["held_by"] == []


def test_one_cup_off_the_centre_of_mass_peels(api):
    suck_bar(api, x=-1.10)                                         # 150 mm from the bar's centre: 5 N.m on the lip
    ok(api, "/api/arm/a/move_line", pos=[-1.10, 1.0, 1.0], speed=0.2, wait=True)
    assert api.state()["parts"]["bar"]["held_by"] == []
    ev = api.handle("GET", "/api/events", None, {"since": "0"})[1]["events"]
    assert any(e["event"] == "suction_lost" and e["why"].startswith("peeled") for e in ev)


def test_the_cup_cannot_hold_the_beam(api):
    fit(api, "a", "vacuum")
    ok(api, "/api/arm/a/vacuum", action="extend")
    ok(api, "/api/arm/a/move_pose", pos=[0.0, 0.55, 1.0], tool_down=0, wait=True)
    ok(api, "/api/arm/a/move_line", pos=[0.0, 0.55, 0.78 + 0.035 - 0.002], speed=0.1, wait=True)
    ok(api, "/api/arm/a/vacuum", action="on")
    ok(api, "/api/wait")
    ok(api, "/api/arm/a/move_line", pos=[0.0, 0.55, 0.95], speed=0.1, wait=True)
    assert api.state()["parts"]["beam"]["held_by"] == []          # 203 N against a 120 N cup


def test_valve_lag_delays_the_jaws_and_noise_moves_the_readings():
    sim, api = make(Reality.sample(1, only=["valve", "noise"]))
    try:
        lag = sim.reality.valve_s["a"]
        assert 0.03 <= lag <= 0.08
        t0 = api.state()["t"]
        r = ok(api, "/api/arm/a/gripper", action="close")
        assert r["duration"] >= 0.9 * lag
        assert api.state()["arms"]["a"]["gripper"]["target"] == 0.1          # not reached the jaws yet
        ok(api, "/api/wait")
        assert api.state()["t"] - t0 >= 0.9 * lag
        w = [api.state()["arms"]["a"]["wrist"]["force"][2] for _ in range(1)]
        ok(api, "/api/arm/a/move_line", pos=[-0.3, 0.0, 1.2], speed=0.2, wait=True)
        w.append(api.state()["arms"]["a"]["wrist"]["force"][2])
        assert w[0] != w[1]
    finally:
        sim.stop_thread()


def test_a_tool_change_at_the_rack(api):
    docks = io(api)["tooling"]["docks"]
    status, r = api.handle("POST", "/api/arm/a/tool", {"action": "release", "slot": "rack_a/2"})
    assert status == 409 and r["error"] == "not_docked"
    d1, d0 = docks["rack_a/2"], docks["rack_a/0"]
    ok(api, "/api/arm/a/move_pose", pos=[d1[0], d1[1], d1[2] + 0.15], tool_down=0, wait=True)
    ok(api, "/api/arm/a/move_line", pos=d1, tool_down=0, speed=0.1, wait=True)
    ok(api, "/api/arm/a/tool", action="release", slot="rack_a/2", wait=True)
    assert io(api)["tooling"]["fitted"]["a"] is None and io(api)["tooling"]["slots"]["rack_a/2"] == "pneumatic"
    assert api.handle("POST", "/api/arm/a/gripper", {"action": "close"})[1]["error"] == "no_jaws"
    ok(api, "/api/arm/a/move_line", pos=[d0[0], d0[1], d0[2] + 0.15], tool_down=0, speed=0.2, wait=True)
    ok(api, "/api/arm/a/move_line", pos=d0, tool_down=0, speed=0.1, wait=True)
    ok(api, "/api/arm/a/tool", action="lock", slot="rack_a/0", wait=True)
    assert io(api)["tooling"]["fitted"]["a"] == "vacuum"
    ok(api, "/api/arm/a/vacuum", action="extend", wait=True)


def test_an_ideal_world_has_no_lag_and_no_noise(api):
    r = ok(api, "/api/arm/a/gripper", action="close")
    assert api.state()["arms"]["a"]["gripper"]["target"] == 0.0 and r["duration"] == pytest.approx(0.1 / 0.15, abs=0.01)
    assert io(api)["vacuum"]["a"]["pressure_bar"] == 0.0 and io(api)["tooling"]["fitted"] == {"a": "pneumatic", "b": "pneumatic"}
    assert np.isclose(api.state()["arms"]["a"]["wrist"]["force"][0], 0.0, atol=0.05)


def test_pneumatic_jaws_through_fanuc_style_signals(api):
    sig = lambda: io(api)["signals"]["a"]
    assert sig()["RI"]["RI[1]"] and not sig()["RI"]["RI[3]"]                 # open, nothing gripped
    status, r = api.handle("POST", "/api/arm/a/gripper", {"width": 0.06})
    assert status == 409 and r["error"] == "no_proportional"                # on/off valves: no width control
    ok(api, "/api/arm/a/move_pose", pos=[-1.10, 1.0, 0.95], tool_down=0, wait=True)
    ok(api, "/api/arm/a/move_line", pos=[-1.10, 1.0, 0.775], wait=True)
    ok(api, "/api/arm/a/io", set={"AO[1]": 6.0, "RO[1]": True})             # close at full pressure
    ok(api, "/api/wait")
    s = sig()
    assert s["RO"]["RO[1]"] and s["RI"]["RI[3]"] and not s["RI"]["RI[2]"] and not s["RI"]["RI[1]"]
    assert api.state()["parts"]["bar"]["held_by"] == ["a"]
    ok(api, "/api/arm/a/io", set={"RO[2]": True})                           # open
    ok(api, "/api/wait")
    assert sig()["RI"]["RI[1]"] and not sig()["RI"]["RI[3]"]


def test_the_combined_tool_is_still_a_configuration(api):
    fit(api, "a", "combo")
    ok(api, "/api/arm/a/gripper", width=0.06)                               # servo jaws: width control
    ok(api, "/api/arm/a/vacuum", action="extend", wait=True)                # and the cup on its slide
    assert io(api)["vacuum"]["a"]["cup_extended"]
