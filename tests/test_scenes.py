"""Derived scenes (extension, docs/EXTENSIONS.md): s3_sort (belt, feeder, camera, bins) and s4_process (tray,
dispensing). Each test builds its scene and puts the default back afterwards."""
import pytest

from twoarm import scenes
from twoarm.api import Api
from twoarm.reality import Reality
from twoarm.sim import Sim


def make(scene, reality=None):
    scenes.use(scene)
    sim = Sim(realtime=False, reality=reality() if callable(reality) else reality)
    sim.start()
    return sim, Api(sim)


@pytest.fixture(autouse=True)
def back_to_default():
    yield
    scenes.use("default")


def ok(api, path, **body):
    status, r = api.handle("POST", path, body)
    assert status == 200, r
    return r


def io(api):
    return api.handle("GET", "/api/io")[1]


def run_for(sim, seconds):
    t0 = sim.t
    sim.realtime = False
    while sim.t < t0 + seconds:
        with sim.lock:
            sim.step()


def test_the_default_scene_is_unchanged():
    sim, api = make("default")
    try:
        st = api.state()
        assert set(st["parts"]) == {"bar", "beam"} and io(api)["scene"] == "default"
        assert "conveyor" not in io(api) and "camera" not in io(api) and "dispense" not in io(api)
    finally:
        sim.stop_thread()


def test_the_belt_carries_a_part_by_friction_and_the_camera_sees_it_late():
    sim, api = make("s3_sort", lambda: Reality.sample(1, only="camera"))
    sim.stop_thread()
    try:
        ok(api, "/api/conveyor", speed=0.1, feed_one={"class": "box", "lane": "left"})
        run_for(sim, 4.0)
        st, cam = api.state(), io(api)["camera"]
        y = st["parts"]["item0"]["pose"]["pos"][1]
        assert abs(y - (1.15 - 0.1 * 3.9)) < 0.03 and st["parts"]["item0"]["resting_on"] == "table_belt"
        det = [d for d in cam["detections"] if d["class"] == "box"]
        assert det and abs(det[0]["pos"][1] - y) < 0.03                       # 120 ms late at 0.1 m/s: ~12 mm behind
        assert cam["t_capture"] <= st["t"] - 0.1
        run_for(sim, 26.0)
        assert io(api)["presence"]["bin_end"]                                   # off the end, into the catch bin
    finally:
        pass


def test_a_held_tray_takes_a_bead_and_a_pressure_drop_stops_it():
    sim, api = make("s4_process")
    try:
        ok(api, "/api/arm/a/gripper", action="open")
        ok(api, "/api/arm/a/move_pose", pos=[-1.0, 1.0, 1.1], tool_down=0, wait=True)
        ok(api, "/api/arm/a/move_line", pos=[-1.0, 1.0, 0.82], speed=0.2, wait=True)
        ok(api, "/api/arm/a/gripper", action="close")
        ok(api, "/api/wait")
        ok(api, "/api/arm/a/payload", mass=12.0)
        ok(api, "/api/arm/a/move_line", pos=[-1.0, 1.0, 1.1], speed=0.2, wait=True)
        ok(api, "/api/arm/a/move_pose", pos=[0.0, 0.0, 1.055], tool_down=0, speed=0.4, wait=True)
        assert api.state()["parts"]["tray"]["held_by"] == ["a"]
        z = 1.015 + 0.006 + 0.035
        ok(api, "/api/arm/b/vacuum", action="extend")
        ok(api, "/api/arm/b/move_pose", pos=[0.185, -0.12, z + 0.05], tool_down=0, wait=True)
        ok(api, "/api/arm/b/move_line", pos=[0.185, -0.12, z], speed=0.05, wait=True)
        assert 4.0 < io(api)["dispense"]["b"]["standoff_mm"] < 8.0
        ok(api, "/api/arm/b/dispense", action="on")
        ok(api, "/api/wait")
        assert io(api)["dispense"]["b"]["pressure_bar"] > 3.5
        ok(api, "/api/arm/b/move_line", pos=[0.185, 0.0, z], speed=0.04, wait=True)
        half = io(api)["dispense"]["bead_len_m"]
        assert 0.10 < half < 0.13
        ok(api, "/api/inject", kind="dispense_pressure_drop", arm="b", to_bar=1.0)
        ok(api, "/api/wait")
        ok(api, "/api/arm/b/move_line", pos=[0.185, 0.12, z], speed=0.04, wait=True)
        assert io(api)["dispense"]["bead_len_m"] < half + 0.01                 # no bead without pressure
        assert api.state()["arms"]["a"]["fault"] is None
    finally:
        sim.stop_thread()
