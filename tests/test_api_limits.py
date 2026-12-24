"""Impossible values are refused, and a refused request changes nothing. Run: python -m pytest tests -q"""
import math

import numpy as np
import pytest

from twoarm import sim as sim_module
from twoarm.api import Api
from twoarm.sim import Sim

NAN, INF = float("nan"), float("inf")
JOINTS = [0.3, 0, 0, 0, -1.570796, 0]
POSE = {"pos": [-0.3, 0.2, 1.0], "tool_down": 0}


@pytest.fixture()
def api():
    sim = Sim(realtime=False)          # no thread: nothing moves unless a test steps it, so states can be compared
    return Api(sim)


def snapshot(api):
    """Everything a command can change: the reported state, plus what the controller and the model hold."""
    s = api.sim
    return (api.state(), s.m.actuator_forcerange.tolist(), s.mc.body_mass.tolist(),
            s.gp.tolist(), s.gd.tolist(), s.gi.tolist(), s.integ.tolist(), s.q_des.tolist(),
            [(a.grip_cmd, a.grip_force, a.payload, a.soft, len(a.buf), a.next_id) for a in s.arms.values()])


def refused(api, path, body, status, field):
    before = snapshot(api)
    got, r = api.handle("POST", path, body)
    assert got == status, r
    assert r["ok"] is False and r["error"] == ("out_of_range" if status == 422 else "bad_request"), r
    assert f'"{field}"' in r["message"], r
    assert snapshot(api) == before


CASES = [
    ("b/gripper", {"width": NAN}, 400, "width"),
    ("b/payload", {"mass": NAN}, 400, "mass"),
    ("a/gripper", {"width": -5}, 422, "width"),
    ("a/gripper", {"width": 9}, 422, "width"),
    ("a/gripper", {"width": 0.05, "force": -100}, 422, "force"),
    ("a/gripper", {"width": 0.05, "force": 501}, 422, "force"),
    ("a/gripper", {"width": 0.05, "force": INF}, 400, "force"),
    ("a/gripper", {"width": "wide", "force": 100}, 400, "width"),
    ("a/gripper", {"width": 10 ** 400}, 400, "width"),
    ("a/gripper", {"action": "open", "width": NAN}, 400, "width"),
    ("a/payload", {"mass": -50}, 422, "mass"),
    ("a/payload", {"mass": 1e9}, 422, "mass"),
    ("a/payload", {"mass": None}, 400, "mass"),
    ("a/soft_float", {"enabled": True, "stiffness": -3}, 422, "stiffness"),
    ("a/soft_float", {"enabled": True, "stiffness": 2}, 422, "stiffness"),
    ("a/soft_float", {"enabled": True, "stiffness": NAN}, 400, "stiffness"),
    ("a/soft_float", {"enabled": False, "stiffness": -3}, 422, "stiffness"),
]
for _path, _body in [("a/move_joint", {"joints": JOINTS}), ("a/move_pose", POSE)]:
    CASES += [(_path, {**_body, "speed": v}, s, "speed") for v, s in [(-1, 422), (0, 422), (50, 422), (NAN, 400), (None, 400)]]
CASES += [("a/move_line", {**POSE, "speed": v}, s, "speed") for v, s in [(-1, 422), (0, 422), (50, 422), (NAN, 400), (INF, 400)]]


@pytest.mark.parametrize("path,body,status,field", CASES)
def test_an_impossible_value_is_refused_and_changes_nothing(api, path, body, status, field):
    refused(api, f"/api/arm/{path}", body, status, field)


@pytest.mark.parametrize("speed,status", [(-1, 422), (0, 422), (50, 422), (NAN, 400)])
def test_together_move_refuses_an_impossible_speed(api, speed, status):
    refused(api, "/api/together/move", {"a": {"joints": JOINTS}, "speed": speed}, status, "speed")


@pytest.mark.parametrize("speed,status", [(-1, 422), (3, 422), (NAN, 400)])
def test_together_line_move_refuses_an_impossible_line_speed(api, speed, status):
    refused(api, "/api/together/move", {"a": {"type": "line", **POSE, "speed": speed}}, status, "speed")


@pytest.mark.parametrize("speed,status", [(-1, 422), (3, 422), (NAN, 400)])
def test_move_part_refuses_an_impossible_speed(api, speed, status):
    beam, tcp = api.sim.parts["beam"], api.sim.arms["a"].tcp_world()
    beam["held"], beam["rel"], beam["T"] = ["a"], {"a": np.eye(4)}, tcp       # as if arm a held it at its tcp
    body = {"part": "beam", "pos": (tcp[:3, 3] - [0, 0, 0.05]).tolist(), "check": False}
    refused(api, "/api/together/move_part", {**body, "speed": speed}, status, "speed")
    assert api.handle("POST", "/api/together/move_part", {**body, "speed": 0.2})[0] == 200    # only the speed was wrong


@pytest.mark.parametrize("path,body", [
    ("gripper", {"width": 0}), ("gripper", {"width": 0.12, "force": 1}), ("gripper", {"action": "close", "force": 500}),
    ("payload", {"mass": 0}), ("payload", {"mass": 100}),
    ("soft_float", {"enabled": True, "stiffness": 0.01}), ("soft_float", {"enabled": True, "stiffness": 1}),
    ("move_joint", {"joints": JOINTS, "speed": 1}), ("move_joint", {"joints": JOINTS, "speed": 0.005}),
    ("move_line", {**POSE, "speed": 2.0}),
])
def test_the_ends_of_each_range_are_accepted(api, path, body):
    status, r = api.handle("POST", f"/api/arm/a/{path}", {**body, "check": False})
    assert status == 200, r


def test_a_nan_width_does_not_disturb_the_simulation(api):
    api.handle("POST", "/api/arm/b/gripper", {"width": NAN})
    for _ in range(100):
        api.sim.step()
    b = api.state()["arms"]["b"]
    assert b["fault"] is None and math.isfinite(b["gripper"]["target"])


WAITING = [("/api/arm/a/move_joint", {"joints": JOINTS}), ("/api/arm/a/move_pose", POSE), ("/api/arm/a/move_line", POSE),
           ("/api/arm/a/gripper", {"action": "close", "force": 100}), ("/api/together/move", {"a": {"joints": JOINTS}}),
           ("/api/together/move_part", None), ("/api/wait", {})]


@pytest.mark.parametrize("timeout,status", [("abc", 400), (None, 400), (NAN, 400), (INF, 400), (-1, 422)])
@pytest.mark.parametrize("path,body", WAITING)
def test_a_bad_timeout_is_refused_before_anything_starts(api, monkeypatch, path, body, timeout, status):
    monkeypatch.setattr(api.sim, "wait", lambda *a, **k: {"ok": True})   # no thread here: a real wait could never end
    if body is None:
        beam, tcp = api.sim.parts["beam"], api.sim.arms["a"].tcp_world()
        beam["held"], beam["rel"], beam["T"] = ["a"], {"a": np.eye(4)}, tcp   # as if arm a held it at its tcp
        body = {"part": "beam", "pos": (tcp[:3, 3] - [0, 0, 0.05]).tolist()}
    refused(api, path, {**body, "wait": True, "timeout": timeout, "check": False}, status, "timeout")


# ------------------------------------------------------------------ a line so slow that it would last more than 600 s
LINE_MOVES = ["move_line", "together", "move_part"]


def line_move(api, kind, distance, check=False):
    """The request for a line `distance` m straight down with arm a's tcp, or with the part it holds there."""
    tcp = api.sim.arms["a"].tcp_world()
    pose = {"pos": (tcp[:3, 3] - [0, 0, distance]).tolist(), "tool_down": 0}
    if kind == "move_line":
        return "/api/arm/a/move_line", lambda speed: {**pose, "speed": speed, "check": check}
    if kind == "together":
        return "/api/together/move", lambda speed: {"a": {"type": "line", **pose, "speed": speed}, "check": check}
    beam = api.sim.parts["beam"]
    beam["held"], beam["rel"], beam["T"] = ["a"], {"a": np.eye(4)}, tcp       # as if arm a held it at its tcp
    return "/api/together/move_part", lambda speed: {"part": "beam", "pos": pose["pos"], "speed": speed, "check": check}


@pytest.fixture()
def no_long_plans(monkeypatch):
    """Fail at once, and do not use up the memory, if the rows of a plan far over the limit are about to be built."""
    build = sim_module._trapezoid

    def guarded(v, a):
        assert v > 1 / 1000, f"the rows of a plan that lasts {1 / v if v else math.inf:g} s were about to be built"
        return build(v, a)
    monkeypatch.setattr(sim_module, "_trapezoid", guarded)


@pytest.mark.parametrize("speed", [0.3 / 700, 1e-6, 5e-324])
@pytest.mark.parametrize("kind", LINE_MOVES)
def test_a_line_that_would_last_too_long_is_refused_before_it_is_planned(api, no_long_plans, kind, speed):
    path, body = line_move(api, kind, 0.3)
    refused(api, path, body(speed), 422, "speed")


def test_the_refusal_says_how_long_the_move_would_last_and_the_limit(api):
    path, body = line_move(api, "move_line", 0.3)
    _, r = api.handle("POST", path, body(0.3 / 700))
    assert "would last 700.04 s" in r["message"] and "limit is 600 s" in r["message"], r


@pytest.mark.parametrize("kind", LINE_MOVES)
def test_a_slow_short_line_and_a_line_just_inside_the_limit_still_work(api, kind):
    for distance, speed, lasts in [(0.005, 0.001, 5), (0.3, 0.3 / 590, 590)]:
        api = Api(Sim(realtime=False))
        path, body = line_move(api, kind, distance)
        status, r = api.handle("POST", path, body(speed))
        assert status == 200, r
        moves = r["moves"]["a"] if "moves" in r else r
        assert moves["duration"] == pytest.approx(lasts, abs=0.1)
