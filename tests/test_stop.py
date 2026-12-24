"""A stop brakes every arm along the path it was on, inside its acceleration limits, and does not fault.
Run: python -m pytest tests -q"""
import numpy as np
import pytest

from twoarm import robot as R
from twoarm.api import Api
from twoarm.reality import Reality
from twoarm.sim import DT, Sim

FAR = [1.2, -0.3, 0.4, 1.0, -0.4, 2.0]
JOINT1 = {"joints_deg": [60, 0, 0, 0, -90, 0]}
MOVES = {
    "joint": ("/api/arm/a/move_joint", {"joints": FAR}),
    "pose": ("/api/arm/a/move_pose", {"pos": [-0.3, 0.2, 1.0], "tool_down": 0}),
    "line": ("/api/arm/a/move_line", {"pos": [-0.5, 0.5, 0.9], "speed": 2.0}),
    "together": ("/api/together/move", {"a": {"joints": FAR}, "b": {"type": "line", "pos": [0.4, -0.3, 1.0], "speed": 2.0}}),
}


@pytest.fixture(scope="module", params=["ideal", "seed 1"])
def cell(request):
    """No thread: the tests step the cell, so a stop lands on an exact cycle."""
    return Api(Sim(realtime=False, reality=Reality.ideal() if request.param == "ideal" else Reality.sample(1)))


@pytest.fixture()
def api(cell):
    cell.sim.reset()
    return cell


def ok(api, path, **body):
    status, r = api.handle("POST", path, body)
    assert status == 200, r
    return r


def commands(sim):
    return np.concatenate([a.q_cmd for a in sim.arms.values()])


def step(sim, n):
    for _ in range(n):
        sim.step()


def rows(sim):
    """What both arms are going to be told, one row per cycle, from the command they have now."""
    n = max(len(a.buf) for a in sim.arms.values())
    return np.vstack([commands(sim)] + [np.concatenate([a.planned(k) for a in sim.arms.values()]) for k in range(n)])


def run_to_rest(sim, limit=1500):
    """Step until no arm moves. Returns the commands of both arms, one row per cycle, from the one they have now."""
    out = [commands(sim)]
    while any(a.status == "moving" for a in sim.arms.values()):
        sim.step()
        out.append(commands(sim))
        assert len(out) < limit, "still moving"
    return np.array(out)


def along(path, q):
    """(how far q is from the path, how many rows along it the nearest point is)."""
    p, d = path[:-1], np.diff(path, axis=0)
    s = np.clip(np.einsum("ij,ij->i", q - p, d) / np.maximum(np.einsum("ij,ij->i", d, d), 1e-30), 0, 1)
    off = np.linalg.norm(p + s[:, None] * d - q, axis=1)
    i = int(np.argmin(off))
    return off[i], i + s[i]


def acceleration(before, cmds):
    """Largest commanded acceleration as a fraction of each joint's limit, the cycle of the stop included."""
    return np.max(np.abs(np.diff(np.vstack([before, cmds]), 2, axis=0)) / DT ** 2 / np.tile(R.A_MAX, 2))


def stop_and_check(api, path="/api/stop"):
    sim = api.sim
    before = commands(sim)
    sim.step()
    left = rows(sim)
    ok(api, path)
    st = api.state()["arms"]
    assert all(st[p]["queued_moves"] == 0 for p in ("ab" if path == "/api/stop" else "a"))
    cmds = run_to_rest(sim)
    assert {p: a.fault for p, a in sim.arms.items()} == {"a": None, "b": None}
    assert acceleration(before, cmds) <= max(1.0, acceleration(before, left)) + 1e-6
    off, at = np.array([along(left, q) for q in cmds]).T           # both arms at once: off it if they fall out of step
    assert off.max() < 1e-9 and np.all(np.diff(at) > -1e-6)
    return left, cmds


@pytest.mark.parametrize("speed", [0.05, 0.1, 0.2, 0.3, 0.5, 1.0])
def test_a_stop_at_any_speed_does_not_fault(api, speed):
    ok(api, "/api/arm/a/move_joint", **JOINT1, speed=speed, check=False)
    step(api.sim, 59)
    left, cmds = stop_and_check(api, "/api/arm/a/stop")
    assert (len(cmds) - 1) * DT < 0.8 and abs(cmds[-1][0]) < np.radians(59)      # it stopped, it did not finish the move


@pytest.mark.parametrize("part", [0.03, 0.15, 0.3, 0.5, 0.7, 0.9, 0.98])
@pytest.mark.parametrize("kind", MOVES)
def test_a_stop_brakes_on_the_path_inside_the_limits(api, kind, part):
    path, body = MOVES[kind]
    ok(api, path, **body, check=False)
    step(api.sim, int(part * len(api.sim.arms["a"].buf)))
    left, cmds = stop_and_check(api)
    rest = np.nonzero(np.any(np.diff(cmds, axis=0) != 0, axis=1))[0]
    assert (rest[-1] + 1 if len(rest) else 0) * DT <= 0.6


def test_a_stop_between_two_queued_moves_rests_before_the_second(api):
    ok(api, "/api/arm/a/move_joint", **JOINT1, check=False)
    n = len(api.sim.arms["a"].buf)
    ok(api, "/api/arm/a/move_joint", joints_deg=[0, 0, 0, 0, -90, 0], check=False)
    step(api.sim, n - 20)
    _, cmds = stop_and_check(api, "/api/arm/a/stop")
    assert cmds[-1][0] == pytest.approx(np.radians(60), abs=1e-3)


def test_stopping_one_arm_leaves_the_other_moving(api):
    ok(api, "/api/together/move", a={"joints": FAR}, b={"joints_deg": [40, 20, -10, 0, -60, 0]}, check=False)
    step(api.sim, 60)
    ok(api, "/api/arm/a/stop")
    run_to_rest(api.sim)
    a, b = api.sim.arms.values()
    assert a.fault is None and b.fault is None
    assert np.max(np.abs(a.q - FAR)) > 0.1 and np.allclose(np.degrees(b.q), [40, 20, -10, 0, -60, 0], atol=0.03)


def test_stopping_again_or_at_rest_changes_nothing(api):
    ok(api, "/api/stop")
    assert np.array_equal(run_to_rest(api.sim)[-1], np.tile(R.HOME, 2))
    ok(api, "/api/arm/a/move_joint", joints=FAR, check=False)
    step(api.sim, 60)
    ok(api, "/api/stop")
    end = api.sim.arms["a"].q_end().copy()
    step(api.sim, 10)
    ok(api, "/api/stop")
    assert np.allclose(api.sim.arms["a"].q_end(), end, atol=2e-3)
    run_to_rest(api.sim)
    assert api.sim.arms["a"].fault is None


def test_a_move_sent_while_braking_starts_where_the_arm_will_rest(api):
    sim = api.sim
    a = sim.arms["a"]
    ok(api, "/api/arm/a/move_joint", joints=FAR, check=False)
    step(sim, 60)
    ok(api, "/api/arm/a/stop")
    step(sim, 5)
    assert a.status == "moving"
    rest, braking = a.q_end().copy(), len(a.buf)
    r = ok(api, "/api/arm/a/move_joint", joints=R.HOME.tolist(), check=False)
    assert r["starts_in"] == pytest.approx(braking * DT, abs=1e-3)
    step(sim, braking)
    assert np.allclose(a.q_cmd, rest) and np.max(np.abs(a.q_cmd - R.HOME)) > 0.05
    run_to_rest(sim)
    assert a.fault is None and a.done_id == r["id"] and np.allclose(a.q, R.HOME, atol=5e-4)


def test_an_arm_that_hits_something_while_braking_still_faults(api):
    """Arm b is on its way through arm a; the stop comes too late to miss it."""
    sim = api.sim
    ok(api, "/api/arm/a/move_pose", pos=[0.0, 0.0, 1.2], tool_down=0, check=False)
    run_to_rest(sim)
    ok(api, "/api/arm/b/move_pose", pos=[0.0, 0.0, 1.2], tool_down=0, check=False)
    while not any("b:" in t[0] + t[1] for t in sim.touching):
        sim.step()
        assert len(sim.arms["b"].buf), "it never touched arm a"
    ok(api, "/api/arm/b/stop")
    run_to_rest(sim)
    assert "collision_detect" in {(a.fault or {}).get("code") for a in sim.arms.values()}


def test_wait_returns_when_the_stopped_arm_is_at_rest(api):
    ok(api, "/api/arm/a/move_joint", joints=FAR, check=False)
    step(api.sim, 60)
    ok(api, "/api/arm/a/stop")
    assert api.state()["arms"]["a"]["status"] == "moving"
    api.sim.start()
    try:
        ok(api, "/api/wait", timeout=30)
    finally:
        api.sim.stop_thread()
    a = api.sim.arms["a"]
    assert a.status == "idle" and a.fault is None and np.max(np.abs(a.qd)) < 2e-3
