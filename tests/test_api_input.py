"""Wrong input is answered with JSON that names what is wrong, and changes nothing."""
import http.client
import json
import threading

import numpy as np
import pytest

from twoarm.api import Api, pose_json
from twoarm.server import serve
from twoarm.sim import Sim

NAN = float("nan")
JOINTS = [0.3, 0, 0, 0, -1.2, 0]
POS = [-0.5, 0.5, 0.9]
POSE = {"pos": POS, "tool_down": 0}


@pytest.fixture()
def api(monkeypatch):
    sim = Sim(realtime=False)          # no thread: nothing moves unless a test steps it, so states can be compared
    api = Api(sim)
    api.resets = []
    real_reset = sim.reset

    def reset(*a, **k):
        api.resets.append(a)
        return real_reset(*a, **k)

    monkeypatch.setattr(sim, "reset", reset)
    monkeypatch.setattr(sim, "wait", lambda *a, **k: {"ok": True})
    return api


def snapshot(api):
    s = api.sim
    return (api.state(), s.m.actuator_forcerange.tolist(), s.gp.tolist(), len(api.resets),
            [(a.grip_cmd, a.grip_force, a.payload, a.soft, len(a.buf), a.next_id) for a in s.arms.values()])


def refused(api, path, body, field, error="bad_request"):
    before = snapshot(api)
    status, r = api.handle("POST", path, body)
    assert status == 400, r
    assert r["ok"] is False and r["error"] == error, r
    assert f'"{field}"' in r["message"], r
    assert "Error" not in r["message"], r
    assert snapshot(api) == before


BAD_MATRICES = [[[1, 0, 0], [0, 2, 0], [0, 0, 0.5]], [[1, 0.5, 0], [0, 1, 0], [0, 0, 1]], [[1, 0, 0], [0, 1, 0], [0, 0, -1]],
                [[NAN, 0, 0], [0, 1, 0], [0, 0, 1]], [[1e200, 0, 0], [0, 1, 0], [0, 0, 1]], [[1, 0], [0, 1]], None, "x"]
BAD_ORIENTATIONS = [("matrix", m) for m in BAD_MATRICES]
BAD_ORIENTATIONS += [(k, v) for k in ("tool_down", "yaw_deg") for v in (NAN, None, "x", [1], 10 ** 400)]
BAD_ORIENTATIONS += [("quat_wxyz", v) for v in ([0, 0, 0, 0], [NAN, 0, 0, 0], None)]
BAD_ORIENTATIONS += [("wpr_deg", v) for v in ([NAN, 0, 0], None)]


@pytest.mark.parametrize("key,value", BAD_ORIENTATIONS)
@pytest.mark.parametrize("path", ["/api/ik", "/api/arm/a/move_pose"])
def test_a_bad_orientation_is_refused_by_name(api, path, key, value):
    refused(api, path, {"pos": POS, key: value}, key)


@pytest.mark.parametrize("body,field", [({"a": 5}, "a"), ({"b": None}, "b"), ({"a": "x"}, "a")])
def test_check_refuses_what_is_not_joints(api, body, field):
    refused(api, "/api/check", body, field)


def test_together_move_refuses_an_arm_that_is_not_an_object(api):
    refused(api, "/api/together/move", {"a": 5}, "a")


@pytest.mark.parametrize("path,body", [("/api/arm/a/move_pose", {**POSE, "config": 5}),
                                       ("/api/together/move", {"a": {**POSE, "type": "pose", "config": 5}})])
def test_a_config_that_is_not_text_is_refused(api, path, body):
    refused(api, path, body, "config")


FLAGS = [("/api/arm/a/soft_float", {}, "enabled"),
         ("/api/arm/a/move_joint", {"joints": JOINTS}, "check"),
         ("/api/arm/a/move_joint", {"joints": JOINTS}, "wait"),
         ("/api/arm/a/move_pose", POSE, "check"),
         ("/api/arm/a/move_line", POSE, "check"),
         ("/api/arm/a/gripper", {"width": 0.05}, "wait"),
         ("/api/together/move", {"a": {"joints": JOINTS}}, "check"),
         ("/api/together/move", {"a": {"joints": JOINTS}}, "wait"),
         ("/api/together/move_part", {"part": "beam", "pos": POS}, "check"),
         ("/api/together/move_part", {"part": "beam", "pos": POS}, "wait"),
         ("/api/reset", {}, "ideal")]


@pytest.mark.parametrize("value", ["false", "true", 0, 1, None])
@pytest.mark.parametrize("path,body,field", FLAGS)
def test_a_flag_that_is_not_true_or_false_is_refused(api, path, body, field, value):
    refused(api, path, {**body, field: value}, field)


@pytest.mark.parametrize("body", [{"action": "opne", "width": 0.05}, {"action": "opne"}, {"action": 1, "width": 0.05}])
def test_a_wrong_gripper_action_is_refused(api, body):
    refused(api, "/api/arm/a/gripper", body, "action", "bad_gripper")


@pytest.mark.parametrize("body,field", [
    ({"only": ["nope"]}, "only"), ({"only": ["base"]}, "only"), ({"only": "base", "ideal": True}, "only"),
    ({"seed": 1, "only": ["nope"]}, "only"), ({"seed": 1, "only": 5}, "only"), ({"seed": 1, "only": [["base"]]}, "only"),
    ({"seed": 1.7}, "seed"), ({"seed": "3"}, "seed"), ({"seed": True}, "seed"), ({"seed": None}, "seed"),
    ({"seed": -1}, "seed")])
def test_a_bad_reset_is_refused_and_resets_nothing(api, body, field):
    refused(api, "/api/reset", body, field)


@pytest.mark.parametrize("path,body", [
    ("/api/arm/a/soft_float", {"enabled": True}), ("/api/arm/a/soft_float", {"enabled": False}),
    ("/api/arm/a/move_joint", {"joints": JOINTS, "check": True, "wait": True}),
    ("/api/arm/a/move_joint", {"joints": JOINTS, "check": False, "wait": False}),
    ("/api/arm/a/gripper", {"action": "open"}), ("/api/arm/a/gripper", {"action": None, "width": 0.05}),
    ("/api/reset", {"ideal": True}), ("/api/reset", {"ideal": False}), ("/api/reset", {"only": None}),
    ("/api/reset", {"seed": 3, "only": "base"}), ("/api/reset", {"seed": 3.0, "only": ["base", "zero"]}),
    ("/api/ik", {"pos": POS, "quat_wxyz": [0, 2, 0, 0]})])
def test_valid_requests_still_work(api, path, body):
    status, r = api.handle("POST", path, body)
    assert status == 200, r


@pytest.mark.parametrize("decimals", [3, 7])
def test_a_rounded_rotation_matrix_is_accepted(api, decimals):
    T = np.array(pose_json(api.sim.arms["a"].tcp_world())["matrix"])
    c, s = np.cos(0.7), np.sin(0.7)
    Rm = (T[:3, :3] @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])).round(decimals)
    status, r = api.handle("POST", "/api/ik", {"pos": T[:3, 3].tolist(), "matrix": Rm.tolist()})
    assert status == 200, r


# ------------------------------------------------------------------ over real HTTP
@pytest.fixture()
def http_server():
    httpd, sim, api, _ = serve(port=0, realtime=False)
    thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    thread.start()
    yield httpd.server_address[1], api
    httpd.shutdown()
    httpd.server_close()
    sim.stop_thread()


def post(port, path, data=b"", headers=None):
    conn = http.client.HTTPConnection("127.0.0.1", port, timeout=10)
    try:
        conn.putrequest("POST", path)
        for k, v in (headers if headers is not None else {"Content-Length": str(len(data))}).items():
            conn.putheader(k, v)
        conn.endheaders(data)
        r = conn.getresponse()
        return r.status, json.loads(r.read())
    finally:
        conn.close()


@pytest.mark.parametrize("length", ["abc", "-1", "1.5", "9" * 30, "9" * 5000])
def test_a_bad_content_length_gets_an_answer(http_server, length):
    status, r = post(http_server[0], "/api/stop", headers={"Content-Length": length})
    assert status == 400 and r["ok"] is False and "Content-Length" in r["message"], r


@pytest.mark.parametrize("path,data", [("/api/check", b'{"a":5}'), ("/api/ik", b'{"pos":[0,0,1],"tool_down":NaN}'),
                                       ("/api/stop", b"[" * 100000)])
def test_a_bad_body_gets_an_answer(http_server, path, data):
    status, r = post(http_server[0], path, data)
    assert status == 400 and r["ok"] is False, r


def test_an_unexpected_error_answers_500_and_is_logged(http_server, monkeypatch, capfd):
    port, api = http_server

    def boom(*a, **k):
        raise RuntimeError("kaboom")

    monkeypatch.setattr(api, "handle", boom)
    status, r = post(port, "/api/stop")
    assert status == 500 and r == {"ok": False, "error": "internal", "message": "unexpected server error; see the server log"}, r
    assert "kaboom" in capfd.readouterr().err
    conn = http.client.HTTPConnection("127.0.0.1", port, timeout=10)
    conn.request("GET", "/api")
    assert conn.getresponse().status == 500
    conn.close()


# ------------------------------------------------------------------ a bug in here is not the client's mistake
@pytest.mark.parametrize("path,body,field", [
    ("/api/wait", {"arms": 5}, "arms"), ("/api/wait", {"arms": False}, "arms"), ("/api/wait", {"arms": [["a"]]}, "arms"),
    ("/api/fk", {"arm": ["a"], "joints": JOINTS}, "arm"), ("/api/ik", {"arm": {}, **POSE}, "arm"),
    ("/api/jacobian", {"arm": 5}, "arm"), ("/api/together/move_part", {"part": ["beam"], "pos": POS}, "part")])
def test_a_name_of_the_wrong_type_is_refused_by_name(api, path, body, field):
    refused(api, path, body, field)


@pytest.mark.parametrize("since", ["abc", "1.5", "9" * 5000])
def test_a_bad_since_is_refused_by_name(api, since):
    status, r = api.handle("GET", "/api/events", None, {"since": since})
    assert status == 400 and '"since"' in r["message"], r


WEIRD = [None, True, 5, -1.5, "x", [], [1], [["a"]], {}, {"a": 1}, 10 ** 400, NAN]
FIELDS = {"/api/fk": ["arm", "joints", "joints_deg", "joints_fanuc_deg"],
          "/api/ik": ["arm", "pos", "frame", "ref", "quat_wxyz", "wpr_deg", "matrix", "tool_down", "yaw_deg"],
          "/api/jacobian": ["arm", "joints"], "/api/check": ["a", "b"],
          "/api/arm/a/move_joint": ["joints", "speed", "wait", "check", "timeout"],
          "/api/arm/a/move_pose": ["pos", "config", "speed"], "/api/arm/a/move_line": ["pos", "frame", "speed"],
          "/api/arm/a/gripper": ["width", "action", "force"], "/api/arm/a/payload": ["mass"],
          "/api/arm/a/soft_float": ["enabled", "stiffness"], "/api/together/move": ["a", "speed", "check"],
          "/api/together/move_part": ["part", "pos", "speed"], "/api/wait": ["arms", "timeout"],
          "/api/reset": ["seed", "only", "ideal"]}
VALID = {"/api/fk": {"joints": JOINTS}, "/api/ik": POSE, "/api/arm/a/move_joint": {"joints": JOINTS},
         "/api/arm/a/move_pose": POSE, "/api/arm/a/move_line": POSE, "/api/arm/a/gripper": {"width": 0.05},
         "/api/together/move": {"a": {"joints": JOINTS}}, "/api/together/move_part": {"part": "beam", "pos": POS}}


@pytest.mark.parametrize("path", FIELDS)
def test_no_field_value_is_an_unexpected_error(api, path):
    for field in FIELDS[path]:
        for value in WEIRD:
            status, r = api.handle("POST", path, {**VALID.get(path, {}), field: value})
            assert status < 500 and "Error:" not in r.get("message", ""), (field, value, r)


@pytest.mark.parametrize("error", [TypeError, KeyError, ValueError])
def test_an_error_inside_a_command_answers_500_and_is_logged(http_server, monkeypatch, capfd, error):
    port, api = http_server

    def boom(*a, **k):
        raise error("kaboom")

    monkeypatch.setattr(api.sim, "move_joint", boom)
    status, r = post(port, "/api/arm/a/move_joint", json.dumps({"joints": JOINTS}).encode())
    assert status == 500 and r["error"] == "internal", r
    assert "kaboom" in capfd.readouterr().err


def test_a_chunked_post_is_refused_and_does_nothing(http_server):
    port, api = http_server
    conn = http.client.HTTPConnection("127.0.0.1", port, timeout=10)
    try:
        conn.request("POST", "/api/arm/a/soft_float", body=iter([b'{"enabled":false}']), encode_chunked=True,
                     headers={"Transfer-Encoding": "chunked"})
        r = conn.getresponse()
        assert (r.status, r.getheader("Connection")) == (411, "close")
        assert json.loads(r.read())["ok"] is False
    finally:
        conn.close()
    assert api.sim.arms["a"].soft is None


# ------------------------------------------------------------------ a position far outside the cell
FAR = [("/api/ik", {"tool_down": 0}), ("/api/arm/a/move_pose", {"tool_down": 0}), ("/api/arm/a/move_line", {}),
       ("/api/together/move_part", {"part": "beam"})]


@pytest.mark.parametrize("pos", [[10.5, 0, 1], [0, -11, 1], [0, 0, 10.001]])
@pytest.mark.parametrize("path,body", FAR + [("/api/together/move", None)])
def test_a_pos_more_than_10_m_out_is_refused(api, path, body, pos):
    body = {"a": {"type": "line", "pos": pos}} if body is None else {**body, "pos": pos}
    before = snapshot(api)
    status, r = api.handle("POST", path, body)
    assert (status, r.get("error")) == (422, "out_of_range") and '"pos"' in r["message"], r
    assert snapshot(api) == before


def test_a_pos_10_m_out_is_still_answered(api):
    status, r = api.handle("POST", "/api/ik", {"pos": [10, -10, 10], "tool_down": 0})
    assert status == 200 and r["reachable"] is False, r
