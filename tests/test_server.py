"""The supervisor's HTTP API (supervisor/server.py), offline: who may command the cell (the Host, Origin and JSON guard),
the routes and their status codes, the static files, and the fault injections. The real handler on a free port, over a
stand-in supervisor that records what it is asked."""
import http.client
import json
import threading
from http.server import ThreadingHTTPServer
from types import SimpleNamespace

import pytest

from supervisor import server


class FakeAdapter:
    def __init__(self, sup):
        self.sup = sup

    def io(self):
        return {"presence": {"table_a": True, "stand_2_l": False, "stand_2_r": False}}

    def cmd(self, path, **body):
        self.sup.calls.append(("cmd", path, body))
        return {"ok": True}

    def inject_event_gap(self, k):
        self.sup.calls.append(("gap", k))


class FakeSup:
    def __init__(self):
        self.calls, self.reply = [], {"ok": True}
        self.lk, self.goal, self.net = threading.RLock(), None, None
        self.W = SimpleNamespace(scene="default")
        self.recipe = SimpleNamespace(name="s2_handover")
        self.adapter = FakeAdapter(self)
        self.vio = SimpleNamespace(forced={"stand_2": True}, dropout=0.5)

    def __getattr__(self, name):                                 # propose, recover, suspend, ...: recorded
        if name.startswith("_"):
            raise AttributeError(name)

        def call(*a, **k):
            self.calls.append((name, *a))
            return dict(self.reply)
        return call

    def view(self):
        return {"mode": "AUTO"}


@pytest.fixture()
def web():
    sup = FakeSup()
    httpd = ThreadingHTTPServer(("127.0.0.1", 0), server.make_handler(sup, "http://127.0.0.1:1"))
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever, kwargs={"poll_interval": 0.02}, daemon=True).start()

    def ask(method, path, body=None, host="127.0.0.1:8800", ctype="application/json", **headers):
        c = http.client.HTTPConnection("127.0.0.1", httpd.server_address[1], timeout=5)
        data = None if body is None else body if isinstance(body, bytes) else json.dumps(body).encode()
        h = {"Host": host, **({"Content-Type": ctype} if data is not None and ctype else {}), **headers}
        try:
            c.request(method, path, body=data, headers=h)
            r = c.getresponse()
            raw = r.read()
        finally:
            c.close()
        js = json.loads(raw) if (r.getheader("Content-Type") or "") == "application/json" else None
        return SimpleNamespace(status=r.status, json=js, raw=raw, headers=r.headers)
    ask.sup = sup
    yield ask
    httpd.shutdown()
    httpd.server_close()


PROP = {"arm": "a", "skill": "HOME"}


# ------------------------------------------------------------------ the guard
@pytest.mark.parametrize("host", ["127.0.0.1:8800", "localhost:8800", "LOCALHOST", "[::1]", "[::1]:8800"])
def test_this_machines_names_are_allowed(web, host):
    assert web("POST", "/sup/propose", PROP, host=host).status == 200


@pytest.mark.parametrize("method,path,body", [("POST", "/sup/propose", PROP), ("GET", "/sup/state", None), ("GET", "/", None)])
@pytest.mark.parametrize("host", ["evil.example:8800", "evil.example", "127.0.0.1.evil.example", "localhost.evil.example:8800",
                                  "[::1].evil.example", "[::1]evil.example:8800", "[::1]:evil", "[::1", "[::2]:8800", "evil@[::1]:8800"])
def test_another_host_is_refused(web, method, path, body, host):                 # DNS rebinding
    r = web(method, path, body, host=host)
    assert r.status == 403 and r.json["error"] == "host_not_allowed" and not web.sup.calls


@pytest.mark.parametrize("origin", ["http://evil.example", "https://127.0.0.1.evil.example", "null", "http://evil.example:8800"])
def test_another_sites_page_is_refused(web, origin):
    for method, path, body in (("POST", "/sup/propose", PROP), ("POST", "/sup/suspend", None), ("GET", "/sup/state", None)):
        r = web(method, path, body, Origin=origin)
        assert r.status == 403 and r.json["error"] == "origin_not_allowed"
        assert r.headers["Access-Control-Allow-Origin"] is None
    assert not web.sup.calls


def test_the_simulators_viewer_is_allowed_by_cors(web):
    o = "http://127.0.0.1:8700"
    r = web("GET", "/sup/state", Origin=o)
    assert r.status == 200 and r.headers["Access-Control-Allow-Origin"] == o and r.headers["Vary"] == "Origin"
    assert web("GET", "/sup/state").headers["Access-Control-Allow-Origin"] is None
    assert web("OPTIONS", "/sup/propose", Origin=o).headers["Access-Control-Allow-Origin"] == o


def test_a_foreign_preflight_is_refused(web):
    r = web("OPTIONS", "/sup/propose", Origin="http://evil.example")
    assert r.status == 403 and r.headers["Access-Control-Allow-Origin"] is None


@pytest.mark.parametrize("ctype", ["text/plain", "application/x-www-form-urlencoded", "multipart/form-data", None])
def test_a_body_that_is_not_json_is_refused(web, ctype):                         # a cross-site 'simple' form
    r = web("POST", "/sup/propose", PROP, ctype=ctype)
    assert r.status == 415 and not web.sup.calls


def test_json_with_a_charset_is_accepted(web):
    assert web("POST", "/sup/propose", PROP, ctype="application/json; charset=utf-8").status == 200


@pytest.mark.parametrize("body", [b"{", b"[1]", b'"x"', b"\xff"])
def test_a_malformed_body_is_a_400(web, body):
    r = web("POST", "/sup/propose", body)
    assert r.status == 400 and r.json["error"] == "bad_json" and not web.sup.calls


# ------------------------------------------------------------------ the routes
@pytest.mark.parametrize("path,body,call", [
    ("/sup/propose", PROP, ("propose", PROP)),
    ("/sup/recover", {"arm": "a"}, ("recover", ["a"])),
    ("/sup/recover", {"arms": ["a", "b"]}, ("recover", ["a", "b"])),
    ("/sup/resume", None, ("resume",)),
    ("/sup/operator/confirm", {"part": "bar", "place": "PART@table_b"}, ("operator_confirm", "bar", "PART@table_b")),
    ("/sup/load", {"recipe": "s1_beam"}, ("switch_recipe", "s1_beam")),
    ("/sup/goal", {"job": "s2"}, ("set_goal", None, "s2")),
    ("/sup/goal", {"clear": True}, ("clear_goal",)),
    ("/sup/reset", {"seed": 2}, ("reset_cell", None, 2, None)),
])
def test_a_post_reaches_the_supervisor_and_a_refusal_is_a_409(web, path, body, call):
    assert web("POST", path, body).status == 200 and web.sup.calls == [call]
    web.sup.reply = {"ok": False, "reason": "NOT_ENABLED"}
    r = web("POST", path, body)
    assert r.status == 409 and r.json["reason"] == "NOT_ENABLED"


def test_suspend_always_answers(web):
    assert web("POST", "/sup/suspend", {"reason": "test"}).status == 200
    assert web.sup.calls == [("suspend", "OPERATOR", "test")]


def test_only_belt_settings_reach_the_conveyor(web):
    web("POST", "/sup/conveyor", {"speed": 0.1, "path": "/api/reset"})
    assert web.sup.calls == [("belt_command", {"speed": 0.1})]


@pytest.mark.parametrize("path", ["/sup/operator/confirm", "/sup/load"])
def test_a_missing_field_is_a_400(web, path):
    r = web("POST", path, {})
    assert r.status == 400 and r.json["error"] == "bad_request" and not web.sup.calls


def test_unknown_paths_recipes_and_scenarios_are_404(web):
    assert web("POST", "/sup/nothing", {}).status == 404
    assert web("GET", "/sup/analysis?recipe=nothing").status == 404
    assert web("POST", "/sup/demo", {"name": "nothing"}).status == 404


def test_one_scenario_at_a_time(web, monkeypatch):
    monkeypatch.setitem(server.DEMO, "running", "s2")
    r = web("POST", "/sup/demo", {"name": "s1"})
    assert r.status == 409 and r.json["running"] == "s2"


def test_reads(web):
    assert web("GET", "/sup/state").json == {"mode": "AUTO"}
    assert {"GET", "POST"} == {e["method"] for e in web("GET", "/sup").json["endpoints"]}
    assert web("GET", "/sup/recipes").json["loaded"] == "s2_handover"
    assert "s2" in web("GET", "/sup/goal").json["jobs"]
    assert "s2" in web("GET", "/sup/demo").json["scenarios"]


# ------------------------------------------------------------------ static files
def test_the_page_and_the_overlay_are_served(web):
    r = web("GET", "/")
    assert r.status == 200 and r.headers["Content-Type"].startswith("text/html")
    assert r.raw.index(b"Arm FSMs") < r.raw.index(b"Cell ledger")
    r = web("GET", "/overlay.js")
    assert r.status == 200 and r.headers["Content-Type"].startswith("text/javascript")


@pytest.mark.parametrize("path", ["/../server.py", "/../state/ledger.json", "//etc/passwd", "/../../README.md", "/nothing.js"])
def test_nothing_outside_the_web_folder_is_served(web, path):
    assert web("GET", path).status == 404


# ------------------------------------------------------------------ fault injection
@pytest.mark.parametrize("bad", [{"arm": "c"}, {"joints_deg": [0, 0]}, {"joints_deg": "x"}, {"joints_deg": [0, 0, 0, 0, 0, 400]},
                                 {"joints_deg": [0, 0, 0, 0, 0, "1"]}, {"arm": "../../reset"}])
def test_a_bad_bypass_is_refused_before_it_reaches_the_simulator(web, monkeypatch, bad):
    monkeypatch.setattr(server.urllib.request, "urlopen", lambda *a, **k: pytest.fail("reached the simulator"))
    assert web("POST", "/sup/inject", {"kind": "bypass_move", **bad}).json["error"] == "bad_bypass"


def test_injections(web):
    assert web("POST", "/sup/inject", {"kind": "nothing"}).json["error"] == "unknown_kind"
    assert web("POST", "/sup/inject", {"kind": "event_gap", "k": 2}).json["ok"]
    r = web("POST", "/sup/inject", {"kind": "vio_stuck", "station": "stand_2", "value": True})
    assert r.json["sim_sensors"] == ["stand_2_l", "stand_2_r"]
    assert web("POST", "/sup/inject", {"kind": "vio_clear"}).json["cleared"]
    assert web.sup.vio.forced == {} and web.sup.vio.dropout == 0.0
    assert web.sup.calls[0] == ("gap", 2) and web.sup.calls[-1] == ("cmd", "/api/inject", {"kind": "clear"})
    assert web("POST", "/sup/inject", {"kind": "vio_stuck"}).status == 400


# ------------------------------------------------------------------ skill registration
def test_a_refused_registration_is_a_422(web):
    r = web("POST", "/sup/skills", {"spec": {"name": "x"}})
    assert r.status == 422 and not r.json["ok"] and r.json["reason"]
    assert web("POST", "/sup/skills", {}).status == 400
