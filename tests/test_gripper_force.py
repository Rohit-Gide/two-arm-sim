"""A gripper force counts for the command it came with."""
import numpy as np
import pytest

from twoarm.api import Api
from twoarm.reality import Reality
from twoarm.sim import Sim


@pytest.fixture()
def api():
    return Api(Sim(realtime=False, reality=Reality.ideal()))


def ok(api, path, **body):
    status, r = api.handle("POST", path, body)
    assert status == 200, r
    return r



@pytest.mark.parametrize("later", [{"action": "open"}, {"action": "close"}, {"width": 0.05}])
def test_a_grip_force_holds_for_one_command_only(api, later):
    assert ok(api, "/api/arm/a/gripper", action="close", force=100)["force_n"] == 100
    assert api.state()["arms"]["a"]["gripper"]["force_limit_n"] == 100
    assert ok(api, "/api/arm/a/gripper", **later)["force_n"] == 500
    assert api.state()["arms"]["a"]["gripper"]["force_limit_n"] == 500
    sim = api.sim
    assert np.allclose(sim.m.actuator_forcerange[sim.FA["a"]], [-500, 500])
