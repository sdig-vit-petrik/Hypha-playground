import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from slung_load.model import NU, NX, P, Q, S, Model
from slung_load.params import load_params
from slung_load.plan import DATA, Plan, check, plan_transport

PARAMS = load_params()


@pytest.fixture(scope="module")
def model():
    return Model(PARAMS)


@pytest.fixture(scope="module")
def transport(model):
    return plan_transport(model, [0, 0, 5.0], [5.0, 0, 5.0], 4.0)


def test_transport(model, transport):
    np.testing.assert_allclose(transport.x[-1, P], [5.0, 0, 5.0], atol=1e-6)
    assert transport.t[-1] == pytest.approx(4.0)
    report = check(model, transport)
    assert len(report.reasons) == 1 and "not a loop" in report.reasons[0], report.reasons


def test_swing_is_not_a_loop(model):
    times = np.arange(0, 4.001, 0.05)
    x = np.tile(model.hover([0, 0, 8.0])[0], (len(times), 1))
    angle = np.radians(170) * np.sin(np.pi * times / 4) ** 2
    for k, turn in enumerate(Rotation.from_euler("y", angle)):
        x[k, Q] = turn.as_quat(scalar_first=True)
        for i in range(4):
            x[k, S(i)] = turn.apply(x[k, S(i)])
    report = check(model, Plan(times, x, np.zeros((len(times) - 1, NU))))
    assert not report.ok
    assert any("not a loop" in reason for reason in report.reasons)


def test_a_load_that_turns_over_inside_its_cables_is_reported(model):
    times = np.arange(0, 4.001, 0.05)
    x = np.tile(model.hover([0, 0, 8.0])[0], (len(times), 1))
    turns = Rotation.from_euler("y", 2 * np.pi * times / 4)
    x[:, Q] = turns.as_quat(scalar_first=True)
    reasons = check(model, Plan(times, x, np.zeros((len(times) - 1, NU)))).reasons
    assert any("load_clearance_deg" in reason for reason in reasons)


def test_a_step_that_breaks_the_dynamics_is_reported(model, transport):
    x = transport.x.copy()
    x[40, P] += 0.01
    reasons = check(model, Plan(transport.t, x, transport.u)).reasons
    assert any("dynamics" in reason for reason in reasons)


def test_plan_file_round_trip(transport, tmp_path):
    transport.save(tmp_path / "plan.csv")
    plan = Plan.load(tmp_path / "plan.csv")
    np.testing.assert_allclose(plan.t, transport.t, atol=1e-9)
    np.testing.assert_allclose(plan.x, transport.x, atol=1e-9)
    np.testing.assert_allclose(plan.u, transport.u, atol=1e-9)
    x, u = plan.at(np.array([1.0, plan.t[-1] + 5.0]))
    np.testing.assert_allclose(x[0], transport.x[20], atol=1e-9)
    np.testing.assert_allclose(u[0], transport.u[20], atol=1e-9)
    np.testing.assert_allclose(x[1], transport.x[-1], atol=1e-9)
    np.testing.assert_allclose(u[1], 0)
    assert x.shape == (2, NX)


def test_committed_loop_plan(model):
    report = check(model, Plan.load(DATA / "loop_plan.csv"))
    assert report.ok, report.reasons
    v = report.values
    assert abs(v["turn_deg"]) >= 355
    assert v["defect"] < 1e-3
    assert v["tension_min"] >= 4.0 - 1e-3
    assert v["thrust_min"] >= 12.0 - 1e-2 and v["thrust_max"] <= 100.0 + 1e-2
    assert v["clearance_deg"] >= 15.0 - 1e-2
    assert v["separation_min"] >= 0.9 - 1e-3
    assert v["rotor_min"] >= 0.05 * 27.5 and v["rotor_max"] <= 0.95 * 27.5
    assert v["load_z_min"] > 2.0
