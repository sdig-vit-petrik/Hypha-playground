import numpy as np
import pytest

from slung_load.model import P, Q, Model, T
from slung_load.mpc import BUILD, STEPS, Mpc
from slung_load.params import load_params


@pytest.fixture(scope="module")
def model():
    return Model(load_params())


@pytest.fixture(scope="module")
def solver(model):
    return Mpc(model, BUILD)


@pytest.fixture
def mpc(solver):
    solver.reset()
    return solver


@pytest.fixture
def hover(model):
    x, u = model.hover([0, 0, 5.0])
    return x, np.tile(x, (STEPS + 1, 1)), np.tile(u, (STEPS, 1))


def test_hover_stays(mpc, hover):
    solution = mpc.solve(*hover)
    assert solution.ok
    assert solution.x.shape == (41, 53) and solution.u.shape == (40, 16)
    assert solution.solve_time > 0
    assert solution.iterations < 20  # of at most 50: a limit that is badly scaled uses them all
    assert np.abs(solution.u).max() < 1e-3


def test_pulls_back(mpc, hover):
    x, x_ref, u_ref = hover
    x = x.copy()
    x[P] += [0.2, 0, 0]
    for _ in range(10):
        solution = mpc.solve(x, x_ref, u_ref)
        assert solution.ok
    assert np.linalg.norm(solution.x[-1, P] - x_ref[-1, P]) < 0.05
    assert min(solution.x[:, T(i)].min() for i in range(4)) >= 2.9


def test_full_turn_is_no_error(mpc, hover):
    x, x_ref, u_ref = hover
    x = x.copy()
    x[P] += [0.1, 0, 0]
    turned = x_ref.copy()
    turned[:, Q] *= -1
    one = mpc.solve(x, x_ref, u_ref)
    mpc.reset()
    other = mpc.solve(x, turned, u_ref)
    np.testing.assert_allclose(other.u, one.u, atol=1e-9)


def test_an_estimate_that_changes_its_sign_is_no_error(mpc, hover):
    """q and -q are one attitude: an estimator may give either from one measurement to the next."""
    x, x_ref, u_ref = hover
    assert mpc.solve(x, x_ref, u_ref).ok
    turned = x.copy()
    turned[Q] *= -1
    solution = mpc.solve(turned, x_ref, u_ref)
    assert solution.ok
    assert np.abs(solution.u).max() < 1e-3


def test_nan_is_refused(mpc, hover):
    x, x_ref, u_ref = hover
    broken = x.copy()
    broken[P] = np.nan
    refused = mpc.solve(broken, x_ref, u_ref)
    assert not refused.ok
    assert np.isnan(refused.x).all() and np.isnan(refused.u).all()  # nothing there that could be flown
    after = mpc.solve(x, x_ref, u_ref)
    assert after.ok
    assert np.abs(after.u).max() < 1e-3


def test_a_solve_that_did_not_converge_is_refused(mpc, hover):
    """acados calls a solve that ran out of iterations a success."""
    x, x_ref, u_ref = hover
    x = x.copy()
    x[P] += [0.2, 0, 0]
    tolerances = ["qp_tol_stat", "qp_tol_eq", "qp_tol_ineq", "qp_tol_comp"]
    try:
        for name in tolerances:
            mpc._solver.options_set(name, 1e-30)  # out of reach
        refused = mpc.solve(x, x_ref, u_ref)
    finally:
        for name in tolerances:
            mpc._solver.options_set(name, 1e-4)
    assert not refused.ok
    assert np.isnan(refused.u).all()
    assert mpc.solve(x, x_ref, u_ref).ok


def test_shift_moves_the_guess_one_step(mpc, model, hover):
    x, x_ref, u_ref = hover
    x = x.copy()
    x[P] += [0.2, 0, 0]
    for _ in range(5):
        before = mpc.solve(x, x_ref, u_ref)
    mpc.shift()
    after = mpc.solve(before.x[1], x_ref, u_ref)
    np.testing.assert_allclose(after.u[:20], before.u[1:21], atol=0.5)


def test_it_pulls_for_the_load_and_the_wind_it_is_told(mpc, hover):
    """At rest with a tension that holds a load 10 % too heavy, only an MPC that knows of it leaves things as they are."""
    x, x_ref, u_ref = hover
    x = x.copy()
    for i in range(4):
        x[T(i)] *= 1.1
    told = mpc.solve(x, x_ref, u_ref, [1.1 * mpc.model.params.load_mass, 0, 0, 0])
    assert told.ok and abs(told.x[10, P][2] - x[P][2]) < 0.005
    mpc.reset()
    assert mpc.solve(x, x_ref, u_ref).x[10, P][2] - x[P][2] > 0.01
    mpc.reset()
    windy = mpc.solve(x_ref[0], x_ref, u_ref, [mpc.model.params.load_mass, 4.0, 0, 0])
    assert windy.ok and windy.x[5, P][0] > 0.001
