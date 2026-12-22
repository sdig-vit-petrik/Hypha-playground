import dataclasses

import numpy as np
import pytest

from slung_load.closed_loop import fly
from slung_load.model import P, Model
from slung_load.mpc import Mpc, Solution
from slung_load.params import load_params
from slung_load.plan import DATA, Plan, plan_transport

PARAMS = load_params()
SETTLED = 20  # steps: the first second, in which the 20 cm of the start go


@pytest.fixture(scope="module")
def model():
    return Model(PARAMS)


@pytest.fixture(scope="module")
def plant():
    """The load is 5 % heavier than the MPC believes."""
    return Model(dataclasses.replace(PARAMS, load_mass=1.05 * PARAMS.load_mass))


@pytest.fixture(scope="module")
def mpc(model):
    return Mpc(model)


@pytest.fixture(scope="module")
def loop():
    return Plan.load(DATA / "loop_plan.csv")


def beside(plan):
    """20 cm off the start of a plan."""
    x = plan.x[0].copy()
    x[P] += 0.2 * np.array([0.48, 0.6, 0.64])
    return x


def rms(values):
    return np.sqrt(np.mean(np.square(values)))


def test_loop(plant, mpc, loop):
    mpc.reset()
    flight = fly(plant, mpc, loop, beside(loop), delay_steps=1)
    assert flight.failures == 0
    assert abs(flight.turn_deg) >= 355
    assert rms(flight.load_error[SETTLED:]) <= 0.20
    assert flight.load_error[SETTLED:].max() <= 0.50
    assert flight.tension[SETTLED:].min() >= 2.0


def test_transport_same_weights(plant, model, mpc):
    mpc.reset()
    plan = plan_transport(model, [0, 0, 5.0], [5.0, 0, 5.0], 4.0)
    flight = fly(plant, mpc, plan, beside(plan), delay_steps=1)
    assert flight.failures == 0
    assert rms(flight.load_error[SETTLED:]) <= 0.10


class Failing:
    """An MPC of which some solves fail."""

    def __init__(self, mpc, calls):
        self.mpc, self.calls, self.call = mpc, calls, -1

    def __getattr__(self, name):
        return getattr(self.mpc, name)

    def solve(self, *args):
        self.call += 1
        solution = self.mpc.solve(*args)
        if self.call in self.calls:
            return dataclasses.replace(solution, ok=False, x=solution.x * np.nan, u=solution.u * np.nan)
        return solution


def test_missed_solves(plant, mpc, loop):
    """Four in a row, at the top of the loop: 200 ms without a new solution."""
    mpc.reset()
    top = int(np.argmax(loop.x[:, 2]))
    flight = fly(plant, Failing(mpc, range(top - 2, top + 2)), loop, beside(loop), delay_steps=1)
    assert flight.failures == 4
    assert flight.load_error[-1] <= 0.50
    assert flight.load_error[SETTLED:].max() <= 1.0
