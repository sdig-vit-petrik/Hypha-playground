import dataclasses

import numpy as np
import pytest

from slung_load.closed_loop import fly
from slung_load.model import NU, NX, P, Model
from slung_load.mpc import STEPS, Mpc, Solution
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
            self.mpc.reset()  # as after a failure of its own
            return dataclasses.replace(solution, ok=False, x=solution.x * np.nan, u=solution.u * np.nan)
        return solution


class Numbered:
    """In place of an MPC and of a plant: solution n gives the tension rate n + j / 100 for its step j, and the plant writes
    down what it is given."""

    def __init__(self, model, failing=()):
        self.model, self.failing, self.call, self.applied = self, failing, -1, []
        self.hooks = model.hooks

    def step(self, x, u, dt):
        if dt < 0.01:  # the plant, and not the prediction
            self.applied.append(round(float(u[3]), 6))
        return x

    def shift(self):
        pass

    def solve(self, x0, x_ref, u_ref):
        self.call += 1
        u = np.zeros((STEPS, NU))
        u[:, 3] = self.call + np.arange(STEPS) / 100
        ok = self.call not in self.failing
        return Solution(ok, 0, np.zeros((STEPS + 1, NX)), u if ok else u * np.nan, 0.0, 1)


def test_a_missed_solve_leaves_the_last_solution_running(model, loop):
    fake = Numbered(model, failing=(5, 6, 7, 8))
    flight = fly(fake, fake, loop, loop.x[0], delay_steps=1)
    assert flight.failures == 4
    # a solution is due one step after its measurement; the fifth one (4) is due at step 5 and runs on until 9 is due
    assert fake.applied[::50][:12] == [0, 0, 1, 2, 3, 4, 4.01, 4.02, 4.03, 4.04, 9, 10]


def test_missed_solves(plant, mpc, loop):
    """Four in a row, at the top of the loop: 200 ms without a new solution."""
    mpc.reset()
    top = int(np.argmax(loop.x[:, 2]))
    flight = fly(plant, Failing(mpc, range(top - 2, top + 2)), loop, beside(loop), delay_steps=1)
    assert flight.failures == 4
    assert flight.load_error[-1] <= 0.50
    assert flight.load_error[SETTLED:].max() <= 1.0
