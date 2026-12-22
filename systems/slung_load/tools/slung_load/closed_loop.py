"""The MPC flies the model: no aircraft that tilt, no sensors, no wind.

    python -m slung_load.closed_loop loop|transport

What it shows is whether the MPC follows the plan with a load that is 5 % heavier than it believes, from 20 cm beside the
start, when each solution comes one step after its measurement.
"""
import dataclasses
import sys
from dataclasses import dataclass

import numpy as np

from .model import NU, P, Model, T
from .mpc import STEP, STEPS, Mpc
from .params import load_params
from .plan import DATA, Plan, plan_transport, turn_deg

_SUBSTEPS = 50     # of the plant in one step: 1 ms
_AFTER = 2.0       # s of hover at the end


@dataclass(frozen=True)
class Flight:
    t: np.ndarray
    x: np.ndarray           # (K, NX)
    load_error: np.ndarray  # (K,) m, from where the plan has the load at that time
    tension: np.ndarray     # (K, 4)
    solve_time: np.ndarray  # s, one for each solve
    failures: int
    turn_deg: float


def fly(plant_model, mpc, plan, x0, delay_steps=1) -> Flight:
    count = round((plan.t[-1] - plan.t[0] + _AFTER) / STEP)
    ahead = STEP * np.arange(STEPS + 1)
    x, states, times, failures = np.array(x0), [np.array(x0)], [], 0
    active, since = np.zeros((STEPS, NU)), 0  # the inputs in force, and the step at which their first one is due
    waiting = []                              # solutions on their way: (step at which it is due, inputs)

    def due(step):
        """The input of a step, as far as it is known by now."""
        inputs, start = active, since
        for first, later in waiting:
            if first <= step:
                inputs, start = later, first
        return inputs[step - start] if step - start < len(inputs) else np.zeros(NU)

    for k in range(count):
        if waiting and waiting[0][0] <= k:
            since, active = waiting.pop(0)
        start = x
        for j in range(delay_steps):  # where it will be when this solution is due
            start = mpc.model.step(start, due(k + j), STEP)
        x_ref, u_ref = plan.at(plan.t[0] + (k + delay_steps) * STEP + ahead)
        solution = mpc.solve(start, x_ref, u_ref[:-1])
        mpc.shift()
        times.append(solution.solve_time)
        if solution.ok:
            waiting.append((k + delay_steps, solution.u))
        else:
            failures += 1
        if waiting and waiting[0][0] <= k:  # without a delay it is due at once
            since, active = waiting.pop(0)
        u = due(k)
        for _ in range(_SUBSTEPS):
            x = plant_model.step(x, u, STEP / _SUBSTEPS)
        states.append(x)

    states, t = np.stack(states), STEP * np.arange(count + 1)
    wanted, _ = plan.at(plan.t[0] + t)
    return Flight(t, states, np.linalg.norm(states[:, P] - wanted[:, P], axis=1),
                  np.hstack([states[:, T(i)] for i in range(4)]), np.array(times), failures, turn_deg(plant_model, states))


def main(what):
    params = load_params()
    model = Model(params)
    if what == "loop":
        plan = Plan.load(DATA / "loop_plan.csv")
    elif what == "transport":
        plan = plan_transport(model, [0, 0, 5.0], [5.0, 0, 5.0], 4.0)
    else:
        sys.exit(__doc__)
    x0 = plan.x[0].copy()
    x0[P] += 0.2 * np.array([0.48, 0.6, 0.64])
    heavier = Model(dataclasses.replace(params, load_mass=1.05 * params.load_mass))
    flight = fly(heavier, Mpc(model), plan, x0)
    settled, solve = flight.load_error[20:], 1e3 * flight.solve_time
    print(f"load error   {100 * np.sqrt(np.mean(settled**2)):6.1f} cm RMS, {100 * settled.max():.1f} cm at most, "
          "after the first second")
    print(f"tension      {flight.tension[20:].min():6.1f} N at least, {flight.tension.max():.1f} N at most")
    print(f"turn         {flight.turn_deg:6.0f} degrees")
    print(f"solve time   {np.median(solve):6.1f} ms median, {np.percentile(solve, 99):.1f} ms 99th percentile, "
          f"{solve.max():.1f} ms at most; {flight.failures} of {len(solve)} failed")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "")
