"""What the C++ side takes from these tools: the MPC as C, and answers for its tests to compare with.

    python -m slung_load.export        # after a change of model.py, mpc.py, vehicle.toml or the plan

writes ../solver, ../test/golden_solve.csv and ../test/golden_motion.csv.
"""
import dataclasses
import shutil

import numpy as np

from .model import P, Model
from .mpc import BUILD, STEP, STEPS, Mpc
from .params import load_params
from .plan import DATA, Plan
from .rotors import motion

SYSTEM = DATA.parent


def solver(directory):
    directory.mkdir(exist_ok=True)
    for name in ("acados_solver_slung_load_ocp.c", "acados_solver_slung_load_ocp.h"):
        shutil.copy(BUILD / name, directory)
    for part in ("model", "cost", "constraints"):
        shutil.rmtree(directory / f"slung_load_mpc_{part}", ignore_errors=True)
        shutil.copytree(BUILD / f"slung_load_mpc_{part}", directory / f"slung_load_mpc_{part}",
                        ignore=shutil.ignore_patterns("*.o"))


def golden_solve(mpc, plan, path):
    """From 20 cm beside the start of the loop: the state and the input of the knots 0, 13, 26 and 39, first with the load of
    the file in still air, then with a load of 2.1 kg in wind."""
    x_ref, u_ref = plan.at(plan.t[0] + STEP * np.arange(STEPS + 1))
    x0 = x_ref[0].copy()
    x0[P] += [0.096, 0.12, 0.128]
    rows = []
    for outside in (None, [2.1, 3.0, -1.0, 0.5]):
        mpc.reset()
        solution = mpc.solve(x0, x_ref, u_ref[:-1], outside)
        assert solution.ok
        rows.append(np.hstack([solution.x[:-1:13], solution.u[::13]]))
    np.savetxt(path, np.vstack(rows), delimiter=",", fmt="%.12g")


def golden_motion(model, plan, path):
    """Every 0.1 s, for each aircraft: the time, its number, z axis, thrust, centre of mass and body rate in the world.

    With cables that do not stretch, as the paths that the MPC sends have them."""
    path_of = motion(Model(dataclasses.replace(model.params, cable_stiffness=1e9)), plan.t, plan.x)
    rows = []
    for k in range(0, len(path_of.t), 20):
        for i in range(4):
            turn = path_of.turn[k, i]
            size = path_of.rotors[k, i].sum()
            rows.append([path_of.t[k], i, *turn[:, 2], size, *path_of.centre[k, i], *(turn @ path_of.rate[k, i])])
    np.savetxt(path, rows, delimiter=",", fmt="%.8g")


if __name__ == "__main__":
    the_model, the_plan = Model(load_params()), Plan.load(DATA / "loop_plan.csv")
    the_mpc = Mpc(the_model)
    solver(SYSTEM / "solver")
    golden_solve(the_mpc, the_plan, SYSTEM / "test" / "golden_solve.csv")
    golden_motion(the_model, the_plan, SYSTEM / "test" / "golden_motion.csv")
