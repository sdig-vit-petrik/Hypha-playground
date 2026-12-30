"""The MPC of the formation: it follows a plan on the whole model, 2 s ahead, one real-time iteration at a time."""
import warnings
from dataclasses import dataclass
from pathlib import Path

import casadi as ca
import numpy as np

with warnings.catch_warnings():
    warnings.simplefilter("ignore")  # the deprecations of its own dependencies
    from acados_template import ACADOS_INFTY, AcadosModel, AcadosOcp, AcadosOcpSolver

from .model import A, DT, JERK, NU, NX, P, Q, R, S, T, V, W, Model

BUILD = Path(__file__).resolve().parents[4] / "build" / "slung_load_tools" / "mpc"
STEPS, STEP = 40, 0.05

# One set for every flight. Per unit of squared error, over a second; the last knot counts as `end` seconds.
WEIGHTS = {
    "position": 120.0, "attitude": 30.0, "velocity": 10.0, "body_rate": 2.0,
    "cable": 20.0, "cable_rate": 2.0, "cable_acceleration": 0.05, "tension": 0.2,
    "jerk": 1e-3, "tension_rate": 5e-3, "end": 1.0,
}
# Of the soft limits, in the order of Model.limits: per unit beyond, linear and squared.
_SOFT = ([5.0] * 4 + [5.0] * 4 + [200.0] * 4 + [200.0] * 6 + [100.0] * 4 + [100.0] * 4,
         [50.0] * 4 + [50.0] * 4 + [2e3] * 4 + [2e3] * 6 + [1e3] * 4 + [1e3] * 4)


@dataclass(frozen=True)
class Solution:
    ok: bool           # when not, x and u are NaN
    status: int        # of acados; -1: the input was not finite, -2: the quadratic problem did not converge
    x: np.ndarray      # (STEPS + 1, NX)
    u: np.ndarray      # (STEPS, NU)
    solve_time: float  # s
    iterations: int    # of the solver of the quadratic problem


def align(x0, x_ref):
    """The reference with the signs of its attitudes such that they run on from that of x0: q and -q are one attitude."""
    x_ref = np.array(x_ref)
    last = x0[Q]
    for row in x_ref:
        if row[Q] @ last < 0:
            row[Q] *= -1
        last = row[Q]
    return x_ref


def _attitude_error(q, q_ref):
    """Twice the vector part of the turn from q_ref to q: for a small one, its rotation vector."""
    w, v = q_ref[0], q_ref[1:4]
    return 2 * (w * q[1:4] - q[0] * v - ca.cross(v, q[1:4]))


class Mpc:
    def __init__(self, model: Model, build_dir: Path = BUILD):
        self.model = model
        params, x, u, q_ref = model.params, model.x, model.u, ca.SX.sym("q_ref", 4)
        ocp = AcadosOcp()
        ocp.name = "slung_load_ocp"
        ocp.model = AcadosModel()
        ocp.model.name = "slung_load_mpc"
        ocp.model.x, ocp.model.u, ocp.model.p = x, u, ca.vertcat(q_ref, model.outside)
        ocp.model.f_expl_expr = model.xdot
        ocp.parameter_values = np.array([1.0, 0, 0, 0, params.load_mass, 0, 0, 0])

        cables = [x[S(i)] for i in range(4)] + [x[R(i)] for i in range(4)] + [x[A(i)] for i in range(4)]
        state = ca.vertcat(x[P], _attitude_error(x[Q], q_ref), x[V], x[W], *cables, *[x[T(i)] for i in range(4)])
        # the numbers of the entries of the state above that are compared with the reference as they are
        entries = [part(i) for part in (S, R, A) for i in range(4)] + [T(i) for i in range(4)]
        self._after_attitude = np.concatenate([np.arange(NX)[part] for part in (V, W, *entries)])
        w = WEIGHTS
        weight = np.repeat([w["position"], w["attitude"], w["velocity"], w["body_rate"], w["cable"], w["cable_rate"],
                            w["cable_acceleration"], w["tension"]], [3, 3, 3, 3, 12, 12, 12, 4])
        input_weight = np.zeros(NU)
        for i in range(4):
            input_weight[JERK(i)], input_weight[DT(i)] = w["jerk"], w["tension_rate"]
        ocp.cost.cost_type = ocp.cost.cost_type_0 = ocp.cost.cost_type_e = "NONLINEAR_LS"
        ocp.model.cost_y_expr = ocp.model.cost_y_expr_0 = ca.vertcat(state, u)
        ocp.model.cost_y_expr_e = state
        ocp.cost.W = ocp.cost.W_0 = np.diag(np.concatenate([weight, input_weight]))
        ocp.cost.W_e = w["end"] * np.diag(weight)
        ocp.cost.yref = ocp.cost.yref_0 = np.zeros(len(weight) + NU)
        ocp.cost.yref_e = np.zeros(len(weight))

        low = np.concatenate([[params.tension_min_mpc] * 4, [params.thrust_min] * 4,
                              [np.sin(np.radians(params.clearance_deg))] * 4, [params.separation_min] * 6, [0.0] * 4,
                              [np.sin(np.radians(params.load_clearance_deg))] * 4])
        high = np.full(len(low), ACADOS_INFTY)
        high[4:8] = params.thrust_max
        count = len(low)
        ocp.model.con_h_expr = ocp.model.con_h_expr_e = model.g
        ocp.constraints.lh, ocp.constraints.uh = low, high
        ocp.constraints.lh_e, ocp.constraints.uh_e = low, high
        ocp.constraints.idxsh = ocp.constraints.idxsh_e = np.arange(count)
        linear, square = map(np.array, _SOFT)
        linear_high, square_high = linear.copy(), square.copy()
        linear_high[4:8], square_high[4:8] = 50.0, 500.0  # past the most that the rotors give, it is not a wish
        ocp.cost.zl, ocp.cost.zu, ocp.cost.Zl, ocp.cost.Zu = linear, linear_high, square, square_high
        ocp.cost.zl_e, ocp.cost.zu_e, ocp.cost.Zl_e, ocp.cost.Zu_e = linear, linear_high, square, square_high
        bound = np.zeros(NU)
        for i in range(4):
            bound[JERK(i)], bound[DT(i)] = 200.0, 100.0
        ocp.constraints.idxbu, ocp.constraints.lbu, ocp.constraints.ubu = np.arange(NU), -bound, bound
        ocp.constraints.x0 = model.hover([0, 0, 5.0])[0]

        ocp.solver_options.N_horizon, ocp.solver_options.tf = STEPS, STEPS * STEP
        ocp.solver_options.nlp_solver_type = "SQP_RTI"
        ocp.solver_options.hessian_approx = "GAUSS_NEWTON"
        ocp.solver_options.integrator_type = "ERK"
        ocp.solver_options.qp_solver = "PARTIAL_CONDENSING_HPIPM"
        ocp.solver_options.qp_solver_cond_N = STEPS
        ocp.solver_options.qp_solver_iter_max = 50
        ocp.solver_options.hpipm_mode = "SPEED"  # a fifth faster than BALANCE; both solve starts far off the plan
        ocp.solver_options.qp_tol = 1e-4  # 1e-6 flies the same and takes a third longer at worst
        ocp.solver_options.qp_solver_warm_start = 0
        ocp.solver_options.print_level = 0
        ocp.code_gen_options.code_export_directory = str(build_dir)
        ocp.code_gen_options.json_file = str(build_dir / "ocp.json")
        build_dir.mkdir(parents=True, exist_ok=True)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            self._solver = AcadosOcpSolver(ocp, generate=False, build=False, verbose=False)
        self._fresh = True

    def reset(self):
        """Forget the last solution: the next one starts from its reference."""
        self._solver.reset()
        self._fresh = True

    def shift(self):
        """Move the last solution one step on, as the start of the next: call it when a step has passed."""
        if self._fresh:
            return
        x, u = self._guess()
        self._start(np.vstack([x[1:], x[-1:]]), np.vstack([u[1:], u[-1:]]))

    def _guess(self):
        return (np.stack([self._solver.get(k, "x") for k in range(STEPS + 1)]),
                np.stack([self._solver.get(k, "u") for k in range(STEPS)]))

    def _start(self, x, u):
        for k in range(STEPS + 1):
            self._solver.set(k, "x", x[k])
        for k in range(STEPS):
            self._solver.set(k, "u", u[k])

    def solve(self, x0, x_ref, u_ref, outside=None) -> Solution:
        """`outside` as in Model: without it, the load of the file in still air."""
        outside = np.asarray(self.model.still).ravel() if outside is None else np.asarray(outside, dtype=float)
        failed = np.full((STEPS + 1, NX), np.nan), np.full((STEPS, NU), np.nan)
        if not all(np.isfinite(values).all() for values in (x0, x_ref, u_ref, outside)):
            return Solution(False, -1, *failed, 0.0, 0)
        solver, x0 = self._solver, np.array(x0)
        if not self._fresh and x0[Q] @ solver.get(0, "x")[Q] < 0:
            x0[Q] *= -1
        x_ref = align(x0, x_ref)
        if self._fresh:
            self._start(x_ref, u_ref)
        for k in range(STEPS + 1):
            wanted = np.concatenate([x_ref[k, P], np.zeros(3), x_ref[k, self._after_attitude]])
            solver.set(k, "yref", wanted if k == STEPS else np.concatenate([wanted, u_ref[k]]))
            solver.set(k, "p", np.concatenate([x_ref[k, Q], outside]))
        solver.set(0, "lbx", x0)
        solver.set(0, "ubx", x0)
        status = solver.solve()
        if status == 0 and np.any(solver.get_stats("qp_stat")):
            status = -2  # acados goes on with what it has when the iterations run out
        time = float(solver.get_stats("time_tot"))
        iterations = int(np.sum(solver.get_stats("qp_iter")))
        x, u = self._guess()
        if status != 0 or not (np.isfinite(x).all() and np.isfinite(u).all()):
            self.reset()
            return Solution(False, int(status), *failed, time, iterations)
        self._fresh = False
        return Solution(True, 0, x, u, time, iterations)
