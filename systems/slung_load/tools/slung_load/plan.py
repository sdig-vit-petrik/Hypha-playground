"""The plan of a flight, made before it: how it is found, kept in a file and checked.

    python -m slung_load.plan loop     find the loop and write data/loop_plan.csv
    python -m slung_load.plan check    check that file
    python -m slung_load.plan back     write data/back_plan.csv, 20 m from the end of the loop to its start
    python -m slung_load.plan back_free    write data/back_free_plan.csv, the same for data/loop_free_plan.csv: from the
                                       formation in which that loop ends to the one in which it begins
"""
import sys
from dataclasses import dataclass, field
from pathlib import Path

import casadi as ca
import numpy as np
from scipy.interpolate import make_interp_spline
from scipy.signal import savgol_filter
from scipy.spatial.transform import Rotation

from .model import A, DT, JERK, NU, NX, P, Q, R, S, T, V, W, Model, norm
from .params import load_params
from .rotors import motion

DATA = Path(__file__).resolve().parents[2] / "data"
STEP = 0.05  # s, between two knots

_COLUMNS = ["t", *(f"p{c}" for c in "xyz"), *(f"q{c}" for c in "wxyz"), *(f"v{c}" for c in "xyz"),
            *(f"w{c}" for c in "xyz"),
            *(f"{name}{i}" for i in range(4)
              for name in ("sx", "sy", "sz", "rx", "ry", "rz", "ax", "ay", "az", "tension")),
            *(f"{name}{i}" for i in range(4) for name in ("jerkx", "jerky", "jerkz", "tension_rate"))]


@dataclass(frozen=True)
class Plan:
    """States at the times t, a step apart, and between two of them a constant input."""
    t: np.ndarray  # (K,)
    x: np.ndarray  # (K, NX)
    u: np.ndarray  # (K - 1, NU)

    def save(self, path):
        rows = np.hstack([self.t[:, None], self.x, np.vstack([self.u, np.zeros(NU)])])
        np.savetxt(path, rows, fmt="%.10f", delimiter=",", header=",".join(_COLUMNS), comments="")

    @staticmethod
    def load(path):
        with open(path) as file:
            if file.readline().strip().split(",") != _COLUMNS:
                raise ValueError(f"{path}: not the columns of a plan")
            rows = np.loadtxt(file, delimiter=",", ndmin=2)
        return Plan(rows[:, 0], rows[:, 1:1 + NX], rows[:-1, 1 + NX:])

    def at(self, times):
        """States and inputs at any times; before the start and past the end, the hover there."""
        times = np.asarray(times, dtype=float)
        place = (times - self.t[0]) / (self.t[1] - self.t[0])
        k = np.clip(np.floor(place + 1e-6).astype(int), 0, len(self.t) - 2)
        part = np.clip(place - k, 0, 1)[:, None]
        x = (1 - part) * self.x[k] + part * self.x[k + 1]
        inside = (place > -1e-6) & (place < len(self.t) - 1 - 1e-6)
        return x, np.where(inside[:, None], self.u[k], 0.0)


# ---------------------------------------------------------------------------------------------------- the check

@dataclass(frozen=True)
class Report:
    values: dict
    reasons: list = field(default_factory=list)

    @property
    def ok(self):
        return not self.reasons


def turn_deg(model, x):
    """How far the load goes round the aircraft in the vertical plane: a loop once, and a swing comes back to nothing."""
    hooks = np.stack([np.asarray(model.hooks(row)[0]).mean(axis=1) for row in x])
    across = x[:, P] - hooks
    angle = np.unwrap(np.arctan2(across[:, 0], -across[:, 2]))
    return float(np.degrees(angle[-1] - angle[0]))


def check(model, plan) -> Report:
    """Whether four real aircraft can fly this plan, and whether it is a loop."""
    if not all(np.isfinite(part).all() for part in (plan.t, plan.x, plan.u)):
        return Report({}, ["it has values that are not finite"])
    params, reasons, values = model.params, [], {"duration": float(plan.t[-1] - plan.t[0])}

    def need(name, value, low=None, high=None, slack=1e-3):
        values[name] = float(value)
        if low is not None and value < low - slack:
            reasons.append(f"{name} {value:.3f} is below {low:g}")
        if high is not None and value > high + slack:
            reasons.append(f"{name} {value:.3f} is above {high:g}")

    need("load_z_min", plan.x[:, 2].min(), low=2.0)
    ahead = np.array([model.step(x, u, dt) for x, u, dt in zip(plan.x, plan.u, np.diff(plan.t))])
    defect = np.abs(ahead - plan.x[1:]).max()
    values["defect"] = float(defect)
    if defect > 1e-3:
        reasons.append(f"a step breaks the dynamics by {defect:.1e}")
    rest = max(np.abs(model.f(x, np.zeros(NU))).max() for x in plan.x[[0, -1]])
    values["rest"] = float(rest)
    if rest > 1e-3:
        reasons.append(f"it does not start and end at rest ({rest:.1e})")
    tension = np.stack([plan.x[:, T(i)] for i in range(4)])
    need("tension_min", tension.min(), low=params.tension_min_plan)
    need("tension_max", tension.max())
    limits = np.stack([np.asarray(model.limits(x)).ravel() for x in plan.x])
    need("crossing_min", limits[:, 18:22].min(), low=0.0)
    need("load_clearance_deg", np.degrees(np.arcsin(limits[:, 22:].min())), low=params.load_clearance_deg, slack=1e-2)

    values["turn_deg"] = turn_deg(model, plan.x)
    if abs(values["turn_deg"]) < 355:
        reasons.append(f"it is not a loop: it turns by {values['turn_deg']:.0f} degrees")

    try:
        path = motion(model, plan.t, plan.x)
    except ValueError as error:
        reasons.append(str(error))
        return Report(values, reasons)
    up = path.turn[..., 2]
    thrust = path.rotors.sum(axis=2)
    pull = path.pull / np.linalg.norm(path.pull, axis=2)[..., None]
    clearance = np.degrees(np.arcsin(-(pull * up).sum(axis=2)))
    gaps = [np.linalg.norm(path.centre[:, i] - path.centre[:, j], axis=1) for i in range(4) for j in range(i + 1, 4)]
    need("thrust_min", thrust.min(), low=params.thrust_min, slack=1e-2)
    need("thrust_max", thrust.max(), high=params.thrust_max, slack=1e-2)
    need("clearance_deg", clearance.min(), low=params.clearance_deg, slack=1e-2)
    need("separation_min", np.min(gaps), low=params.separation_min)
    need("tilt_max_deg", np.degrees(np.arccos(up[..., 2].min())), high=params.tilt_max_deg, slack=1e-2)
    need("rotor_min", path.rotors.min(), low=0.05 * params.rotor_max, slack=0)
    need("rotor_max", path.rotors.max(), high=0.95 * params.rotor_max, slack=0)
    need("body_rate_max", np.linalg.norm(path.rate, axis=2).max())
    return Report(values, reasons)


# -------------------------------------------------------------------------------------------------- the planner

@dataclass(frozen=True)
class _Options:
    tension_min: float
    rotors: str = "limits"       # "limits": the aircraft are bodies that tilt, with rotors that have limits;
                                 # "cost": going beyond those limits only costs; "none": the model alone
    margin: float = 1.0          # scales the distances kept from the limits, for what the model leaves out
    final: bool = True           # not when it is only the start of the next solve: a rough one will do


def _limit_bounds(params, options):
    m = options.margin
    low = [options.tension_min + 0.02 * m] * 4 + [params.thrust_min + 0.5 * m] * 4 \
        + [np.sin(np.radians(params.clearance_deg + 1.5 * m))] * 4 + [params.separation_min + 0.03 * m] * 6 + [0.0] * 4 \
        + [np.sin(np.radians(params.load_clearance_deg))] * 4
    high = [np.inf] * 4 + [params.thrust_max - 2 * m] * 4 + [np.inf] * 18
    return low, high


def _solve(model, x, u, dt, options, marks=(), stretch=None, scales=None, log=False):
    """A flight from rest at x[0] to rest near x[-1], by multiple shooting from the guess x, u.

    marks: (knot, position, attitude) it should pass, softly. stretch: which knots' steps scale together, a list of
    lengths; None leaves the times as they are. scales: the guess of how much each does.
    """
    params, count = model.params, len(u)
    state, inp, step = ca.SX.sym("x", NX), ca.SX.sym("u", NU), ca.SX.sym("dt")
    advance = ca.Function("advance", [state, inp, step], [model.step_sx(state, inp, step)])
    thrust = model.thrust(state)
    path = ca.Function("path", [state], [ca.vertcat(model.limits(state), state[2])])

    X, U = ca.MX.sym("X", NX, count + 1), ca.MX.sym("U", NU, count)
    lengths = [count] if stretch is None else stretch
    scale = ca.MX.sym("scale", len(lengths))
    steps = ca.vertcat(*[ca.repmat(scale[j], n, 1) for j, n in enumerate(lengths)]).T * ca.DM(dt).T

    limits_low, limits_high = _limit_bounds(params, options)
    g = [ca.vec(advance.map(count, "thread", 8)(X[:, :-1], U, steps) - X[:, 1:]),
         ca.vec(path.map(count - 1)(X[:, 1:-1]))]
    low = [np.zeros(NX * count), np.tile([*limits_low, 2.1], count - 1)]
    high = [np.zeros(NX * count), np.tile([*limits_high, np.inf], count - 1)]
    # The end: what the lengths of the unit vectors do not already fix.
    last = x[-1]
    fixed = [*range(3), 4, 5, 6, *range(7, 13)]
    for i in range(4):
        fixed += [S(i).start, S(i).start + 1, R(i).start, R(i).start + 1, A(i).start, A(i).start + 1, T(i).start]
    g.append(ca.vertcat(*[X[j, -1] for j in fixed]) - last[fixed])
    low.append(np.zeros(len(fixed)))
    high.append(np.zeros(len(fixed)))

    # The aircraft as in rotors.py: along its own z, B, each has the thrust N that carries it with its hook on the path,
    # and the rotors have to make the torque that this takes.
    B, N = ca.MX.sym("B", 12, count + 1), ca.MX.sym("N", 4, count + 1)
    beyond = 0
    if options.rotors != "none":
        before, axis, after = (ca.SX.sym(name, 12) for name in ("before", "axis", "after"))
        size, squared = ca.SX.sym("size", 4), ca.SX.sym("squared")
        lever, equal, rotor = -params.uav_hook[2], [], []
        for i in range(4):
            j = slice(3 * i, 3 * i + 3)
            bend = (after[j] - 2 * axis[j] + before[j]) / squared
            equal += [(thrust[:, i] + lever * params.uav_mass * bend - size[i] * axis[j]) / 40, ca.dot(axis[j], axis[j]) - 1]
            torque = ca.cross(axis[j], params.uav_inertia[0] * bend + lever * state[T(i)] * state[S(i)])
            # the torque is across z, and the most it can ask of one rotor is with that rotor right on its axis of tilt
            share = norm(torque) / (2 * params.arm)
            rotor += [size[i] / 4 - share, size[i] / 4 + share, size[i], -ca.dot(state[S(i)], axis[j]), axis[j][2]]
        body = ca.Function("body", [state, before, axis, after, size, squared], [ca.vertcat(*equal), ca.vertcat(*rotor)])
        between = ((steps[:, :-1] + steps[:, 1:]) / 2)**2
        same, asked = body.map(count - 1)(X[:, 1:-1], B[:, :-2], B[:, 1:-1], B[:, 2:], N[:, 1:-1], between)
        ends = [np.asarray(model.thrust(row)) for row in (x[0], x[-1])]
        held = [(f / np.linalg.norm(f, axis=0)).T.ravel() for f in ends]
        g += [ca.vec(same), B[:, 0] - held[0], B[:, -1] - held[1]]
        m = options.margin
        rotor_low = [0.05 * params.rotor_max + 3.0 * m, -np.inf, params.thrust_min + 0.3 * m,
                     np.sin(np.radians(params.clearance_deg + 1.5 * m)), np.cos(np.radians(params.tilt_max_deg - m))]
        rotor_high = [np.inf, 0.95 * params.rotor_max - 3.0 * m, params.thrust_max - m, np.inf, np.inf]
        low += [np.zeros(16 * (count - 1) + 24)]
        high += [np.zeros(16 * (count - 1) + 24)]
        if options.rotors == "limits":
            g.append(ca.vec(asked))
            low.append(np.tile(rotor_low, 4 * (count - 1)))
            high.append(np.tile(rotor_high, 4 * (count - 1)))
        else:
            unit = np.tile([5, 5, 10, 0.1, 0.1], 4)
            for sign, bound in ((-1, rotor_low), (1, rotor_high)):
                past = sign * (asked - ca.repmat(ca.DM(np.nan_to_num(np.tile(bound, 4), posinf=1e6, neginf=-1e6)), 1, count - 1))
                beyond += ca.sumsqr(ca.fmax(past, 0) / ca.repmat(ca.DM(unit), 1, count - 1))

    jerk = [j for i in range(4) for j in range(JERK(i).start, JERK(i).stop)]
    pull = [DT(i).start for i in range(4)]
    change = U[:, 1:] - U[:, :-1]
    cost = 1e-4 * ca.sumsqr(U[jerk, :]) + 1e-4 * ca.sumsqr(U[pull, :])
    cost += 3e-4 * ca.sumsqr(change[jerk, :]) + 1e-4 * ca.sumsqr(change[pull, :])
    cost += 1e-2 * sum(ca.sumsqr(X[T(i), :]) for i in range(4)) / 10 + 1e-2 * ca.sumsqr(X[W, :])
    for knot, position, attitude in marks:
        cost += 20 * ca.sumsqr(X[P, knot] - position) + 20 * ca.sumsqr(X[Q, knot] - attitude)
    if stretch is not None:
        cost += 5 * ca.sumsqr(scale - 1)

    if options.rotors != "none":
        cost += 5 * beyond + 1e-3 * ca.sumsqr((B[:, 2:] - 2 * B[:, 1:-1] + B[:, :-2]) / STEP**2) / 10
    else:
        cost += ca.sumsqr(B) + ca.sumsqr(N)

    z = ca.veccat(X, U, scale, B, N)
    z_low, z_high = np.full((count + 1, NX), -np.inf), np.full((count + 1, NX), np.inf)
    z_low[0], z_high[0] = x[0], x[0]
    free = 0.0 if stretch is None else 1.0
    # The limits hold to 1e-4. The cost only shapes the plan, so its last percent is not worth hundreds of steps.
    options_ip = {"ipopt.max_iter": 150 if options.final else 50, "ipopt.tol": 1e-4, "ipopt.constr_viol_tol": 1e-5,
                  "ipopt.acceptable_tol": 1.0, "ipopt.acceptable_dual_inf_tol": 1.0, "ipopt.acceptable_compl_inf_tol": 1e-2,
                  "ipopt.acceptable_constr_viol_tol": 1e-5, "ipopt.acceptable_obj_change_tol": 1e-3,
                  "ipopt.acceptable_iter": 5, "ipopt.mu_strategy": "adaptive",
                  "ipopt.mumps_pivot_order": 0,  # not METIS: the one in the wheel crashes on this problem
                  "ipopt.print_level": 0, "print_time": False, "ipopt.sb": "yes"}
    if log:
        options_ip["ipopt.print_level"] = 5
    solver = ca.nlpsol("plan", "ipopt", {"x": z, "f": cost, "g": ca.veccat(*g)}, options_ip)
    inf_u, inf_b = np.full(NU * count, np.inf), np.full(16 * (count + 1), np.inf)
    bodies = [np.zeros(16 * (count + 1))]
    if options.rotors != "none":
        t = np.concatenate([[0], np.cumsum(dt * (1 if scales is None else np.repeat(scales, lengths)))])
        body = motion(model, t, x)
        push = make_interp_spline(body.t, body.turn[..., 2] * body.rotors.sum(axis=2)[..., None], k=1)(t)
        size = np.linalg.norm(push, axis=2)
        bodies = [(push / size[..., None]).ravel(), size.ravel()]
    low, high = np.concatenate(low), np.concatenate(high)
    result = solver(x0=np.concatenate([x.ravel(), u.ravel(), np.ones(len(lengths)) if scales is None else scales, *bodies]),
                    lbx=np.concatenate([z_low.ravel(), -inf_u, np.full(len(lengths), 1 - 0.3 * free), -inf_b]),
                    ubx=np.concatenate([z_high.ravel(), inf_u, np.full(len(lengths), 1 + 0.5 * free), inf_b]),
                    lbg=low, ubg=high)
    stats = solver.stats()
    values = np.asarray(result["g"]).ravel()
    broken = max((low - values).max(), (values - high).max())
    if not stats["success"] and not broken < (1e-4 if options.final else 1e-2):  # also when it is not a number
        raise RuntimeError(f"the planner did not converge: {stats['return_status']} after {stats['iter_count']} steps")
    z = np.asarray(result["x"]).ravel()
    split = NX * (count + 1)
    scales = z[split + NU * count:][:len(lengths)]
    return z[:split].reshape(-1, NX), z[split:split + NU * count].reshape(-1, NU), np.repeat(scales, lengths) * dt


def plan_transport(model, start, goal, duration) -> Plan:
    """From a hover to a hover, in a straight line. Each is a place of the load, or a whole state at rest."""
    start, goal = (model.hover(at)[0] if len(at) == 3 else at for at in (start, goal))
    count = round(duration / STEP)
    t = STEP * np.arange(count + 1)
    s = t / t[-1]
    blend, slope = 10 * s**3 - 15 * s**4 + 6 * s**5, (30 * s**2 - 60 * s**3 + 30 * s**4) / t[-1]
    x = start + blend[:, None] * (goal - start)
    for part in (Q, *(S(i) for i in range(4))):
        x[:, part] /= np.linalg.norm(x[:, part], axis=1)[:, None]
    x[:, V] = slope[:, None] * (goal - start)[P]
    x, u, _ = _solve(model, x, np.zeros((count, NU)), np.full(count, STEP), _Options(model.params.tension_min_plan))
    return Plan(t, x, u)


def _at_rest(x):
    """That state as the hover it is meant to be: a planner ends in it but for a rounding, and once round."""
    x = x.copy()
    x[Q] /= np.copysign(np.linalg.norm(x[Q]), x[Q][0])
    for part in (V, W, *(R(i) for i in range(4)), *(A(i) for i in range(4))):
        x[part] = 0
    return x


def _marks(radius):
    """The knots, positions and pitch angles of the thesis's loop, from its bottom at 5 m."""
    z = 5 + radius
    way = [(-10, 5, 0), (-5, 5, 0), (0, 5, 0), (radius, z, -90), (0, z + radius, -180), (-radius, z, -270),
           (0, 5, -360), (5, 5, -360), (10, 5, -360)]
    durations = [2, 2, 0.7, 0.7, 0.7, 0.7, 2, 2]
    knots = np.concatenate([[0], np.cumsum([round(d / STEP) for d in durations])])
    half = [np.radians(pitch) / 2 for *_, pitch in way]
    return knots, [np.array([x, 0.0, h]) for x, h, _ in way], [np.array([np.cos(a), 0, np.sin(a), 0]) for a in half]


def _from_guess(model, path, knots):
    """A whole state and input from the pose of the load and the directions of the cables."""
    rows = np.loadtxt(path, delimiter=",", skiprows=1)
    t = np.linspace(0, rows[-1, 0], knots[-1] + 1)
    rows = make_interp_spline(rows[:, 0], rows[:, 1:], k=3)(t)
    dt = t[1]

    def smooth(values, order=0):
        return savgol_filter(values, 13, 5, deriv=order, delta=dt, axis=0, mode="nearest")

    x, u = np.zeros((len(t), NX)), np.zeros((len(t) - 1, NU))
    x[:, P], x[:, V] = rows[:, :3], smooth(rows[:, :3], 1)
    q = smooth(rows[:, 3:7])
    x[:, Q] = q / np.linalg.norm(q, axis=1)[:, None]
    turn = Rotation.from_quat(x[:, Q], scalar_first=True)
    x[:-1, W] = (turn[:-1].inv() * turn[1:]).as_rotvec() / dt
    params, speed = model.params, np.linalg.norm(x[:, V], axis=1)[:, None]
    needed = params.load_mass * (smooth(rows[:, :3], 2) + [0, 0, params.gravity])  # of the cables, against the air too
    needed += 0.5 * params.air_density * params.load_area * speed * x[:, V]
    pulls = []
    for i in range(4):
        s = smooth(rows[:, 7 + 3 * i:10 + 3 * i])
        s /= np.linalg.norm(s, axis=1)[:, None]
        x[:, S(i)] = s
        x[:, R(i)] = np.cross(s, np.gradient(s, dt, axis=0))
        x[:, A(i)] = np.gradient(x[:, R(i)], dt, axis=0)
        pulls.append(-s)
    for k in range(len(t)):
        force = np.stack([pull[k] for pull in pulls], axis=1)
        tension = np.linalg.lstsq(force, needed[k], rcond=None)[0]
        for i in range(4):
            x[k, T(i)] = np.clip(tension[i], 4.5, 30)
    x[0] = model.hover([-10.0, 0, 5.0])[0]
    x[-1] = model.hover([10.0, 0, 5.0])[0]
    x[-1, Q] *= -1  # once round
    return x, u


def plan_loop(model, guess, radius=3.0, log=False) -> Plan:
    """The loop, a limit more at a time: with free times for its parts, and at last on even steps."""
    knots, positions, attitudes = _marks(radius)
    x, u = _from_guess(model, guess, knots)
    marks = list(zip(knots[1:-1], positions[1:-1], attitudes[1:-1]))
    dt, scales = np.full(knots[-1], STEP), None
    floor = model.params.tension_min_plan
    for options in (_Options(0.0, "none", final=False), _Options(floor, "none", final=False),
                    _Options(floor, "cost", final=False), _Options(floor)):
        x, u, steps = _solve(model, x, u, dt, options, marks, list(np.diff(knots)), scales, log)
        scales = (steps / dt)[knots[:-1]]
        print(f"{options}: a flight of {steps.sum():.2f} s", flush=True)
    t = np.concatenate([[0], np.cumsum(steps)])
    count = round(t[-1] / STEP)
    even = np.linspace(0, t[-1], count + 1)
    x = make_interp_spline(t, x, k=1)(even)
    u = u[np.clip(np.searchsorted(t, even[:-1], side="right") - 1, 0, len(u) - 1)]
    marks = [(int(round(t[knot] / t[-1] * count)), position, attitude) for knot, position, attitude in marks]
    x, u, _ = _solve(model, x, u, np.full(count, STEP), _Options(floor), marks, log=log)
    return Plan(STEP * np.arange(count + 1), x, u)


def main(what):
    model, path = Model(load_params()), DATA / "loop_plan.csv"
    if what == "back":
        plan_transport(model, [10.0, 0, 5], [-10.0, 0, 5], 10.0).save(DATA / "back_plan.csv")
        return 0
    if what == "back_free":
        loop = Plan.load(DATA / "loop_free_plan.csv")
        plan_transport(model, _at_rest(loop.x[-1]), _at_rest(loop.x[0]), 10.0).save(DATA / "back_free_plan.csv")
        return 0
    if what == "loop":
        plan_loop(model, DATA / "loop_guess.csv").save(path)
    elif what != "check":
        sys.exit(__doc__)
    report = check(model, Plan.load(path))
    for name, value in report.values.items():
        print(f"{name:16} {value:10.4f}")
    print("\n".join(report.reasons) or "ok")
    return 0 if report.ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else ""))
