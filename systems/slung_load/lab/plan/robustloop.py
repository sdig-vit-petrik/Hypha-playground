"""The loop, planned for what it costs and how far the load is blown off, with no angle of a cone anywhere: also the hovers at both ends are free.

    J = integral of (P + price * D) dt    P, W: ideal induced power;  D, cm^2: mean square displacement of the load's matter

D is that of hover.py, quasi-static: at each knot the load rests on its cables, whose aircraft give way like springs (what the tracker makes
of them), and is pushed by a wind of `wind` m/s RMS from any side that nobody has told, by `heave` N RMS up or down (a load that is heavier, a dead aircraft), by a wrong mass, wrong lengths, wrong fixes and the
jets of the other aircraft. No cable goes slack within three sigma. The limits are those of plan.py; the loop is its nine marks.

    robustloop.py START.csv OUT.csv [price=1] [wind=9] [heave=3.5] [jets=1] [sigma=3] [mass=2] [hover=3] [jerk=1e-5] [vehicle=FILE] [times=free|kept]
"""
import sys
import time
from dataclasses import replace
from pathlib import Path

import casadi as ca
import numpy as np
from scipy.interpolate import make_interp_spline

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from slung_load import plan as pl                                                    # noqa: E402
from slung_load.model import A, DT, JERK, NU, NX, P, Q, R, S, T, V, W, Model, norm, rotation  # noqa: E402
from slung_load.params import load_params                                            # noqa: E402
from slung_load.rotors import motion                                                 # noqa: E402

DISC, KP = 0.35, 8.0
SOFT = 0.35   # the part of what a jet does to an aircraft that its tracker does not learn in time


def cross(v):
    return ca.vertcat(ca.horzcat(0, -v[2], v[1]), ca.horzcat(v[2], 0, -v[0]), ca.horzcat(-v[1], v[0], 0))


def robustness(model, wind, jets, heave=0.0, place=0.01, length=0.01 / 3**0.5, mass_off=0.05 / 3**0.5, lever=0.02, stiffness=750.0):
    """For one knot, a function of (state, 36 numbers of the compliance C, axes B, thrusts N): K C - 1, D in cm^2, variances of tension."""
    p = model.params
    x, c, b, n = ca.SX.sym("x", NX), ca.SX.sym("c", 36), ca.SX.sym("b", 12), ca.SX.sym("n", 4)
    C, turn = ca.reshape(c, 6, 6), rotation(x[Q])
    soft = p.uav_mass * KP
    hooks = model.hooks(x)[0]
    centre = [hooks[:, i] - p.uav_hook[2] * b[3 * i:3 * i + 3] for i in range(4)]

    def jet(at, j):
        """m/s, of the jet of aircraft j at a place: Plant::air (Bauersfeld et al. 2024), but smooth"""
        up, off = b[3 * j:3 * j + 3], at - centre[j]
        below = -ca.dot(off, up)
        aside = ca.dot(off, off) - below**2
        width = 2 * p.arm
        far = 0.5 * (below / width + 2.5 + ca.sqrt((below / width - 2.5)**2 + 0.1)) + 5.817
        induced = ca.sqrt(ca.fmax(n[j], 1) / (2 * p.air_density * DISC))
        return induced * 10.11 / far / (1 + (2**0.5 - 1) * aside / (width * 0.07668 * far)**2)**2 / (1 + ca.exp(-(below - 0.1) / 0.1))

    K, spread = ca.SX.zeros(6, 6), ca.SX.zeros(6, 6)
    levers, along, across, places = [], [], [], []
    for i in range(4):
        s, r = x[S(i)], turn @ ca.DM(p.load_hooks[i])
        g = x[T(i)] / p.cable_length
        a, t = stiffness * soft / (stiffness + soft), g * soft / (g + soft)
        Ki = t * ca.SX.eye(3) + (a - t) * s @ s.T
        B = ca.horzcat(ca.SX.eye(3), -cross(r))
        K += B.T @ Ki @ B
        K[3:, 3:] += cross(x[T(i)] * s) @ cross(r)                     # the forces stay, the levers turn (the pull is -T s)
        var = place**2
        if jets:                                                       # a jet takes thrust: 1.56 N for each m/s
            var += sum((SOFT * 4 * 0.39 * jet(centre[i], j) / soft)**2 for j in range(4) if j != i)
        spread += B.T @ (var * Ki @ Ki.T + length**2 * a**2 * s @ s.T) @ B
        levers.append(B), along.append(a), places.append(var)
    # what blows and what is weighed wrong
    drag = 0.5 * p.air_density * p.load_area
    side2 = (drag * wind)**2 * (wind**2 + 2 * ca.dot(x[V], x[V])) / 2
    if jets:
        side2 += sum((0.5 * drag * jet(x[P], j)**2)**2 for j in range(4))
    pull = -sum(x[T(i)] * x[S(i)] for i in range(4))                   # of all cables
    spread[:3, :3] += ca.diag(ca.vertcat(side2, side2, heave**2 + 0.01 * side2)) + mass_off**2 * pull @ pull.T
    spread[3:, 3:] += lever**2 * side2 * ca.SX.eye(3)
    cov = C @ spread @ C.T
    body = turn @ ca.diag(ca.DM(p.load_inertia / p.load_mass)) @ turn.T
    off = 1e4 * (ca.trace(cov[:3, :3]) + ca.trace(body @ cov[3:, 3:]))
    tensions = []
    for i in range(4):
        s, B, a = x[S(i)], levers[i], along[i]
        # the load gives way by d = C w: the cable is longer by s.(B d) and pulls more by a times that; its own errors come in twice
        h = a * (s.T @ B @ C)
        own = a**2 * (places[i] + length**2)
        tensions.append((h @ spread @ h.T) - 2 * a * (h @ B.T @ s) * a * (places[i] + length**2) + own)
    speeds = ca.vertcat(*[jet(centre[i], j) for i in range(4) for j in range(4) if j != i])
    return ca.Function("robustness", [x, c, b, n], [ca.vec(K @ C - ca.SX.eye(6)), off, ca.vertcat(*tensions), K, 100 * ca.sqrt(ca.trace(cov[:3, :3])), speeds])


def power_of(model, n):
    return ca.sum1(ca.fmax(n, 0.1)**1.5) / np.sqrt(2 * model.params.air_density * DISC)


def bodies(model, t, x):
    """The axes and thrusts of the aircraft at the knots."""
    try:
        body = motion(model, t, x)
    except ValueError:                                                 # a rough guess: as if the hook were in the middle of the aircraft
        push = np.stack([np.asarray(model.thrust(row)).T for row in x])
        size = np.linalg.norm(push, axis=2)
        return (push / size[..., None]).reshape(len(t), 12), size
    push = make_interp_spline(body.t, body.turn[..., 2] * body.rotors.sum(axis=2)[..., None], k=1)(t)
    size = np.linalg.norm(push, axis=2)
    return (push / size[..., None]).reshape(len(t), 12), size


def compliance(rob, x, b, n):
    C = np.zeros((len(x), 36))
    for k in range(len(x)):
        K = np.asarray(rob(x[k], np.zeros(36), b[k], n[k])[3])
        C[k] = np.linalg.inv(K).ravel(order="F")
    return C


def look(model, plan, wind=9.0, jets=True, **more):
    """What a plan is worth, knot by knot: power W, D cm^2, sigma of the tensions N, tensions, deviation cm, jets m/s."""
    rob = robustness(model, wind, jets, **more)
    b, n = bodies(model, plan.t, plan.x)
    C = compliance(rob, plan.x, b, n)
    out = [rob(plan.x[k], C[k], b[k], n[k]) for k in range(len(plan.t))]
    K = np.stack([np.asarray(o[3]) for o in out])
    return dict(power=np.array([float(power_of(model, ca.DM(v))) for v in n]), off=np.array([float(o[1]) for o in out]),
                sigma=np.sqrt(np.maximum(0, np.array([np.asarray(o[2]).ravel() for o in out]))), tension=np.stack([plan.x[:, T(i).start] for i in range(4)], 1),
                place=np.array([float(o[4]) for o in out]), jets=np.array([np.asarray(o[5]).ravel() for o in out]), thrust=n, K=K,
                stands=np.array([np.linalg.eigvals(k).real.min() for k in K]))


def cones(model, x):
    """Degrees of each cable from the direction of what they all carry together."""
    out = np.zeros((len(x), 4))
    for k, row in enumerate(x):
        pull = -sum(row[T(i)] * row[S(i)] for i in range(4))
        out[k] = [np.degrees(np.arccos(np.clip(-row[S(i)] @ pull / np.linalg.norm(pull), -1, 1))) for i in range(4)]
    return out


EVERY = 3  # the compliance is looked at on each third knot, every 0.15 s: enough for a quarter turn of 0.7 s, and three times cheaper


def solve(model, x, u, dt, marks, lengths, price, wind, jets, heave, sigma, hover, jerk_cost, tension_min=0.5, final=True, log=False, iters=200, ends=True, m=1.0):
    params, count, STEP = model.params, len(u), pl.STEP
    state, inp, step = ca.SX.sym("x", NX), ca.SX.sym("u", NU), ca.SX.sym("dt")
    advance = ca.Function("advance", [state, inp, step], [model.step_sx(state, inp, step)])
    thrust = model.thrust(state)
    path = ca.Function("path", [state], [ca.vertcat(model.limits(state), state[2])])
    rob = robustness(model, wind, jets, heave)
    X, U = ca.MX.sym("X", NX, count + 1), ca.MX.sym("U", NU, count)
    B, N, C = ca.MX.sym("B", 12, count + 1), ca.MX.sym("N", 4, count + 1), ca.MX.sym("C", 36, count // EVERY + 1)
    looked = [round(k * count / (count // EVERY)) for k in range(count // EVERY + 1)]
    free = lengths is not None
    lengths = [count] if lengths is None else lengths
    scale = ca.MX.sym("scale", len(lengths))
    steps = ca.vertcat(*[ca.repmat(scale[j], k, 1) for j, k in enumerate(lengths)]).T * ca.DM(dt).T

    options = pl._Options(tension_min, margin=m)
    limits_low, limits_high = pl._limit_bounds(params, options)
    limits_low[18:22] = [-np.inf] * 4                                   # where a cable leans is not told
    g = [ca.vec(advance.map(count)(X[:, :-1], U, steps) - X[:, 1:]), ca.vec(path.map(count + 1)(X))]
    low = [np.zeros(NX * count), np.tile([*limits_low, 2.1], count + 1)]
    high = [np.zeros(NX * count), np.tile([*limits_high, np.inf], count + 1)]
    # both ends: at rest, level, in their place; the cables carry the load in any way that they like
    rest = ca.Function("rest", [state], [ca.vertcat(model.f(state, np.zeros(NU))[V], model.f(state, np.zeros(NU))[W])])
    for k, last in ((0, x[0]), (count, x[-1])):
        fixed = [*range(3), 4, 5, 6, *range(7, 13)] if ends else [*range(3), 4, 5, 6]
        g += [ca.vertcat(*[X[j, k] for j in fixed]) - last[fixed], rest(X[:, k])]
        g += [ca.vertcat(*[X[j, k] for i in range(4) for part in (R(i), A(i)) for j in range(part.start, part.stop - (k > 0))])]
        low += [np.zeros(len(fixed) + (30 if k == 0 else 22))]
        high += [np.zeros(len(fixed) + (30 if k == 0 else 22))]

    # nothing else holds the lengths of the unit vectors at the start; later on the dynamics keep them
    g += [X[3, 0] - x[0][3], ca.vertcat(*[ca.dot(X[S(i), 0], X[S(i), 0]) - 1 for i in range(4)])]
    low += [np.zeros(5)]
    high += [np.zeros(5)]

    before, axis, after = (ca.SX.sym(name, 12) for name in ("before", "axis", "after"))
    size, squared = ca.SX.sym("size", 4), ca.SX.sym("squared")
    lever, equal, rotor = -params.uav_hook[2], [], []
    for i in range(4):
        j = slice(3 * i, 3 * i + 3)
        bend = (after[j] - 2 * axis[j] + before[j]) / squared
        equal += [(thrust[:, i] + lever * params.uav_mass * bend - size[i] * axis[j]) / 40, ca.dot(axis[j], axis[j]) - 1]
        torque = ca.cross(axis[j], params.uav_inertia[0] * bend + lever * state[T(i)] * state[S(i)])
        share = norm(torque) / (2 * params.arm)
        rotor += [size[i] / 4 - share, size[i] / 4 + share, size[i], -ca.dot(state[S(i)], axis[j]), axis[j][2]]
    body = ca.Function("body", [state, before, axis, after, size, squared], [ca.vertcat(*equal), ca.vertcat(*rotor)])
    between = ((steps[:, :-1] + steps[:, 1:]) / 2)**2
    same, asked = body.map(count - 1)(X[:, 1:-1], B[:, :-2], B[:, 1:-1], B[:, 2:], N[:, 1:-1], between)
    held = ca.Function("held", [state, axis, size], [ca.vertcat(*[(thrust[:, i] - size[i] * axis[3 * i:3 * i + 3]) / 40 for i in range(4)],
                                                                *[ca.dot(axis[3 * i:3 * i + 3], axis[3 * i:3 * i + 3]) - 1 for i in range(4)])])
    rotor_low = [0.05 * params.rotor_max + 3.0 * m, -np.inf, params.thrust_min + 0.3 * m,
                 np.sin(np.radians(params.clearance_deg + 1.5 * m)), np.cos(np.radians(params.tilt_max_deg - m))]
    rotor_high = [np.inf, 0.95 * params.rotor_max - 3.0 * m, params.thrust_max - m, np.inf, np.inf]
    g += [ca.vec(same), held(X[:, 0], B[:, 0], N[:, 0]), held(X[:, -1], B[:, -1], N[:, -1]), ca.vec(asked)]
    low += [np.zeros(16 * (count - 1) + 32), np.tile(rotor_low, 4 * (count - 1))]
    high += [np.zeros(16 * (count - 1) + 32), np.tile(rotor_high, 4 * (count - 1))]
    # how the load gives way
    inverse, off, var, *_ = rob.map(len(looked))(X[:, looked], C, B[:, looked], N[:, looked])
    tensions = ca.vertcat(*[X[T(i), looked] for i in range(4)])
    g += [ca.vec(inverse), ca.vec(tensions**2 - sigma**2 * var) / 20]
    low += [np.zeros(36 * len(looked)), np.zeros(4 * len(looked))]
    high += [np.zeros(36 * len(looked)), np.full(4 * len(looked), np.inf)]

    at_knot = ca.horzcat(steps[0] / 2 + hover, (steps[:, :-1] + steps[:, 1:]) / 2, steps[-1] / 2 + hover)
    watts = ca.sum1(ca.fmax(N, 0.1)**1.5) / np.sqrt(2 * params.air_density * DISC)
    after_start = ca.horzcat(0, ca.cumsum(steps, 1))
    moments = after_start[looked]
    gaps = (moments[1:] - moments[:-1]) / 2
    cost = (ca.dot(at_knot, watts) + price * ca.dot(ca.horzcat(gaps[0] + hover, gaps[:-1] + gaps[1:], gaps[-1] + hover), off)) / 1000
    jerk = [j for i in range(4) for j in range(JERK(i).start, JERK(i).stop)]
    pull = [DT(i).start for i in range(4)]
    change = U[:, 1:] - U[:, :-1]
    cost += jerk_cost * (ca.sumsqr(U) + 3 * ca.sumsqr(change[jerk, :]) + ca.sumsqr(change[pull, :]))
    cost += jerk_cost * ca.sumsqr((B[:, 2:] - 2 * B[:, 1:-1] + B[:, :-2]) / STEP**2)
    for knot, position, attitude in marks:
        cost += 20 * ca.sumsqr(X[P, knot] - position) + 20 * ca.sumsqr(X[Q, knot] - attitude)

    z = ca.veccat(X, U, scale, B, N, C)
    t = np.concatenate([[0], np.cumsum(dt)])
    b0, n0 = bodies(model, t, x)
    z0 = np.concatenate([x.ravel(), u.ravel(), np.ones(len(lengths)), b0.ravel(), n0.ravel(), compliance(rob, x[looked], b0[looked], n0[looked]).ravel()])
    z_low, z_high = np.full(len(z0), -np.inf), np.full(len(z0), np.inf)
    j = NX * (count + 1) + NU * count
    z_low[j:j + len(lengths)], z_high[j:j + len(lengths)] = (0.6, 1.8) if free else (1, 1)
    options_ip = {"ipopt.max_iter": iters, "ipopt.tol": 1e-4, "ipopt.constr_viol_tol": 1e-5, "ipopt.acceptable_tol": 1.0,
                  "ipopt.acceptable_dual_inf_tol": 1.0, "ipopt.acceptable_compl_inf_tol": 1e-2, "ipopt.acceptable_constr_viol_tol": 1e-5,
                  "ipopt.acceptable_obj_change_tol": 5e-4, "ipopt.acceptable_iter": 5, "ipopt.mu_strategy": "monotone", "ipopt.mu_init": 1e-2, "ipopt.bound_push": 1e-3, "ipopt.bound_frac": 1e-3,
                  "ipopt.mumps_pivot_order": 0, "ipopt.print_level": 5 if log else 0, "print_time": False, "ipopt.sb": "yes"}
    solver = ca.nlpsol("plan", "ipopt", {"x": z, "f": cost, "g": ca.veccat(*g)}, options_ip)
    low, high = np.concatenate(low), np.concatenate(high)
    started = time.time()
    result = solver(x0=z0, lbx=z_low, ubx=z_high, lbg=low, ubg=high)
    stats, values = solver.stats(), np.asarray(result["g"]).ravel()
    broken = max((low - values).max(), (values - high).max())
    print(f"  {stats['return_status']} after {stats['iter_count']} steps, {time.time() - started:.0f} s, broken by {broken:.1e}, cost {float(result['f']):.3f}", flush=True)
    if not broken < (1e-4 if final else 3e-2):
        raise RuntimeError("the planner did not converge")
    z = np.asarray(result["x"]).ravel()
    cut = NX * (count + 1)
    return z[:cut].reshape(-1, NX), z[cut:cut + NU * count].reshape(-1, NU), np.repeat(z[j:j + len(lengths)], lengths) * dt


def marks_of(plan, radius=3.0):
    """The marks of plan.py, at the knots at which this plan passes them."""
    _, positions, attitudes = pl._marks(radius)
    far = np.stack([((plan.x[:, P] - p)**2).sum(1) + ((plan.x[:, Q] - q)**2).sum(1) for p, q in zip(positions, attitudes)])
    # the knots in this order that are nearest to all marks together
    count = far.shape[1]
    best, back = far[0].copy(), []
    best[1:] = np.inf
    for row in far[1:]:
        gone = np.minimum.accumulate(np.concatenate([[np.inf], best[:-1]]))
        back.append([int(np.argmin(best[:k])) if k else 0 for k in range(count)])
        best = gone + row
    knots = [count - 1]
    for row in reversed(back):
        knots.append(row[knots[-1]])
    knots.reverse()
    return np.array(knots), positions, attitudes


def resample(t, x, u, step=pl.STEP):
    count = round(t[-1] / step)
    even = np.linspace(0, t[-1], count + 1)
    return make_interp_spline(t, x, k=1)(even), u[np.clip(np.searchsorted(t, even[:-1], side="right") - 1, 0, len(u) - 1)]


def report(model, plan, wind=9.0, heave=3.5):
    s, c = look(model, plan, wind, heave=heave), cones(model, plan.x)
    margin = (s["tension"] / np.maximum(s["sigma"], 1e-9)).min()
    print(f"  {plan.t[-1]:.2f} s, power {s['power'].mean():.0f} W, energy {np.trapezoid(s['power'], plan.t) / 1000:.2f} kJ, off RMS {np.sqrt(np.mean(s['place']**2)):.2f} cm "
          f"(most {s['place'].max():.1f}), least T {s['tension'].min():.2f} N, least T/sigma {margin:.2f}, stands {s['stands'].min():.2f}, jets most {s['jets'].max():.1f} m/s, "
          f"mean {s['jets'].max(1).mean():.2f}\n  cones: start {c[0].round(1)}, end {c[-1].round(1)}, mean over the four from {c.mean(1).min():.0f} to {c.mean(1).max():.0f}", flush=True)
    return s, c


def main():
    given = dict(price=1.0, wind=9.0, heave=3.5, jets=1, sigma=3.0, mass=2.0, hover=3.0, jerk=1e-5, vehicle="", log=0, times="free")
    for word in sys.argv[3:]:
        key, value = word.split("=")
        given[key] = type(given[key])(value)
    params = load_params(Path(given["vehicle"])) if given["vehicle"] else load_params()
    if given["mass"] != 2.0:
        params = replace(params, load_mass=given["mass"], load_inertia=params.load_inertia * given["mass"] / 2)
    model = Model(params)
    start = pl.Plan.load(sys.argv[1])
    print(sys.argv[2], given, flush=True)
    report(model, start, given["wind"], given["heave"])
    knots, positions, attitudes = marks_of(start)
    marks = [m for m in zip(knots[1:-1], positions[1:-1], attitudes[1:-1])]
    x, u, dt = start.x.copy(), start.u.copy(), np.diff(start.t)
    common = dict(price=given["price"], wind=given["wind"], jets=bool(given["jets"]), heave=given["heave"], sigma=given["sigma"], hover=given["hover"], jerk_cost=given["jerk"], log=bool(given["log"]))
    if given["times"] == "free":  # else those of the start are kept
        x, u, dt = solve(model, x, u, dt, marks, list(np.diff(knots)), final=False, iters=250, **common)
    steps = dt
    t = np.concatenate([[0], np.cumsum(steps)])
    print(f"  a flight of {t[-1]:.2f} s", flush=True)
    x, u = resample(t, x, u)
    count = len(u)
    marks = [(int(round(t[k] / t[-1] * count)), p, a) for k, p, a in marks]
    x, u, _ = solve(model, x, u, np.full(count, pl.STEP), marks, None, iters=200, **common)
    plan = pl.Plan(pl.STEP * np.arange(count + 1), x, u)
    plan.save(sys.argv[2])
    report(model, plan, given["wind"], given["heave"])
    r = pl.check(model, plan)
    print("  " + ("ok" if r.ok else "; ".join(r.reasons)), {k: round(v, 2) for k, v in r.values.items()}, flush=True)


if __name__ == "__main__":
    main()
