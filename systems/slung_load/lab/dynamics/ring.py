"""Steady loops: the load goes round a vertical circle for ever, and the aircraft do what that takes, periodically.

One node is the load's place on the circle, its attitude and the pull of each cable; where the aircraft are and what they have
to thrust follows, with the hook below its centre of mass. So a loop for any machine is found in seconds, not minutes. The limits are those of config/vehicle.toml."""
import casadi as ca
import numpy as np

from dyn import G, OUT, Machine, turn_of
from paths import state, wants

LIMITS = dict(tension_min=4.0, thrust_min=12.0, thrust_max=100.0, clearance=15.0, tilt=75.0, load_clearance=5.0, separation=0.9, rotor_part=0.95)


def _rot(q):
    w, x, y, z = q[0], q[1], q[2], q[3]
    return ca.vertcat(ca.horzcat(1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
                      ca.horzcat(2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
                      ca.horzcat(2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))


def _mul(p, q):
    return ca.vertcat(p[0] * q[0] - ca.dot(p[1:], q[1:]), p[0] * q[1:] + q[0] * p[1:] + ca.cross(p[1:], q[1:]))


def _norm(v, e=1e-8):
    return ca.sqrt(ca.dot(v, v) + e)


def _nodes(m, goal, lim):
    """What holds at one node, from it and its two neighbours on either side."""
    n, size = m.n, 5 + 9 * m.n
    Z = [ca.SX.sym(f"z{j}", size) for j in range(5)]
    P, least, radius, K = (ca.SX.sym(c) for c in ("P", "least", "radius", "K"))
    h, c = P / K, 2
    phi, q = [z[0] for z in Z], [z[1:5] for z in Z]
    f = [[10 * z[5 + 3 * i:8 + 3 * i] for i in range(n)] for z in Z]
    H = [[z[5 + 3 * n + 3 * i:8 + 3 * n + 3 * i] for i in range(n)] for z in Z]
    S = [[10 * z[5 + 6 * n + 3 * i:8 + 6 * n + 3 * i] for i in range(n)] for z in Z]
    p = [ca.vertcat(radius * ca.sin(a), 0, -radius * ca.cos(a)) for a in phi]

    def d1(y):
        return (8 * (y[3] - y[1]) - (y[4] - y[0])) / (12 * h)

    def d2(y):
        return (-y[4] + 16 * y[3] - 30 * y[2] + 16 * y[1] - y[0]) / (12 * h * h)

    def drag(area, v):
        return -0.5 * m.air * area * _norm(v) * v

    gz, J, R = ca.DM([0, 0, G]), ca.DM(m.load_inertia), _rot(q[c])
    conj = ca.vertcat(q[c][0], -q[c][1:])
    w, wd = 2 * _mul(conj, d1(q))[1:], 2 * _mul(conj, d2(q))[1:]
    force = sum(f[c])
    torque = sum(ca.cross(ca.DM(m.hooks[i]), R.T @ f[c][i]) for i in range(n))
    equal = [(m.load_mass * (d2(p) + gz) - force - drag(0.10, d1(p))) / 10, J * wd + ca.cross(w, J * w) - torque, ca.dot(q[c], q[c]) - 1]
    g, lo, hi = [phi[3] - phi[2]], [0.02], [0.6]
    cost, power = 1e-3 * ca.dot(wd, wd), 0
    up = [[t / _norm(t) for t in row] for row in S]
    for i in range(n):
        T, size_ = _norm(f[c][i]), _norm(S[c][i])
        along = f[c][i] / T
        equal.append(p[c] + R @ ca.DM(m.hooks[i]) + (m.length[i] + T / m.stiffness[i]) * along - H[c][i])
        Hi = [row[i] for row in H]
        bend = d2([row[i] for row in up])
        equal.append((m.mass * (d2(Hi) + m.lever * bend + gz) + f[c][i] - drag(0.05, d1(Hi)) - S[c][i]) / 10)
        share = _norm(ca.cross(up[c][i], m.inertia[0] * bend - m.lever * f[c][i])) / 0.5
        g += [T / 10 - (least if goal == "tension" else 0), size_ / 10, ca.dot(along, up[c][i]), up[c][i][2], ca.dot(R[:, 2], along), (size_ / 4 + share) / 10,
              (size_ / 4 - share) / 10]
        lo += [0 if goal == "tension" else lim["tension_min"] / 10, lim["thrust_min"] / 10, np.sin(np.radians(lim["clearance"])), np.cos(np.radians(lim["tilt"])),
               np.sin(np.radians(lim["load_clearance"])), -np.inf, 0.05 * m.rotor_max / 10]
        hi += [np.inf, lim["thrust_max"] / 10, np.inf, np.inf, np.inf, lim["rotor_part"] * m.rotor_max / 10, np.inf]
        for j in range(i + 1, n):
            g.append(_norm(H[c][i] - H[c][j]))
            lo.append(lim["separation"])
            hi.append(np.inf)
        power += (size_ / 10)**1.5
        change = (f[3][i] - f[2][i]) / 10 / h
        twitch = (up[4][i] - 3 * up[3][i] + 3 * up[2][i] - up[1][i]) / h**3  # sees what goes to and fro from node to node
        cost += 1e-5 * ca.dot(bend, bend) + 3e-6 * ca.dot(twitch, twitch) + 1e-3 * ca.dot(change, change)
    power /= n * ((m.mass + m.load_mass / n) * G / 10)**1.5
    E = ca.vertcat(*equal)
    return ca.Function("node", [*Z, P, least, radius, K], [E, ca.vertcat(*g), power, cost]), E.numel(), np.array(lo), np.array(hi)


def _guess(m, radius, K, T0, cone, seed):
    n, ph = m.n, 2 * np.pi * np.arange(K) / K
    rng = np.random.default_rng(seed)
    jit = np.zeros((n, 2)) if seed is None else rng.normal(0, 0.15, (n, 2))
    Z = np.zeros((K, 5 + 9 * n))
    Z[:, 0], Z[:, 1], Z[:, 3] = ph, np.cos(ph / 2), -np.sin(ph / 2)
    H = np.zeros((K, n, 3))
    W = (2 * np.pi / T0)**2 * radius
    for k in range(K):
        R, dirs = turn_of(Z[k, 1:5]), []
        for i in range(n):
            az, c = np.arctan2(m.hooks[i, 1], m.hooks[i, 0]), np.radians(cone) + jit[i, 0]
            az = np.arctan2(np.sin(az), 0.35 * np.cos(az)) + jit[i, 1]
            dirs.append(R @ [np.sin(c) * np.cos(az), np.sin(c) * np.sin(az), np.cos(c)])
            H[k, i] = radius * np.array([np.sin(ph[k]), 0, -np.cos(ph[k])]) + R @ m.hooks[i] + m.length[i] * dirs[-1]
        D = np.array(dirs).T
        t = np.maximum(np.linalg.pinv(D) @ (m.load_mass * (W * np.array([-np.sin(ph[k]), 0, np.cos(ph[k])]) + [0, 0, G])), 5)
        Z[k, 5:5 + 3 * n] = (D * t).T.ravel() / 10
    a = (np.roll(H, -1, 0) - 2 * H + np.roll(H, 1, 0)) / (T0 / K)**2
    Z[:, 5 + 3 * n:5 + 6 * n] = H.reshape(K, -1)
    Z[:, 5 + 6 * n:] = (m.mass * (a + [0, 0, G]) / 10 + Z[:, 5:5 + 3 * n].reshape(K, n, 3)).reshape(K, -1)
    return Z


def solve(m: Machine, radius=3.0, goal="power", period=None, nodes=64, start=None, cone=65.0, limits=None, seed=None, iters=300, first=3.0, seconds=600):
    """goal: power, period (the shortest) or tension (the greatest least tension). period: fixed, or None for free.
    start: the result of another solve of a machine alike. Returns a dictionary, with ok = whether the limits hold."""
    lim, n, K = {**LIMITS, **(limits or {})}, m.n, nodes
    node, equals, lo, hi = _nodes(m, goal, lim)
    size = 5 + 9 * n
    Z, P, least = ca.MX.sym("Z", size, K), ca.MX.sym("P"), ca.MX.sym("least")


    def shifted(j):
        flip = np.ones((size, K))
        add = np.zeros((size, K))
        idx = (np.arange(K) + j) % K
        out = np.arange(K) + j
        flip[1:5, (out < 0) | (out >= K)] = -1
        add[0, out < 0], add[0, out >= K] = -2 * np.pi, 2 * np.pi
        return Z[:, idx.tolist()] * ca.DM(flip) + ca.DM(add)

    E, g, power, cost = node.map(K)(*[shifted(j) for j in (-2, -1, 0, 1, 2)], P, least, radius, K)
    power, cost = ca.sum2(power) / K, ca.sum2(cost) / K
    aim = {"power": power, "period": P, "tension": -least * 10 / (m.load_mass * G / n)}[goal] + 0.01 * cost
    first = period or first
    guess = _guess(m, radius, K, first, cone, seed) if start is None else start["Z"]
    first = first if start is None or period else start["period"]
    lbx, ubx = np.full(size * K + 2, -np.inf), np.full(size * K + 2, np.inf)
    lbx[0] = ubx[0] = 0
    lbx[-2:], ubx[-2:] = [period or 0.8, 0], [period or 8, np.inf]
    S = ca.nlpsol("ring", "ipopt", {"x": ca.veccat(Z, P, least), "f": aim, "g": ca.veccat(E, g)},
                  {"ipopt.print_level": 0, "print_time": False, "ipopt.sb": "yes", "ipopt.max_iter": iters, "ipopt.tol": 1e-5, "ipopt.mu_strategy": "adaptive",
                   "ipopt.acceptable_tol": 1e-2, "ipopt.acceptable_constr_viol_tol": 1e-4, "ipopt.acceptable_obj_change_tol": 1e-4, "ipopt.acceptable_iter": 6,
                   "ipopt.mumps_pivot_order": 0, "ipopt.max_wall_time": float(seconds)})
    low, high = np.concatenate([np.zeros(equals * K), np.tile(lo, K)]), np.concatenate([np.zeros(equals * K), np.tile(hi, K)])
    r = S(x0=np.concatenate([guess.ravel(), [first, 0.4]]), lbx=lbx, ubx=ubx, lbg=low, ubg=high)
    v, gv = np.asarray(r["x"]).ravel(), np.asarray(r["g"]).ravel()
    broken = max((low - gv).max(), (gv - high).max())
    V = v[:-2].reshape(K, size)
    f, H, s = 10 * V[:, 5:5 + 3 * n].reshape(K, n, 3), V[:, 5 + 3 * n:5 + 6 * n].reshape(K, n, 3), 10 * V[:, 5 + 6 * n:].reshape(K, n, 3)
    thrust = np.linalg.norm(s, axis=2)
    unit = n * ((m.mass + m.load_mass / n) * G)**1.5
    return dict(ok=bool(broken < 1e-3), broken=broken, status=S.stats()["return_status"], iters=S.stats()["iter_count"], period=v[-2], Z=V,
                power=float((thrust**1.5).sum() / K / unit), tension=np.linalg.norm(f, axis=2), thrust=thrust, hooks=H, phi=V[:, 0], q=V[:, 1:5], pulls=f,
                thrusts=s, radius=radius)


def path(m, s, dt=0.005):
    """A steady loop on a fine even grid: period, load (K, 13) and wants (K, n, 21), both periodic."""
    K, P = len(s["phi"]), s["period"]
    fine = round(P / dt)
    dt = P / fine
    te, tn = np.arange(fine) / fine, np.arange(K) / K

    def fourier(y, anti=False):
        """Through the nodes, as a trigonometric series."""
        shift = np.exp(-1j * np.pi * tn).reshape(-1, *([1] * (y.ndim - 1))) if anti else 1.0
        c = np.fft.fft(y * shift, axis=0) / K
        freq = np.fft.fftfreq(K, 1 / K)
        if K % 2 == 0:
            c[K // 2] *= 0
        E = np.exp(2j * np.pi * np.outer(te, freq))
        out = np.tensordot(E, c, axes=(1, 0))
        back = np.exp(1j * np.pi * te).reshape(-1, *([1] * (y.ndim - 1))) if anti else 1.0
        return (out * back).real

    phi = fourier(s["phi"] - 2 * np.pi * tn) + 2 * np.pi * te
    q = fourier(s["q"], anti=True)
    q /= np.linalg.norm(q, axis=1)[:, None]
    pulls = fourier(s["pulls"])
    load = np.zeros((fine, 13))
    load[:, 0], load[:, 2], load[:, 3:7] = s["radius"] * np.sin(phi), -s["radius"] * np.cos(phi), q
    load[:, 7:10] = (np.roll(load[:, :3], -1, 0) - np.roll(load[:, :3], 1, 0)) / (2 * dt)
    before, after = np.roll(q, 1, 0), np.roll(q, -1, 0)
    before[0] *= -1
    after[-1] *= -1
    qd = (after - before) / (2 * dt)
    for k in range(fine):
        w, v = q[k, 0], q[k, 1:]
        load[k, 10:] = 2 * (w * qd[k, 1:] - qd[k, 0] * v - np.cross(v, qd[k, 1:]))
    hooks = np.zeros((fine, m.n, 3))
    for k in range(fine):
        R = turn_of(q[k])
        for i in range(m.n):
            T = np.linalg.norm(pulls[k, i])
            hooks[k, i] = load[k, :3] + R @ m.hooks[i] + (m.length[i] + T / m.stiffness[i]) * pulls[k, i] / T
    ups = fourier(s["thrusts"])
    return dt, load, wants(m, dt, hooks, -pulls, periodic=True, ups=ups / np.linalg.norm(ups, axis=2)[..., None])
