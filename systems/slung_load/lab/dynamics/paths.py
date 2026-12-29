"""From the paths of the hooks and the pulls of the cables to what each aircraft has to do as a whole body, for any number of
aircraft, and the whole state of the Rig on such a path."""
import numpy as np
from scipy.interpolate import make_interp_spline
from scipy.linalg import solve_banded

from dyn import G, MIX, NOTHING, Machine, rotors, to_body, turn_of


def directions(needed, k, periodic=False):
    """Unit vectors z with size * z = needed + k * second difference of z (tools/slung_load/rotors.py), at rest at the ends or periodic."""
    size = np.linalg.norm(needed, axis=1)
    z = needed / size[:, None]
    for _ in range(200):
        if periodic:  # three turns around, the middle one counts
            many = np.tile(needed, (3, 1))
            s3 = np.tile(size, 3)
        else:
            many, s3 = needed, size
        bands = np.zeros((3, len(many)))
        bands[0, 2:], bands[1], bands[2, :-2] = -k, s3 + 2 * k, -k
        bands[1, [0, -1]] = s3[[0, -1]]
        new = solve_banded((1, 1), bands, many)
        if periodic:
            new = new[len(needed):2 * len(needed)]
        new /= np.linalg.norm(new, axis=1)[:, None]
        if periodic:
            bend = np.roll(new, -1, 0) - 2 * new + np.roll(new, 1, 0)
        else:
            bend = np.zeros_like(new)
            bend[1:-1] = new[2:] - 2 * new[1:-1] + new[:-2]
        size = (new * (needed + k * bend)).sum(1)
        if size.min() <= 0:
            raise ValueError("thrust points down")
        change, z = np.abs(new - z).max(), new
        if change < 1e-9:
            break
    return z, size


def derivative(v, dt, periodic):
    if periodic:
        return (np.roll(v, -1, 0) - np.roll(v, 1, 0)) / (2 * dt)
    return np.gradient(v, dt, axis=0, edge_order=2)


def wants(m: Machine, dt, hooks, pulls, periodic=False, ups=None):
    """hooks: of the aircraft, with the cable's stretch in them, (K, n, 3) every dt; pulls: on the aircraft;
    ups: the directions of the thrusts, if they are known. Returns (K, n, 21)."""
    K = len(hooks)
    w = np.zeros((K, m.n, 21))
    for i in range(m.n):
        h, f = hooks[:, i], pulls[:, i]
        if periodic:
            a = (np.roll(h, -1, 0) - 2 * h + np.roll(h, 1, 0)) / dt**2
        else:
            a = np.zeros_like(h)
            a[1:-1] = (h[2:] - 2 * h[1:-1] + h[:-2]) / dt**2
        v = derivative(h, dt, periodic)
        against = -0.5 * m.air * 0.05 * np.linalg.norm(v, axis=1)[:, None] * v / m.mass  # the drag, which the tracker is told as acceleration
        needed = m.mass * (a - against + [0, 0, G]) - f
        up = directions(needed, m.lever * m.mass / dt**2, periodic)[0] if ups is None else ups[:, i]
        centre = h + m.lever * up
        v = derivative(centre, dt, periodic)
        turning = derivative(up, dt, periodic)
        if periodic:
            bend = (np.roll(up, -1, 0) - 2 * up + np.roll(up, 1, 0)) / dt**2
        else:
            bend = np.zeros_like(up)
            bend[1:-1] = (up[2:] - 2 * up[1:-1] + up[:-2]) / dt**2
        w[:, i] = np.hstack([centre, v, a - against + m.lever * bend, f, up, np.cross(up, turning), np.cross(up, bend)])
    return w


def at(w, dt, t):
    s = min(max(t / dt, 0), len(w) - 1)
    k = min(int(s), len(w) - 2)
    v = (1 - (s - k)) * w[k] + (s - k) * w[k + 1]
    v[:, 12:15] /= np.linalg.norm(v[:, 12:15], axis=1)[:, None]
    return v


def state(m: Machine, load, want):
    """The Rig on its path: load = position, attitude, velocity, body rate (13), want = (n, 21)."""
    x = np.zeros(m.nx)
    x[:13] = load
    for i in range(m.n):
        c, v, a, f, up, rate, spin = want[i].reshape(7, 3)
        q = np.array([1 + up[2], *np.cross([0, 0, 1], up)])
        q /= np.linalg.norm(q)
        thrust = np.linalg.norm(m.mass * (a + np.array([0, 0, G])) - f)
        J = np.array(m.inertia)
        w = to_body(q, rate)
        w[2] = 0
        torque = J * to_body(q, spin) - np.cross([0, 0, -m.lever], to_body(q, f))
        torque[2] = 0
        r = np.maximum(rotors(thrust, torque), 0)
        b = 13 * (i + 1)
        x[b:b + 13] = [*c, *q, *v, *w]
        x[13 * (m.n + 1) + 4 * i:][:4] = 800 * np.sqrt(r / m.rotor_max)
    return x


def fine(t, y, dt, k=5):
    grid = np.arange(0, round(t[-1] / dt) + 1) * dt
    return grid, make_interp_spline(t, y, k=k)(np.minimum(grid, t[-1]))


def from_plan(m, path, dt=0.005):
    """A plan of tools/slung_load/plan.py: times, load (K, 13) and wants (K, 4, 21)."""
    rows = np.loadtxt(path, delimiter=",", skiprows=1)
    t, x = rows[:, 0], rows[:, 1:54]
    hooks, pulls = np.zeros((len(t), 4, 3)), np.zeros((len(t), 4, 3))
    for k in range(len(t)):
        R = turn_of(x[k, 3:7])
        for i in range(4):
            s, T = x[k, 13 + 10 * i:16 + 10 * i], x[k, 22 + 10 * i]
            hooks[k, i] = x[k, :3] + R @ m.hooks[i] - (m.length[i] + T / m.stiffness[i]) * s
            pulls[k, i] = T * s
    grid, hooks = fine(t, hooks, dt)
    _, pulls = fine(t, pulls, dt, 3)
    _, load = fine(t, x[:, :13], dt, 3)
    load[:, 3:7] /= np.linalg.norm(load[:, 3:7], axis=1)[:, None]
    return grid, load, wants(m, dt, hooks, pulls)
