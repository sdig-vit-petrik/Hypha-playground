"""The load alone below hooks whose motion is given: many loads at once (first index)."""
import numpy as np

from dyn import G


def turn(q, v):
    """q (B, 4), v (..., 3) broadcast against (B, n, 3)."""
    w, u = q[:, None, :1], q[:, None, 1:]
    t = 2 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def step(m, p, q, v, w, hooks, hooks_v, dt, damp=(0., 0.), slack_ok=True):
    """hooks, hooks_v: (n, 3) or (B, n, 3) of the aircraft. damp: artificial, 1/s, on speed and rate."""
    lever = turn(q, m.hooks[None])
    ww = turn(q, w[:, None])[:, 0]
    along = p[:, None] + lever - hooks
    speed = v[:, None] + np.cross(ww[:, None], lever) - hooks_v
    length = np.linalg.norm(along, axis=2)
    d = along / np.maximum(length, 1e-9)[..., None]
    stretch = length - m.length
    T = np.maximum(m.stiffness * stretch + m.damping * (speed * d).sum(2), 0) * (stretch > 0)
    f = -(T[..., None] * d)
    a = f.sum(1) / m.load_mass - [0, 0, G] - 0.5 * m.air * 0.1 * np.linalg.norm(v, axis=1)[:, None] * v / m.load_mass - damp[0] * v
    back = q * [1, -1, -1, -1]
    torque = np.cross(m.hooks[None], turn(back, f)).sum(1)
    J = np.array(m.load_inertia)
    v = v + dt * a
    w = w + dt * ((torque - np.cross(w, J * w)) / J - damp[1] * w)
    p = p + dt * v
    angle = np.linalg.norm(w, axis=1) * dt
    s = np.where(angle > 1e-9, np.sin(angle / 2) / np.maximum(angle, 1e-12), 0.5) * dt
    r0, r = np.cos(angle / 2), s[:, None] * w
    q = np.concatenate([(q[:, 0] * r0 - (q[:, 1:] * r).sum(1))[:, None], q[:, :1] * r + r0[:, None] * q[:, 1:] + np.cross(q[:, 1:], r)], axis=1)
    return p, q / np.linalg.norm(q, axis=1)[:, None], v, w, T
