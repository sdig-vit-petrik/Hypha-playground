"""The Rig from Python: machines with any number of aircraft, their hover, their linearisation and their flights.

    lab/dynamics/build.sh, then with the Python of the tools and PYTHONPATH=systems/slung_load/lab/dynamics
"""
import ctypes
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
OUT = ROOT / "build/lab/dynamics"
_lib = ctypes.CDLL(str(OUT / "librig.dylib"))
_D = ctypes.POINTER(ctypes.c_double)
G = 9.81
LAW = dict(position=8., velocity=5., tilt=220., tilt_rate=26., heading_rate=4., share=0., moment=1., late=0, limits=1.)
NOTHING = np.array([-1., -1, 0, 0, 0, -1, 0])


def _p(a):
    return None if a is None else a.ctypes.data_as(_D)


def _c(a):
    return np.ascontiguousarray(a, dtype=float)


_d = ctypes.c_double


@dataclass
class Machine:
    """A load below n aircraft. Lists are for each aircraft; a number is for all of them."""
    n: int = 4
    load_mass: float = 2.0
    load_inertia: tuple = (0.06, 0.06, 0.12)
    ring: float = 0.2 * 2**0.5     # radius of the ring of hooks on the load
    height: float = 0.05           # of the hooks above the load's middle
    phase: float = None            # of the first hook; None: pi / n, so that four are as in vehicle.toml
    mass: float = 4.0
    inertia: tuple = (0.05, 0.05, 0.09)
    lever: float = 0.15            # the aircraft's hook below its centre of mass
    length: object = 3.0
    stiffness: object = 500.0
    damping: object = 20.0
    lag: float = 0.03
    air: float = 1.225
    rotor_max: float = 27.5
    wind: tuple = (0, 0, 0)
    push: tuple = (0, 0, 0)
    cut: tuple = ()                # aircraft without a cable
    dead: tuple = ()               # aircraft without rotors
    hooks: object = None           # (n, 3) in place of the ring

    def __post_init__(self):
        if self.hooks is None:
            phase = np.pi / self.n if self.phase is None else self.phase
            a = phase - 2 * np.pi * np.arange(self.n) / self.n
            self.hooks = np.stack([self.ring * np.cos(a), self.ring * np.sin(a), np.full(self.n, self.height)], axis=1)
        self.hooks = np.asarray(self.hooks, float)
        for name in ("length", "stiffness", "damping"):
            setattr(self, name, np.broadcast_to(np.asarray(getattr(self, name), float), self.n).copy())

    @property
    def nx(self):
        return 13 * (self.n + 1) + 4 * self.n

    @property
    def ne(self):
        return 12 * (self.n + 1) + 4 * self.n

    @property
    def params(self):
        p = [G, self.load_mass, *self.load_inertia, 0.25, self.rotor_max, 0.016, 800., self.lag, self.air, 0.10, 0.05, *self.wind, *self.push]
        for i in range(self.n):
            p += [self.mass, *self.inertia, 0, 0, -self.lever, *self.hooks[i], self.length[i], self.stiffness[i], self.damping[i],
                  float(i not in self.dead), float(i in self.cut)]
        return np.array(p, float)

    def but(self, **changes):
        return replace(self, **changes)

    # ---------------------------------------------------------------------------------------------- the simulator
    def accelerations(self, x):
        a, x = np.zeros(6 * (self.n + 1)), _c(x)
        _lib.rig_accelerations(self.n, _p(self.params), _p(x), _p(a))
        return a.reshape(-1, 6)

    def lines(self, xs):
        xs = _c(np.atleast_2d(xs))
        t, l = np.zeros((len(xs), self.n)), np.zeros((len(xs), self.n))
        _lib.rig_lines(self.n, _p(self.params), _p(xs), len(xs), _p(t), _p(l))
        return t, l

    def fly(self, x, commands, steps, dt=1e-3, hold=1, every=1):
        x, commands = _c(x).copy(), _c(np.atleast_2d(commands))
        out = np.zeros((-(-steps // every), self.nx))
        _lib.rig_fly(self.n, _p(self.params), _p(x), _p(commands), len(commands), hold, steps, _d(dt), _p(out), every)
        return out, x

    def linear(self, x, commands, steps=1, dt=1e-3, eps=1e-6):
        """The map over `steps` steps in the error coordinates, and what the commands do in that time."""
        a, b = np.zeros((self.ne, self.ne)), np.zeros((self.ne, 4 * self.n))
        x, commands = _c(x), _c(commands)
        _lib.rig_jacobian(self.n, _p(self.params), _p(x), _p(commands), steps, _d(dt), _d(eps), _p(a), _p(b))
        return a, b

    def plus(self, x, e):
        x, e, y = _c(x), _c(e), np.zeros(self.nx)
        _lib.rig_plus(self.n, _p(self.params), _p(x), _p(e), _p(y))
        return y

    def minus(self, y, x):
        x, y, e = _c(x), _c(y), np.zeros(self.ne)
        _lib.rig_minus(self.n, _p(self.params), _p(y), _p(x), _p(e))
        return e

    def track(self, x, wants, dtw, steps, t0=0., dt=1e-3, law=None, moments=NOTHING, every=1):
        """The aircraft on their paths `wants` (times, n, 21), each alone. Returns states, commands and the last state."""
        law = _c([{**LAW, **(law or {})}[k] for k in LAW])
        x, wants, moments = _c(x).copy(), _c(wants), _c(moments)
        rows = -(-steps // every)
        out, com = np.zeros((rows, self.nx)), np.zeros((rows, 4 * self.n))
        _lib.loop_fly(self.n, _p(self.params), _p(law), _p(wants), len(wants), _d(dtw), _p(moments), _p(x), _d(t0), steps, _d(dt), _p(out),
                      every, _p(com))
        return out, com, x

    def track_linear(self, x, wants, dtw, steps, t0=0., dt=1e-3, law=None, eps=1e-6):
        law = _c([{**LAW, **(law or {})}[k] for k in LAW])
        a, x, wants = np.zeros((self.ne, self.ne)), _c(x), _c(wants)
        _lib.loop_jacobian(self.n, _p(self.params), _p(law), _p(wants), len(wants), _d(dtw), _p(x), _d(t0), steps, _d(dt), _d(eps), _p(a))
        return a

    def feedback(self, x, x_ref, u_ref, gains, steps, hold=1, dt=1e-3, far=5., moments=NOTHING, every=10):
        x, x_ref, u_ref, gains = _c(x).copy(), _c(np.atleast_2d(x_ref)), _c(np.atleast_2d(u_ref)), _c(gains)
        gains = gains.reshape(len(x_ref), 4 * self.n, self.ne)
        out, moments = np.full((-(-steps // every), self.nx), np.nan), _c(moments)
        flown = _lib.feedback_fly(self.n, _p(self.params), _p(x), _p(x_ref), _p(u_ref), _p(gains), len(x_ref), hold, steps, _d(dt), _d(far),
                                  _p(out), every, _p(moments))
        return out, x, flown

    # ------------------------------------------------------------------------------------------------- the hover
    def hover(self, cone_deg=29.0, load=(0, 0, 5.), skew_deg=0.):
        """At rest, level, all cables leaning outwards alike: the state and the rotor thrusts. For rings of alike hooks.
        skew: the lean is turned from outwards to one side and to the other in turn."""
        out = self.hooks[:, :2] / np.linalg.norm(self.hooks[:, :2], axis=1)[:, None]
        side = np.stack([-out[:, 1], out[:, 0]], axis=1) * ((-1.)**np.arange(self.n))[:, None]
        cone, skew = np.radians(cone_deg), np.radians(np.broadcast_to(skew_deg, self.n))[:, None]
        ups = np.hstack([np.sin(cone) * (np.cos(skew) * out + np.sin(skew) * side), np.full((self.n, 1), np.cos(cone))])
        return self.hover_on(ups, np.full(self.n, self.load_mass * G / self.n / np.cos(cone)), load)

    def hover_on(self, ups, pulls, load=(0, 0, 5.), attitude=(1, 0, 0, 0)):
        """At rest on cables with these directions (up along the cable) and pulls; whether the load is in balance is up to the caller."""
        x = np.zeros(self.nx)
        x[:7] = [*load, *attitude]
        u = np.zeros((self.n, 4))
        for i in range(self.n):
            s, pull = np.asarray(ups[i]), pulls[i]
            thrust = np.array([0, 0, self.mass * G]) + pull * s
            up = thrust / np.linalg.norm(thrust)
            axis = np.cross([0, 0, 1], up)
            q = np.array([1 + up[2], *axis])
            hook = np.asarray(load) + turn_of(attitude) @ self.hooks[i] + (self.length[i] + pull / self.stiffness[i]) * s
            b = 13 * (i + 1)
            x[b:b + 7] = [*(hook + self.lever * up), *(q / np.linalg.norm(q))]
            # the cable turns the aircraft about its hook; the rotors hold against it
            turn = -np.cross([0, 0, -self.lever], to_body(x[b + 3:b + 7], -pull * s))
            u[i] = rotors(np.linalg.norm(thrust), turn)
        x[13 * (self.n + 1):] = 800. * np.sqrt(u.ravel() / self.rotor_max)
        return x, u.ravel()


def turn_of(q):
    w, x, y, z = np.asarray(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def to_body(q, v):
    return turn_of(q).T @ v


_place = 0.25 / 2**0.5
MIX = np.array([np.ones(4), _place * np.array([1, 1, -1, -1]), -_place * np.array([1, -1, -1, 1]), 0.016 * np.array([1, -1, 1, -1])])


def rotors(thrust, torque):
    return np.linalg.solve(MIX, [thrust, *torque])


def rates(a, dt):
    """The eigenvalues of a map over dt as those of the flow."""
    return np.log(np.linalg.eigvals(a).astype(complex)) / dt
