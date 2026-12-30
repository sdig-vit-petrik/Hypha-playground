"""What a plan asks of every rotor.

The model plans the hook of an aircraft, 15 cm below its centre of mass. Here each aircraft is a whole rigid body: it tilts so
that its thrust, along its own z, carries both itself and its cable while its hook follows the plan, and its rotors make the
torque that turns it and holds it against the pull of the cable at the hook.
"""
from dataclasses import dataclass

import numpy as np
from scipy.interpolate import make_interp_spline
from scipy.linalg import solve_banded

from .model import S, T
from .params import Params

_ANGLES = np.radians([45, 135, 225, 315])
_STEP = 0.005  # s, of the grid the motion is found on


def _mixer(params: Params):
    """Thrust and torque (x forward, y left, z up) from the thrusts of the four rotors."""
    x, y = params.arm * np.cos(_ANGLES), params.arm * np.sin(_ANGLES)
    return np.array([np.ones(4), y, -x, params.yaw_ratio * np.array([1, -1, 1, -1])])


def wrench(params, rotors):
    return _mixer(params) @ np.asarray(rotors)


def allocate(params, thrust, torque):
    """The thrusts of the four rotors, not clipped: a negative one is a demand they cannot meet."""
    return np.linalg.solve(_mixer(params), np.array([thrust, *torque]))


@dataclass(frozen=True)
class Motion:
    """The aircraft (second index) on a fine grid of times (first index)."""
    t: np.ndarray
    centre: np.ndarray    # of mass, world
    velocity: np.ndarray
    turn: np.ndarray      # body to world
    rate: np.ndarray      # body
    pull: np.ndarray      # of the cable on the aircraft, world
    rotors: np.ndarray


def _directions(needed, lever_mass, dt):
    """The unit vectors z that solve  size * z = needed + lever_mass * z''.

    `needed` is the thrust if the hook were at the centre of mass. The equation is that of a pendulum standing on its end:
    marched in time it diverges, and as one banded system over all times, for a given size, it is well posed.
    """
    size = np.linalg.norm(needed, axis=1)
    z = needed / size[:, None]
    k = lever_mass / dt**2
    for _ in range(100):
        bands = np.zeros((3, len(z)))
        bands[0, 2:], bands[1], bands[2, :-2] = -k, size + 2 * k, -k
        bands[1, [0, -1]] = size[[0, -1]]  # at rest at both ends
        new = solve_banded((1, 1), bands, needed)
        new /= np.linalg.norm(new, axis=1)[:, None]
        bend = np.zeros_like(new)
        bend[1:-1] = (new[2:] - 2 * new[1:-1] + new[:-2]) / dt**2
        size = (new * (needed + lever_mass * bend)).sum(axis=1)
        if size.min() <= 0:
            raise ValueError("the plan asks an aircraft for a thrust that points down")
        change, z = np.abs(new - z).max(), new
        if change < 1e-6:
            return z, size
    raise ValueError(f"the attitude of an aircraft does not settle (last change {change:.1e})")


def _without_yaw(up):
    """The attitudes with these z axes that never turn about them: rotors make so little torque about z that a heading
    which is held through a steep tilt costs more than the tilt."""
    def shortest(a, b):
        axis, cosine = np.cross(a, b), (a * b).sum(axis=-1)[..., None, None]
        skew = np.cross(np.eye(3), axis[..., None, :])
        return np.eye(3) + skew + skew @ skew / (1 + cosine)

    turns = [shortest(np.array([0.0, 0.0, 1.0]), up[0])]
    for step in shortest(up[:-1], up[1:]):
        turns.append(step @ turns[-1])
    return np.stack(turns)


def motion(model, t, x) -> Motion:
    params = model.params
    t, x = np.asarray(t), np.asarray(x)
    count = round((t[-1] - t[0]) / _STEP)
    grid = np.linspace(t[0], t[-1], count + 1)
    dt = grid[1] - grid[0]
    hooks = np.stack([np.asarray(model.hooks(row)[0]).T for row in x])
    pull = np.stack([x[:, T(i)] * x[:, S(i)] for i in range(4)], axis=1)
    path = make_interp_spline(t, hooks, k=5)
    pulls = make_interp_spline(t, pull, k=3)(grid)
    gravity = np.array([0, 0, -params.gravity])
    needed = params.uav_mass * (path(grid, 2) - gravity) - pulls

    ups, sizes = zip(*(_directions(needed[:, i], -params.uav_hook[2] * params.uav_mass, dt) for i in range(4)))
    up, size = np.stack(ups, axis=1), np.stack(sizes, axis=1)
    turn = _without_yaw(up)

    def derivative(values):
        return np.gradient(values, dt, axis=0, edge_order=2)

    skew = np.einsum("knji,knjl->knil", turn, derivative(turn))
    rate = np.stack([skew[..., 2, 1] - skew[..., 1, 2], skew[..., 0, 2] - skew[..., 2, 0],
                     skew[..., 1, 0] - skew[..., 0, 1]], axis=2) / 2
    held = np.cross(params.uav_hook, np.einsum("knji,knj->kni", turn, pulls))
    torque = params.uav_inertia * derivative(rate) + np.cross(rate, params.uav_inertia * rate) - held
    demand = np.concatenate([size[..., None], torque], axis=2)
    rotors = np.linalg.solve(_mixer(params), demand[..., None])[..., 0]
    centre = path(grid) - params.uav_hook[2] * up
    return Motion(grid, centre, path(grid, 1) - params.uav_hook[2] * derivative(up), turn, rate, pulls, rotors)


def rotor_thrusts(model, t, x):
    """The thrust of every rotor of every aircraft at the times t: (times, aircraft, rotors)."""
    path = motion(model, t, x)
    return make_interp_spline(path.t, path.rotors, k=1)(t)
