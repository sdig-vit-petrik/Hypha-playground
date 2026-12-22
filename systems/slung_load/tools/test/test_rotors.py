import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from slung_load.model import NX, P, S, T, Model
from slung_load.params import load_params
from slung_load.rotors import allocate, motion, rotor_thrusts, wrench

PARAMS = load_params()


@pytest.fixture(scope="module")
def model():
    return Model(PARAMS)


def hover(model, times):
    return np.tile(model.hover([0, 0, 5.0])[0], (len(times), 1))


def test_allocation_round_trip():
    forces = allocate(PARAMS, 40.0, [1.0, -0.5, 0.1])
    np.testing.assert_allclose(wrench(PARAMS, forces), [40.0, 1.0, -0.5, 0.1], atol=1e-12)


def test_rotors_push_where_they_are():
    """The front rotors of the X lift the nose: a negative pitch torque, with y to the left."""
    angles = np.radians([45, 135, 225, 315])
    forces = np.where(np.cos(angles) > 0, 10.0, 5.0)
    _, roll, pitch, _ = wrench(PARAMS, forces)
    assert roll == pytest.approx(0, abs=1e-12)
    assert pitch == pytest.approx(-2 * (10.0 - 5.0) * 0.25 * np.cos(np.pi / 4))


def test_low_thrust_cannot_make_torque():
    assert allocate(PARAMS, 8.0, [0, 2.0, 0]).min() < 0


def test_hover(model):
    times = np.arange(0, 2.01, 0.05)
    forces = rotor_thrusts(model, times, hover(model, times))
    assert forces.shape == (len(times), 4, 4)
    cone = np.radians(29)
    sideways = 19.62 / 4 * np.tan(cone)  # the aircraft lean outwards against their cables
    np.testing.assert_allclose(forces.sum(axis=2), np.hypot(18 * 9.81 / 4, sideways), atol=0.1)
    assert forces.min() > 0.05 * PARAMS.rotor_max and forces.max() < 0.95 * PARAMS.rotor_max


def swing(model, times):
    """The formation as it hovers, carried 1 m to the side in 2 s, with a tension that changes on the way."""
    x = hover(model, times)
    phase = np.clip((times - 0.5) / 2.0, 0, 1)
    x[:, P.start + 1] += 126 * phase**5 - 420 * phase**6 + 540 * phase**7 - 315 * phase**8 + 70 * phase**9
    for i in range(4):
        x[:, T(i)] += 4 * np.sin(np.pi * phase[:, None]) ** 4
    return x


def test_rigid_body_replay(model):
    """The rotors' forces, fed to the equations of a rigid body, move it as the plan says: 0.2 s at a time, as an error
    of the attitude grows by e^8 a second with nothing to correct it."""
    times = np.arange(0, 3.01, 0.05)
    x = swing(model, times)
    path = motion(model, times, x)
    grid, forces = path.t, path.rotors
    hooks = path.centre + np.einsum("knij,j->kni", path.turn, PARAMS.uav_hook)
    dt, window = grid[1] - grid[0], round(0.2 / (grid[1] - grid[0]))
    i, worst = 1, 0.0
    for start in range(0, len(grid) - window, window):
        p, v = path.centre[start, i].copy(), path.velocity[start, i].copy()
        turn, rate = Rotation.from_matrix(path.turn[start, i]), path.rate[start, i].copy()
        for k in range(start, start + window):
            thrust, *torque = wrench(PARAMS, (forces[k, i] + forces[k + 1, i]) / 2)
            pull = (path.pull[k, i] + path.pull[k + 1, i]) / 2
            middle = turn * Rotation.from_rotvec(rate * dt / 2)
            torque = torque + np.cross(PARAMS.uav_hook, middle.inv().apply(pull))
            acceleration = (middle.apply([0, 0, thrust]) + pull) / PARAMS.uav_mass - [0, 0, PARAMS.gravity]
            p += dt * v + dt**2 / 2 * acceleration
            v += dt * acceleration
            spin_up = (torque - np.cross(rate, PARAMS.uav_inertia * rate)) / PARAMS.uav_inertia
            turn = turn * Rotation.from_rotvec(dt * (rate + dt / 2 * spin_up))
            rate = rate + dt * spin_up
        worst = max(worst, np.linalg.norm(p + turn.apply(PARAMS.uav_hook) - hooks[start + window, i]))
    assert np.ptp(hooks[:, i, 1]) > 0.99
    assert worst < 1e-3


def test_any_tilt_to_the_side(model):
    """An aircraft that rolls right past lying on its side: nothing about that is special to its rotors."""
    times = np.arange(0, 2.01, 0.05)
    x = hover(model, times)
    for i in range(4):  # every pull in the plane of the roll, so that the tilt goes through world y itself
        x[:, S(i)] = [0, 0, -1]
    push = np.sin(np.pi * times / 2)[:, None] ** 4 * [0, 25.0, -13.0]
    speed = np.cumsum(push, axis=0) * 0.05
    x[:, P] += np.cumsum(speed, axis=0) * 0.05
    path = motion(model, times, x)
    assert path.turn[..., 2, 2].min() < 0
    assert np.abs(path.rotors).max() < 60
    np.testing.assert_allclose(path.turn[..., 0, 0], 1, atol=1e-6)  # it rolled, and did not turn its nose


def test_an_aircraft_never_spends_its_rotors_on_yaw(model):
    """While its tilt goes round, as at the top of the loop: the heading floats."""
    times = np.arange(0, 4.01, 0.05)
    x = hover(model, times)
    push = 10 * np.sin(np.pi * times / 4)[:, None] ** 4 * np.stack([np.cos(3 * times), np.sin(3 * times), 0 * times], axis=1)
    speed = np.cumsum(push, axis=0) * 0.05
    x[:, P] += np.cumsum(speed, axis=0) * 0.05
    path = motion(model, times, x)
    yaw_torque = PARAMS.yaw_ratio * path.rotors @ [1, -1, 1, -1]
    assert np.degrees(np.arccos(path.turn[..., 2, 2])).max() > 30
    assert np.abs(yaw_torque).max() < 5e-3
