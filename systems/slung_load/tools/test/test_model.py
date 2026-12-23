import dataclasses

import mujoco
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from slung_load.model import JERK, NU, NX, P, Q, A, DT, Model, R, S, T, V, W
from slung_load.params import load_params

PARAMS = load_params()
CONE = np.radians(29.0)


@pytest.fixture(scope="module")
def model():
    return Model(PARAMS)


def random_state(rng):
    """Any attitude, cables within the upper hemisphere of the load or not, the angular rates across the cables."""
    x = np.zeros(NX)
    x[P], x[V], x[W] = rng.normal(0, 3, 3), rng.normal(0, 3, 3), rng.normal(0, 2, 3)
    q = rng.normal(size=4)
    x[Q] = q / np.linalg.norm(q)
    for i in range(4):
        s = rng.normal(size=3)
        s /= np.linalg.norm(s)
        x[S(i)] = s
        for part, size in ((R(i), 2.0), (A(i), 5.0)):
            v = rng.normal(0, size, 3)
            x[part] = v - (v @ s) * s
        x[T(i)] = rng.uniform(1, 30)
    return x


def random_input(rng):
    u = np.zeros(NU)
    for i in range(4):
        u[JERK(i)] = rng.normal(0, 20, 3)
        u[DT(i)] = rng.normal(0, 20)
    return u


def rotation(x):
    return Rotation.from_quat(x[Q], scalar_first=True).as_matrix()


def test_hover_is_equilibrium(model):
    x, u = model.hover([1.0, 2.0, 5.0])
    np.testing.assert_allclose(model.f(x, u), 0, atol=1e-9)
    np.testing.assert_allclose(np.asarray(model.thrust(x)).sum(axis=1), [0, 0, (2 + 16) * 9.81], atol=1e-9)
    np.testing.assert_allclose([x[T(i)] for i in range(4)], 19.62 / 4 / np.cos(CONE), atol=1e-12)


def test_hook_derivatives():
    model = Model(dataclasses.replace(PARAMS, cable_stiffness=1e9))
    rng, dt = np.random.default_rng(1), 1e-4
    for _ in range(20):
        x, u = random_state(rng), random_input(rng)
        back, here, ahead = (model.hooks(model.step(x, u, k * dt)) for k in (-1, 0, 1))
        for i, atol in ((0, 1e-4), (1, 1e-4)):  # position to velocity, velocity to acceleration
            numeric = (np.asarray(ahead[i]) - np.asarray(back[i])) / (2 * dt)
            np.testing.assert_allclose(np.asarray(here[i + 1]), numeric, atol=atol)


@pytest.mark.parametrize("mass, wind", [(PARAMS.load_mass, [0, 0, 0]), (2.3, [2.0, -1.0, 0.5])])
def test_load_matches_mujoco(model, mass, wind):
    inertia = " ".join(map(str, PARAMS.load_inertia))
    mj = mujoco.MjModel.from_xml_string(
        f'<mujoco><option gravity="0 0 -9.81"/><worldbody><body><freejoint/>'
        f'<inertial pos="0 0 0" mass="{mass}" diaginertia="{inertia}"/></body></worldbody></mujoco>')
    data = mujoco.MjData(mj)
    rng = np.random.default_rng(2)
    for _ in range(20):
        x = random_state(rng)
        data.qpos[:3], data.qpos[3:] = x[P], x[Q]
        data.qvel[:3], data.qvel[3:] = x[V], x[W]
        data.xfrc_applied[1] = 0
        for i in range(4):
            force = -x[T(i)] * x[S(i)]
            data.xfrc_applied[1, :3] += force
            data.xfrc_applied[1, 3:] += np.cross(rotation(x) @ PARAMS.load_hooks[i], force)
        against = wind - x[V]
        data.xfrc_applied[1, :3] += 0.5 * PARAMS.air_density * PARAMS.load_area * np.linalg.norm(against) * against
        mujoco.mj_forward(mj, data)
        xdot = np.asarray(model.f_outside(x, np.zeros(NU), [mass, *wind])).ravel()
        np.testing.assert_allclose(xdot[V], data.qacc[:3], atol=1e-8)
        np.testing.assert_allclose(xdot[W], data.qacc[3:], atol=1e-8)


def test_without_a_word_the_load_is_that_of_the_file_and_the_air_is_still(model):
    x = random_state(np.random.default_rng(5))
    np.testing.assert_array_equal(model.f(x, np.zeros(NU)), model.f_outside(x, np.zeros(NU), [PARAMS.load_mass, 0, 0, 0]))


def test_a_cable_never_gains_spin_about_itself(model):
    rng = np.random.default_rng(3)
    x, _ = model.hover([0, 0, 5.0])
    for _ in range(1000):
        x = model.step(x, 0.1 * random_input(rng), 0.01)
    for i in range(4):
        assert 0.1 < np.linalg.norm(x[R(i)]) < 10  # it did move, at a rate a cable can have
        assert abs(x[R(i)] @ x[S(i)]) < 1e-3
        assert abs(x[A(i)] @ x[S(i)]) < 1e-3


def test_limits_order(model):
    rng = np.random.default_rng(4)
    x, _ = model.hover([0, 0, 5.0])
    for i in range(4):  # off the symmetric hover, so that a swapped entry shows
        x[S(i)] += rng.normal(0, 0.1, 3)
        x[S(i)] /= np.linalg.norm(x[S(i)])
        x[T(i)] += i
    hooks, _, accelerations = (np.asarray(h).T for h in model.hooks(x))
    tension = np.array([x[T(i)][0] for i in range(4)])
    cable = np.array([x[S(i)] for i in range(4)])
    thrust = PARAMS.uav_mass * (accelerations + [0, 0, 9.81]) - tension[:, None] * cable
    size = np.linalg.norm(thrust, axis=1)
    up = thrust / size[:, None]
    centre = hooks + 0.15 * up
    pairs = [np.linalg.norm(centre[i] - centre[j]) for i in range(4) for j in range(i + 1, 4)]
    outwards = PARAMS.load_hooks[:, :2] / np.linalg.norm(PARAMS.load_hooks[:, :2], axis=1)[:, None]
    crossing = -((cable @ rotation(x))[:, :2] * outwards).sum(axis=1)
    above = -(cable @ rotation(x))[:, 2]
    expected = np.concatenate([tension, size, -(cable * up).sum(axis=1), pairs, crossing, above])
    np.testing.assert_allclose(np.asarray(model.limits(x)).ravel(), expected, atol=1e-6)
