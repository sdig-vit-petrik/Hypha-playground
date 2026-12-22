"""The load on four taut cables, with the cables' ends as the input: the one definition of the dynamics.

The state (53): the load's position, attitude, velocity and body rate, then for each cable its unit vector from the
aircraft's hook to the load's, its angular velocity and acceleration in the world frame, and its tension. The input (16):
each cable's angular jerk and tension rate. Where an aircraft is, and the thrust it needs there, follow from the state.

What a flight has that no file knows is `outside`: the load's mass, and the wind (3). Where nothing says otherwise it is the
mass of the file and still air.

Left out: the drag of the aircraft, the stretch of a cable in the velocity and acceleration of its hook, and the 15 cm between an aircraft's hook and
its centre of mass in the thrust. rotors.py puts the second one back.
"""
import casadi as ca
import numpy as np

from .params import Params

NX, NU, NO = 53, 16, 4
P, Q, V, W = slice(0, 3), slice(3, 7), slice(7, 10), slice(10, 13)


def S(i):
    return slice(13 + 10 * i, 16 + 10 * i)


def R(i):
    return slice(16 + 10 * i, 19 + 10 * i)


def A(i):
    return slice(19 + 10 * i, 22 + 10 * i)


def T(i):
    return slice(22 + 10 * i, 23 + 10 * i)


def JERK(i):
    return slice(4 * i, 4 * i + 3)


def DT(i):
    return slice(4 * i + 3, 4 * i + 4)


def rotation(q):
    w, x, y, z = ca.vertsplit(q)
    return ca.vertcat(
        ca.horzcat(1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        ca.horzcat(2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        ca.horzcat(2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))


def norm(v):
    """The length of v, with a derivative at zero too."""
    return ca.sqrt(ca.dot(v, v) + 1e-12)


class Model:
    def __init__(self, params: Params):
        self.params = params
        x, u, outside = ca.SX.sym("x", NX), ca.SX.sym("u", NU), ca.SX.sym("outside", NO)
        self.x, self.u, self.outside, self.still = x, u, outside, ca.DM([params.load_mass, 0, 0, 0])
        mass, against = outside[0], outside[1:4] - x[V]
        gravity = ca.vertcat(0, 0, -params.gravity)
        inertia = ca.DM(params.load_inertia)
        turn, rate = rotation(x[Q]), x[W]

        # the load, pulled by its cables
        drag = 0.5 * params.air_density * params.load_area * norm(against) * against
        force, torque = mass * gravity + drag, -ca.cross(rate, inertia * rate)
        for i in range(4):
            pull = -x[T(i)] * x[S(i)]
            force += pull
            torque += ca.cross(ca.DM(params.load_hooks[i]), turn.T @ pull)
        acceleration, spin_up = force / mass, torque / inertia
        w, wx, wy, wz = x[3], *ca.vertsplit(rate)
        qx, qy, qz = x[4], x[5], x[6]
        attitude_rate = 0.5 * ca.vertcat(-qx * wx - qy * wy - qz * wz, w * wx + qy * wz - qz * wy,
                                         w * wy - qx * wz + qz * wx, w * wz + qx * wy - qy * wx)
        xdot = [x[V], attitude_rate, acceleration, spin_up]

        hook, hook_v, hook_a, thrust = [], [], [], []
        for i in range(4):
            s, r, a, tension = x[S(i)], x[R(i)], x[A(i)], x[T(i)]
            s_dot = ca.cross(r, s)
            s_ddot = ca.cross(a, s) + ca.cross(r, s_dot)
            # Turning about itself does not move a cable. The jerk's part along it is replaced by the one that keeps the
            # angular acceleration, and so the angular velocity, across the cable.
            jerk = u[JERK(i)]
            jerk = jerk - (ca.dot(jerk, s) + ca.dot(a, s_dot)) * s
            xdot += [s_dot, a, jerk, u[DT(i)]]

            lever = ca.DM(params.load_hooks[i])
            swing = ca.cross(rate, lever)
            hook.append(x[P] + turn @ lever - (params.cable_length + tension / params.cable_stiffness) * s)
            hook_v.append(x[V] + turn @ swing - params.cable_length * s_dot)
            hook_a.append(acceleration + turn @ (ca.cross(spin_up, lever) + ca.cross(rate, swing))
                          - params.cable_length * s_ddot)
            thrust.append(params.uav_mass * (hook_a[i] - gravity) - tension * s)
        self.xdot = ca.vertcat(*xdot)

        size = [norm(f) for f in thrust]
        up = [f / n for f, n in zip(thrust, size)]
        centre = [h - params.uav_hook[2] * z for h, z in zip(hook, up)]
        outwards = params.load_hooks[:, :2] / np.linalg.norm(params.load_hooks[:, :2], axis=1)[:, None]
        self.g = ca.vertcat(
            *[x[T(i)] for i in range(4)],
            *size,
            *[-ca.dot(x[S(i)], up[i]) for i in range(4)],
            *[norm(centre[i] - centre[j]) for i in range(4) for j in range(i + 1, 4)],
            *[-ca.dot((turn.T @ x[S(i)])[:2], ca.DM(outwards[i])) for i in range(4)],
            *[-ca.dot(turn[:, 2], x[S(i)]) for i in range(4)])

        def still(*columns):
            return ca.substitute(ca.horzcat(*columns), outside, self.still)

        self.f_outside = ca.Function("f_outside", [x, u, outside], [self.xdot])
        self.f = ca.Function("f", [x, u], [still(self.xdot)])
        self.hooks = ca.Function("hooks", [x], [still(*hook), still(*hook_v), still(*hook_a)])
        self.thrust = ca.Function("thrust", [x], [still(*thrust)])
        self.limits = ca.Function("limits", [x], [still(self.g)])
        self.step_sx = self._step()

    def _step(self):
        x, u, dt = ca.SX.sym("x", NX), ca.SX.sym("u", NU), ca.SX.sym("dt")
        k1 = self.f(x, u)
        k2 = self.f(x + dt / 2 * k1, u)
        k3 = self.f(x + dt / 2 * k2, u)
        k4 = self.f(x + dt * k3, u)
        return ca.Function("step", [x, u, dt], [x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)])

    def step(self, x, u, dt):
        """One Runge-Kutta step; the attitude and the cables' unit vectors are brought back to length one."""
        x = np.array(self.step_sx(x, u, dt)).ravel()
        for part in (Q, *(S(i) for i in range(4))):
            x[part] /= np.linalg.norm(x[part])
        return x

    def hover(self, load_position, cone_deg=29.0):
        """At rest, level, each cable leaning outwards by cone_deg: the state and the (zero) input."""
        cone, x = np.radians(cone_deg), np.zeros(NX)
        x[P], x[3] = load_position, 1.0
        for i in range(4):
            outwards = self.params.load_hooks[i, :2] / np.linalg.norm(self.params.load_hooks[i, :2])
            x[S(i)] = [*(-np.sin(cone) * outwards), -np.cos(cone)]
            x[T(i)] = self.params.load_mass * self.params.gravity / 4 / np.cos(cone)
        return x, np.zeros(NU)
