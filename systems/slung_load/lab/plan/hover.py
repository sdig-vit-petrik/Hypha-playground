"""Which formation should four aircraft hold? No angle, no symmetry, no template: the forces of the cables are the variables.

A machine of n aircraft hovers with the cable forces f_i (3n numbers) that carry the load; what is left of the 3n after the 6 equations of
the load is what may be chosen. The cost has units:
    J = P + price * D        P, W: ideal induced power of the rotors;  D, cm^2: mean square displacement of the load's matter
D comes from the covariance of the linearised machine, each aircraft holding its own place as the tracker of the C++ does (a spring of
32 N/m and a damper), under disturbances that are stated in `Air`. Conditions: no cable goes slack and no rotor saturates within three
sigma, and the aircraft keep apart. `price` (W per cm^2) is the only dial.
"""
import os
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
from dataclasses import dataclass, field, replace
import numpy as np
from scipy.linalg import solve_continuous_lyapunov
from scipy.optimize import minimize

G, RHO = 9.81, 1.225
DISC = 0.35                      # m^2, all four rotors of an aircraft, as the jets of plant.cpp


def cross(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


@dataclass(frozen=True)
class Air:
    """What disturbs: RMS values, each with the time over which it is alike."""
    wind: float = 9.0            # m/s, of a wind from any side that nobody has told: drag on the load
    heave: float = 0.0           # N, an upward or downward force that nobody has told: a load that is heavier, a pull, a dead aircraft
    known: tuple = (0, 0, 0)     # N, a force on the load that the formation leans against
    mass_off: float = 0.05 / 3**0.5   # part of the load's mass
    lever: float = 0.02          # m, by which the wind misses the middle: torque
    place: float = 0.01          # m, each axis of each aircraft: errors of its fix
    length: float = 0.01 / 3**0.5     # m, of each cable
    slow: float = 2.0            # s


@dataclass(frozen=True)
class Machine:
    n: int = 4
    load: float = 2.0
    inertia: tuple = (0.06, 0.06, 0.12)
    hooks: tuple = ((.2, .2, .05), (.2, -.2, .05), (-.2, -.2, .05), (-.2, .2, .05))
    mass: float = 4.0
    length: float = 3.0
    stiffness: float = 750.0     # the mean of what plant.cpp draws
    damping: float = 20.0
    kp: float = 8.0
    kv: float = 5.0
    area: float = 0.10
    thrust_max: float = 100.0
    apart: float = 0.9
    level: bool = True           # the load is carried level; else it may lean as it likes

    @staticmethod
    def ring(n, r=0.2 * 2**0.5, h=0.05, **more):
        a = np.pi / n - 2 * np.pi * np.arange(n) / n
        return Machine(n=n, hooks=tuple(map(tuple, np.stack([r * np.cos(a), r * np.sin(a), np.full(n, h)], 1))), **more)


def tilt(a):
    angle = np.linalg.norm(a)
    k = cross([a[0], a[1], 0.0])
    return np.eye(3) + (np.sin(angle) / angle * k + (1 - np.cos(angle)) / angle**2 * k @ k if angle > 1e-9 else k)


def look(m: Machine, air: Air, f, lean=(0, 0), dynamic=True):
    """Everything about a hover: f (n, 3), the pull of the cables on the load."""
    n = m.n
    r = np.asarray(m.hooks) @ tilt(np.asarray(lean, float)).T
    tension = np.linalg.norm(f, axis=1)
    up = f / tension[:, None]
    thrust = f + np.array([0, 0, m.mass * G])
    size = np.linalg.norm(thrust, axis=1)
    place = r + (m.length + tension / m.stiffness)[:, None] * up
    power = (size**1.5).sum() / np.sqrt(2 * RHO * DISC)
    # jets: those of the others blow on the load and on the aircraft
    z = thrust / size[:, None]
    blown = 0.0
    for j in range(n):
        off = -place[j]
        below = -off @ z[j]
        aside2 = ((off + below * z[j])**2).sum()
        far = max(below / 0.5, 2.5) + 5.817                                # Plant::air, after Bauersfeld et al.
        v = np.sqrt(size[j] / (2 * RHO * DISC)) * 10.11 / far / (1 + (2**0.5 - 1) * aside2 / (0.5 * 0.07668 * far)**2)**2
        blown += 0.5 * (0.5 * RHO * m.area * v**2) if below > 0 else 0
    # stiffness: cable i, moved by d at its hook on the load, gives -K_i d
    along = np.einsum("ni,nj->nij", up, up)
    K = m.stiffness * along + (tension / (m.length + tension / m.stiffness))[:, None, None] * (np.eye(3) - along)
    C = m.damping * along
    B = np.stack([np.hstack([np.eye(3), -cross(x)]) for x in r])          # how the hook on the load moves with (p, turn)
    turn = np.zeros((6, 6))
    turn[3:, 3:] = -sum(cross(f[i]) @ cross(r[i]) for i in range(n))       # the forces stay, the levers turn
    KL = sum(B[i].T @ K[i] @ B[i] for i in range(n)) + turn
    CL = sum(B[i].T @ C[i] @ B[i] for i in range(n))
    drag = 0.5 * RHO * m.area * air.wind**2 / 2**0.5
    side = np.hypot(drag, blown)
    force = np.diag([side, side, np.hypot(air.heave, air.mass_off * m.load * G), air.lever * side, air.lever * side, air.lever * side])
    soft = m.mass * m.kp
    weight = np.diag([1, 1, 1, *(np.asarray(m.inertia) / m.load)])         # the mean over the load's matter
    lengthen = np.zeros((3 * n, n))
    for i in range(n):
        lengthen[3 * i:3 * i + 3, i] = m.stiffness * air.length * up[i]
    # all bodies: 6 of the load, 3 of each aircraft
    N = 6 + 3 * n
    KK, CC, M = np.zeros((N, N)), np.zeros((N, N)), np.zeros(N)
    KK[:6, :6], CC[:6, :6] = KL, CL
    M[:6] = [m.load] * 3 + list(m.inertia)
    W = np.zeros((N, 6 + 3 * n + n))
    W[:6, :6] = force
    for i in range(n):
        a = slice(6 + 3 * i, 9 + 3 * i)
        KK[:6, a], KK[a, :6] = -B[i].T @ K[i], -K[i] @ B[i]
        CC[:6, a], CC[a, :6] = -B[i].T @ C[i], -C[i] @ B[i]
        KK[a, a], CC[a, a] = K[i] + soft * np.eye(3), C[i] + m.mass * m.kv * np.eye(3)
        M[a] = m.mass
        W[a, a] = soft * air.place * np.eye(3)
        # a cable that is longer pulls less: on the load along -up, on the aircraft along +up
        W[:6, 6 + 3 * n + i] = -B[i].T @ (m.stiffness * air.length * up[i])
        W[a, 6 + 3 * n + i] = m.stiffness * air.length * up[i]
    sense = np.zeros((n, N))                                               # change of tension with the places
    for i in range(n):
        sense[i, :6], sense[i, 6 + 3 * i:9 + 3 * i] = -m.stiffness * up[i] @ B[i], m.stiffness * up[i]
    # the stretch grows as the load goes against `up`
    direct = np.zeros((n, W.shape[1]))
    direct[:, 6 + 3 * n:] = -m.stiffness * air.length * np.eye(n)
    static = np.linalg.solve(KK, W)
    result = dict(power=power, thrust=thrust, tension=tension, size=size, place=place, up=up, KK=KK, CC=CC, M=M, sag=static)
    worst = -np.linalg.eigvals(KL / np.array([m.load] * 3 + list(m.inertia))[:, None]).real.min()
    if not dynamic and worst > -1e-3:                                      # K may be regular and the load still fall over
        bad = 1.0 + worst
        result.update(worst=worst, cov=bad * np.eye(N), off=1e4 * bad, place_off=1e2 * bad, turn_off=90.0, sigma=tension / 3)
        return result
    if dynamic:
        q = W.shape[1]
        A = np.zeros((2 * N, 2 * N))
        A[:N, N:], A[N:, :N], A[N:, N:] = np.eye(N), -KK / M[:, None], -CC / M[:, None]
        E = np.vstack([np.zeros((N, q)), W / M[:, None]])
        worst = np.linalg.eigvals(A).real.max()
        if worst > -1e-4:                                                  # it falls over: no variance, a cost that says how badly
            bad = 1.0 + 10 * max(worst, 0)
            result.update(A=A, worst=worst, cov=bad * np.eye(N), off=1e4 * bad, place_off=1e2 * bad, turn_off=90.0, sigma=tension / 3)
            return result
        result["worst"] = worst
        # the disturbances are of variance one and forget themselves in `slow`: first how they go with the state, then the state alone
        with_them = np.linalg.solve(np.eye(2 * N) / air.slow - A, E)
        P = solve_continuous_lyapunov(A, -(E @ with_them.T + with_them @ E.T))
        cov = P[:N, :N]
        H = np.hstack([sense, np.zeros((n, N))])
        var = np.einsum("ij,jk,ik->i", H, P, H) + 2 * np.einsum("ij,ij->i", H @ with_them, direct) + (direct**2).sum(axis=1)
        result["A"] = A
    else:
        cov = static @ static.T
        H = sense @ static + direct
        var = (H**2).sum(axis=1)
    result.update(cov=cov, off=1e4 * (np.trace(weight @ cov[:6, :6]) + lean[0]**2 * weight[3, 3] + lean[1]**2 * weight[4, 4]), place_off=100 * np.sqrt(max(0, np.trace(cov[:3, :3]))),
                  turn_off=np.degrees(np.sqrt(max(0, np.trace(cov[3:6, 3:6])))), sigma=np.sqrt(np.maximum(var, 0)))
    return result


def unpack(m, x):
    return x[:3 * m.n].reshape(-1, 3), x[3 * m.n:]


def settle(m, air, price, x0, dynamic=True, steps=200):
    n, known = m.n, np.asarray(air.known, float)
    scale = m.load * G / n
    memory = {}

    def seen(x):
        key = x.tobytes()
        if key not in memory:
            memory.clear()
            f, lean = unpack(m, x)
            memory[key] = look(m, air, f * scale, lean, dynamic)
        return memory[key]

    def cost(x):
        s = seen(x)
        return (s["power"] + price * s["off"]) / 100

    def carry(x):
        f, lean = unpack(m, x)
        r = np.asarray(m.hooks) @ tilt(lean).T
        return np.concatenate([f.sum(0) + (known - [0, 0, m.load * G]) / scale, np.cross(r, f).sum(0) * 3])

    def room(x):
        s = seen(x)
        gaps = [np.linalg.norm(s["place"][i] - s["place"][j]) - m.apart for i in range(n) for j in range(i)]
        return np.concatenate([(s["tension"] - 3 * s["sigma"]) / scale, (m.thrust_max - s["size"] - 3 * s["sigma"]) / 100, gaps,
                               (1e-6 if m.level else 0.5) - np.abs(unpack(m, x)[1]),
                               s["up"] @ tilt(unpack(m, x)[1])[:, 2] - np.sin(np.radians(5)),               # the cables pass the load
                               (s["up"] * s["thrust"]).sum(1) / s["size"] - np.sin(np.radians(15))])        # and the rotors

    r = minimize(cost, x0, method="SLSQP", constraints=[dict(type="eq", fun=carry), dict(type="ineq", fun=room)], options=dict(maxiter=steps, ftol=1e-7))
    ok = np.abs(carry(r.x)).max() < 1e-4 and room(r.x).min() > -1e-4
    return r, ok, look(m, air, unpack(m, r.x)[0] * scale, unpack(m, r.x)[1], dynamic)


def random_start(m, rng):
    """Any forces at all that carry the load, upwards or not, and any lean."""
    lean = rng.normal(size=2) * (0 if m.level else 0.2)
    r = np.asarray(m.hooks) @ tilt(lean).T
    f = rng.normal(size=(m.n, 3)) * 1.0 + [0, 0, 1]
    E = np.hstack([np.vstack([np.eye(3), cross(x)]) for x in r])
    f = f.ravel()
    f -= np.linalg.pinv(E) @ (E @ f - [0, 0, m.n, 0, 0, 0])
    return np.concatenate([f, lean])


def cones(s):
    return np.degrees(np.arccos(np.clip(s["up"][:, 2], -1, 1)))


def crystallise(m, air, price, starts=8, seed=0, dynamic=True, extra=()):
    """The best of many random starts; all that were found, best first."""
    rng, found = np.random.default_rng(seed), []
    for x0 in [*extra, *(random_start(m, rng) for _ in range(starts))]:
        try:
            if dynamic:                                                    # first a formation that stands at all
                x0 = settle(m, air, price, x0, False)[0].x
            r, ok, s = settle(m, air, price, x0, dynamic)
            ok = ok and s.get("worst", -1) < -1e-4
        except (np.linalg.LinAlgError, ValueError):
            continue
        if ok:
            found.append((r.fun, r.x, s))
    return sorted(found, key=lambda t: t[0])


def ring_start(m, cone, skew=0.0):
    h = np.asarray(m.hooks)[:, :2]
    out = h / np.linalg.norm(h, axis=1)[:, None]
    side = np.stack([-out[:, 1], out[:, 0]], 1) * ((-1.)**np.arange(m.n))[:, None]
    lean = np.tan(np.radians(cone)) * (np.cos(np.radians(skew)) * out + np.sin(np.radians(skew)) * side)
    return np.concatenate([np.hstack([lean, np.ones((m.n, 1))]).ravel(), [0, 0]])


def azimuths(m, s):
    """Degrees by which each cable leans away from straight outwards."""
    h = np.asarray(m.hooks)
    a = np.degrees(np.arctan2(s["up"][:, 1], s["up"][:, 0]) - np.arctan2(h[:, 1], h[:, 0]))
    return (a + 180) % 360 - 180


def symmetric(m, air, price, dynamic=True, cones_deg=np.arange(20, 84, 1.0), skew=0.0):
    """The best upright cone, for comparison."""
    best = None
    for c in cones_deg:
        f, lean = unpack(m, ring_start(m, c, skew))
        s = look(m, air, f * m.load * G / m.n, lean, dynamic)
        if s.get("worst", -1) < -1e-4 and (s["tension"] - 3 * s["sigma"]).min() > 0:
            v = s["power"] + price * s["off"]
            if best is None or v < best[0]:
                best = (v, c, s)
    return best


def tell(m, v, s, name=""):
    print(f"{name} J {v:7.1f} P {s['power']:6.1f} off {s['place_off']:5.2f} cm {s['turn_off']:4.1f} deg, cones", cones(s).round(0).astype(int), "aside",
          azimuths(m, s).round(0).astype(int), "T", s["tension"].round(1), "3sig", (3 * s["sigma"]).round(1), "z", s["place"][:, 2].round(1), "decay", round(s.get("worst", 0), 3), flush=True)


def law_of_the_cone(m, air, price):
    """The angle in closed form; t = tan^2. The aircraft and its cable are a spring k in series. A force F from the side moves the load by
    2 F / (N k sin^2), one from above by F / (N k cos^2), and leaning costs P0 (1 + 3/4 part^2 t), part = m / (N M + m). So minimise
        3/4 P0 part^2 t + price (S (1 + 1/t)^2 + V (1 + t)^2).
    With wind alone t^3 / (1 + t) = 8 price S / (3 P0 part^2); without a price of power t^3 = S / V, and t = 2 (54.7 degrees) for a force
    that is alike in all directions."""
    k = 1 / (1 / m.stiffness + 1 / (m.mass * m.kp))
    S = 1e4 * (2 * 0.5 * RHO * m.area * air.wind**2 / (m.n * k))**2
    Z = 1e4 * (np.hypot(air.heave, air.mass_off * m.load * G) / (m.n * k))**2
    P0 = m.n * ((m.mass + m.load / m.n) * G)**1.5 / np.sqrt(2 * RHO * DISC)
    a = 0.75 * P0 * (m.load / (m.n * m.mass + m.load))**2
    # a t^3 - 2 price S (1 + t) + 2 price Z (1 + t) t^3 = 0
    roots = np.roots([2 * price * Z, a + 2 * price * Z, 0, -2 * price * S, -2 * price * S])
    t = max(r.real for r in roots if abs(r.imag) < 1e-6 and r.real > 0)
    return np.degrees(np.arctan(np.sqrt(t)))
