"""The formation chosen while flying: a hover in the Rig (the physics of src/plant.cpp), whose aircraft are given new places as the world changes.

What is known on board, and only that: the pulls of the cables (each aircraft's load cell and the direction of its cable), the load's velocity and that a cable is
broken. Their sum less the load's mass times its acceleration, smoothed over a second, is what the load asks for: its weight, the wind on it. Ten times a second:
    hold       nobody looks: the places of the start
    balance    the pulls are changed by as little as carries what the load asks for; the formation keeps its shape
    crystal    a step of an SQP on the cost of hover.py (static): power + price * deviation, for the wind and the weight that are felt
and the aircraft move to the places that belong to these pulls, with the load where it should be.
    online.py [seeds]
"""
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "dynamics"))
from dyn import Machine as RigMachine, turn_of                              # noqa: E402
from hover import Air, G, Machine, cones, crystallise, look, ring_start, settle, tilt, unpack  # noqa: E402

DT, SMOOTH, MOVE = 0.1, 1.0, 1.0   # s: between two looks, of what is felt, of the way to a new formation


def places(m, f, lean, load):
    """Centres of the aircraft that hold the pulls f with the load at `load`, and the directions of their thrusts."""
    tension = np.linalg.norm(f, axis=1)[:, None]
    hooks = load + np.asarray(m.hooks) @ tilt(lean).T + (m.length + tension / 500.0) * f / tension
    thrust = f + [0, 0, m.mass * G]
    up = thrust / np.linalg.norm(thrust, axis=1)[:, None]
    return hooks + 0.15 * up, up


def balance(m, f, lean, need):
    """The least change of f after which the pulls carry the force `need`, with no torque."""
    r = np.asarray(m.hooks) @ tilt(lean).T
    E = np.hstack([np.vstack([np.eye(3), [[0, -x[2], x[1]], [x[2], 0, -x[0]], [-x[1], x[0], 0]]]) for x in r])
    x = f.ravel() - np.linalg.pinv(E, rcond=1e-6) @ (E @ f.ravel() - [*need, 0, 0, 0])
    return x.reshape(-1, 3)


def fly(how, event, seed=1, seconds=30.0, start=29.0, price=1.0, log=None):
    rng = np.random.default_rng(seed)
    m = Machine(level=False)
    weight = m.load * G
    x0 = ring_start(m, start)
    f, lean = unpack(m, x0)[0] * weight / 4, np.zeros(2)
    load = np.array([0, 0, 5.0])
    rig = RigMachine(stiffness=rng.uniform(500, 1000), length=3 + rng.uniform(-.01, .01, 4), load_mass=2 * (1 + rng.uniform(-.05, .05)))
    up = f / np.linalg.norm(f, axis=1)[:, None]
    x, _ = rig.hover_on(up, np.linalg.norm(f, axis=1))
    from_side = rng.uniform(0, 2 * np.pi)
    side, gust = np.array([np.cos(from_side), np.sin(from_side), 0]), np.zeros(3)
    live, felt, speed = [0, 1, 2, 3], np.array([0, 0, weight]), np.zeros(3)
    place, ups = places(m, f, lean, load)
    pulls, errors, powers, slack, cone, spent, apart = f.copy(), [], [], 0, [], [], 9.0
    lost = rng.integers(4)
    for k in range(round(seconds / DT)):
        t = k * DT
        rig.wind, rig.push, rig.cut = (0, 0, 0), (0, 0, 0), ()
        mean = 0.0
        if event == "wind":
            mean = np.clip((t - 3) / 5, 0, 1) * 12
        if event == "weight" and t >= 3:
            rig.push = (0, 0, -20.0)
        if event == "wind and weight":
            mean = np.clip((t - 3) / 5, 0, 1) * 9
            if t >= 3:
                rig.push = (0, 0, -15.0)
        if event == "cut" and t >= 3:
            rig.cut, mean = (lost,), 6.0
        gust = np.exp(-DT / 2) * gust + (0.5 + 0.15 * mean) * np.sqrt(1 - np.exp(-DT)) * rng.normal(size=3)
        rig.wind = tuple(mean * side + gust)
        # the places of the aircraft go from the last ones to the new ones
        w = np.zeros((2, 4, 21))
        new_place, new_ups = place.copy(), ups.copy()
        new_place[live], new_ups[live] = places(m, f, lean, load)
        for j, (c, z) in enumerate(((place, ups), (new_place, new_ups))):
            w[j, :, 0:3], w[j, :, 3:6], w[j, :, 12:15] = c, (new_place - place) / DT, z
            w[j, live, 9:12] = -f
        out, com, x = rig.track(x, w, DT, round(DT * 1000), every=10)
        place, ups = new_place, new_ups
        tension, _ = rig.lines(out)
        # what the aircraft feel: the mean pull of this tenth of a second
        pull = np.zeros(3)
        for i in live if not rig.cut else [i for i in live if i not in rig.cut]:
            hook_u = out[-1, 13 * (i + 1):13 * (i + 1) + 3] + turn_of(out[-1, 13 * (i + 1) + 3:13 * (i + 1) + 7]) @ [0, 0, -.15]
            hook_l = out[-1, :3] + turn_of(out[-1, 3:7]) @ rig.hooks[i]
            pull += tension[:, i].mean() * (hook_u - hook_l) / np.linalg.norm(hook_u - hook_l)
        # less what only speeds the load up: then a swing is not taken for a wind (its estimator knows the acceleration)
        felt = felt + DT / SMOOTH * (pull - 2.0 * (x[7:10] - speed) / DT - felt)
        speed = x[7:10].copy()
        if rig.cut and len(live) == 4:                                      # the load cell of that aircraft says nothing any more
            live = [i for i in range(4) if i != lost]
            m = Machine(n=3, hooks=tuple(m.hooks[i] for i in live), level=False)
            f = f[live]
        if how != "hold":
            begun = time.perf_counter()
            if how == "balance":
                aim, aim_lean = balance(m, f, lean, felt), lean
            else:
                sideways = np.hypot(felt[0], felt[1])
                air = Air(wind=max(4.0, (sideways / 0.06125)**0.5), heave=max(2.0, 0.5 * abs(felt[2] - weight)), known=(-felt[0], -felt[1], 0))
                asked = Machine(**{**m.__dict__, "load": felt[2] / G})
                scale = felt[2] / m.n
                r, ok, _ = settle(asked, air, price, np.concatenate([(balance(asked, f, lean, felt) / scale).ravel(), lean]), False, steps=3)
                aim, aim_lean = unpack(asked, r.x)[0] * scale, unpack(asked, r.x)[1]
            spent.append(time.perf_counter() - begun)
            f, lean = f + DT / MOVE * (aim - f), lean + DT / MOVE * (aim_lean - lean)
            f = balance(m, f, lean, felt)
        errors += list(np.linalg.norm(out[:, :3] - load, axis=1))
        powers += list((np.maximum(com, 0)**1.5).sum(1))
        slack += 0.01 * (tension[:, live].min(1) <= 0).sum()
        c = out[:, 13:].reshape(len(out), -1)
        centres = np.stack([out[:, 13 * (i + 1):13 * (i + 1) + 3] for i in range(4)], 1)
        apart = min(apart, min(np.linalg.norm(centres[:, i] - centres[:, j], axis=1).min() for i in range(4) for j in range(i)))
        cone.append(np.degrees(np.arccos((f / np.linalg.norm(f, axis=1)[:, None])[:, 2])))
        if log is not None:
            log.append((t, mean, *felt, errors[-1], *(list(cone[-1]) + [np.nan] * (4 - len(live))), *np.linalg.norm(f, axis=1)))
        if errors[-1] > 8 or not np.isfinite(errors[-1]):
            return dict(lost=1)
    e, late = np.array(errors), round((seconds - 10) * 100)
    hover = 16 * ((18 * G) / 16)**1.5
    return dict(lost=0, rms=100 * np.sqrt(np.mean(e[300:]**2)), late=100 * np.sqrt(np.mean(e[late:]**2)), spread=100 * np.sqrt(np.var(out[:, :3], axis=0).sum()), most=100 * e.max(),
                power=np.mean(powers[late:]) / hover, slack=slack, cone=cone[-1], apart=apart, ms=1000 * np.median(spent) if spent else 0)


if __name__ == "__main__":
    seeds = int(sys.argv[1]) if len(sys.argv) > 1 else 5
    for event in ("calm", "wind", "weight", "wind and weight", "cut"):
        for start in (29.0, 57.0):
            for how in ("hold", "balance", "crystal"):
                rows = [fly(how, event, s, start=start) for s in range(1, seeds + 1)]
                good = [r for r in rows if not r["lost"]]
                if not good:
                    print(event, start, how, "all lost"); continue
                mean = lambda k: np.mean([r[k] for r in good])
                print(f"{event:16} start {start:.0f} {how:8} lost {len(rows) - len(good)}/{len(rows)}, rms {mean('rms'):6.1f} cm, last 10 s {mean('late'):6.1f} cm, most {max(r['most'] for r in good):6.1f}, "
                      f"slack {mean('slack'):.2f} s, power {mean('power'):.3f}, apart {min(r['apart'] for r in good):.2f} m, {mean('ms'):.1f} ms, cones {np.sort(good[0]['cone']).round(0)}", flush=True)
