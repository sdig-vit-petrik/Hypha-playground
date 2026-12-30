"""Films flights that piano_hover wrote (FILM=file), as a grand piano and not as the box that the physics has.

    python lab/piano_film.py out.mp4 "caption" flight.txt [--walls 1.3 | --corner 2.4] [--seconds 20] [--still out.png SECOND]

Needs mujoco, numpy, pillow and ffmpeg. Shape, legs and the places of the cables are those of config/grand.toml, as in the physics.
"""
import argparse
import math
import subprocess
import tomllib
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

COLOURS = ["0.16 0.47 0.84", "0.92 0.41 0.20", "0.11 0.69 0.48", "0.54 0.36 0.82"]


GRAND = tomllib.loads((Path(__file__).parent.parent / "config" / "grand.toml").read_text())["load"]
BODY = GRAND["shape"]
MIDDLE = np.array([-0.174, 0.101])  # of the body's own drawing, seen from its centre of mass
UP = (BODY["low"] + BODY["high"]) / 2


def inset(points, by):
    before, after = np.roll(points, 1, 0), np.roll(points, -1, 0)
    along = after - before
    normal = np.stack([-along[:, 1], along[:, 0]], 1) / np.linalg.norm(along, axis=1)[:, None]
    return points + by * normal


def ears(points):
    """Triangles of a polygon that turns against the clock."""
    left, out = list(range(len(points))), []
    cross = lambda o, a, b: (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    while len(left) > 3:
        for k in range(len(left)):
            i, j, l = left[k - 1], left[k], left[(k + 1) % len(left)]
            a, b, c = points[i], points[j], points[l]
            if cross(a, b, c) <= 1e-12:
                continue
            if any(cross(a, b, points[m]) >= 0 and cross(b, c, points[m]) >= 0 and cross(c, a, points[m]) >= 0 for m in left if m not in (i, j, l)):
                continue
            out.append((i, j, l))
            left.pop(k)
            break
        else:
            break
    return out + [tuple(left)]


def mesh(name, triangles):
    """Every triangle has corners of its own, so that edges stay sharp."""
    v = np.asarray(triangles).reshape(-1, 3)
    return (f'<mesh name="{name}" inertia="shell" vertex="{" ".join(f"{x:.4f}" for x in v.ravel())}" '
            f'face="{" ".join(str(i) for i in range(len(v)))}"/>')


def slab(points, low, high):
    at = lambda i, z: (*points[i], z)
    n, all_ = len(points), []
    for a, b, c in ears(points):
        all_ += [[at(a, high), at(b, high), at(c, high)], [at(a, low), at(c, low), at(b, low)]]
    for i in range(n):
        j = (i + 1) % n
        all_ += [[at(i, low), at(j, low), at(j, high)], [at(i, low), at(j, high), at(i, high)]]
    return all_


def rim(outer, inner, low, high):
    n, all_ = len(outer), []
    quad = lambda a, b, c, d: [[a, b, c], [a, c, d]]
    for i in range(n):
        j = (i + 1) % n
        o, p, q, r = outer[i], outer[j], inner[i], inner[j]
        all_ += quad((*o, low), (*p, low), (*p, high), (*o, high)) + quad((*r, low), (*q, low), (*q, high), (*r, high))
        all_ += quad((*o, high), (*p, high), (*r, high), (*q, high)) + quad((*p, low), (*o, low), (*q, low), (*r, low))
    return all_


def piano():
    body = np.array([p["at"] for p in BODY["outline"]]) - MIDDLE
    body = np.vstack([[(0.76, -0.75), (0.76, 0.75)], body[body[:, 0] < 0.76]])
    inner = inset(body, 0.045)
    assets = [mesh("bottom", slab(body, -0.16, -0.10)), mesh("rim", rim(body, inner, -0.12, 0.17)), mesh("plate", slab(inset(body, 0.05), -0.09, 0.05))]
    g = ['<geom type="mesh" mesh="bottom" material="lacquer"/>', '<geom type="mesh" mesh="rim" material="lacquer"/>', '<geom type="mesh" mesh="plate" material="gold"/>']
    box = lambda x, y, z, a, b, c, m: g.append(f'<geom type="box" pos="{x:.4f} {y:.4f} {z:.4f}" size="{a:.4f} {b:.4f} {c:.4f}" material="{m}"/>')
    box(0.88, 0, -0.10, 0.12, 0.75, 0.06, "lacquer")                     # below the keys
    box(0.775, 0, 0.06, 0.018, 0.72, 0.11, "lacquer")                    # the board behind them
    box(0.795, 0, -0.015, 0.004, 0.62, 0.006, "felt")
    for y in (-0.70, 0.70):
        box(0.88, y, 0.0, 0.12, 0.05, 0.07, "lacquer")                   # cheeks
    width = 1.30 / 52
    for k in range(52):
        y = -0.65 + width * (k + 0.5)
        box(0.893, y, -0.03, 0.093, width / 2 - 0.0012, 0.012, "ivory")
        if (k + 5) % 7 not in (2, 6) and k < 51:                          # none between B and C, and E and F
            box(0.86, y + width / 2, -0.008, 0.055, 0.0062, 0.013, "ebony")
    inside = inset(body, 0.09)
    for y in np.linspace(-0.62, 0.62, 44):                               # strings, as long as there is room
        xs = []
        for i in range(len(inside)):
            a, b = inside[i], inside[(i + 1) % len(inside)]
            if (a[1] - y) * (b[1] - y) < 0:
                xs.append(a[0] + (y - a[1]) / (b[1] - a[1]) * (b[0] - a[0]))
        if len(xs) >= 2:
            g.append(f'<geom type="capsule" fromto="{min(xs):.3f} {y:.3f} 0.075 0.66 {y:.3f} 0.075" size="0.0022" material="string"/>')
    box(0.60, 0, 0.09, 0.022, 0.64, 0.014, "felt")                       # dampers
    for leg in BODY["legs"]:
        x, y = np.array(leg["at"]) - MIDDLE
        low = leg["foot"] - UP
        g.append(f'<geom type="capsule" fromto="{x:.3f} {y:.3f} -0.14 {x:.3f} {y:.3f} {low + 0.05:.3f}" size="{leg["radius"]}" material="lacquer"/>')
        g.append(f'<geom type="cylinder" fromto="{x:.3f} {y:.3f} -0.24 {x:.3f} {y:.3f} -0.15" size="0.065" material="lacquer"/>')
        g.append(f'<geom type="sphere" pos="{x:.3f} {y:.3f} {low:.3f}" size="0.032" material="gold"/>')
    for hook in GRAND["hooks"]:
        x, y, z = np.array(hook["at"]) - [*MIDDLE, UP]
        g.append(f'<geom type="sphere" pos="{x:.3f} {y:.3f} {z:.3f}" size="0.035" material="felt"/>')
    return assets, g


def world(walls, corner=0):
    assets, grand = piano()
    uavs = ""
    for i, colour in enumerate(COLOURS):
        parts = '<geom type="ellipsoid" size="0.10 0.075 0.045" rgba="0.12 0.12 0.14 1"/>' + f'<geom type="box" size="0.05 0.04 0.012" pos="0 0 0.045" rgba="{colour} 1"/>'
        for k in range(4):
            x, y = 0.25 * math.cos(math.pi / 4 + k * math.pi / 2), 0.25 * math.sin(math.pi / 4 + k * math.pi / 2)
            parts += (f'<geom type="capsule" fromto="0 0 0 {x:.4f} {y:.4f} 0" size="0.011" rgba="0.12 0.12 0.14 1"/><geom type="cylinder" pos="{x:.4f} {y:.4f} 0.012" size="0.02 0.018" rgba="0.3 0.3 0.33 1"/>'
                      f'<geom type="cylinder" pos="{x:.4f} {y:.4f} 0.034" size="0.167 0.002" rgba="{colour} 0.38"/>')
        uavs += f'<body name="uav{i}" mocap="true">{parts}</body>'
    sides = "" if not walls else "".join(f'<geom type="box" pos="0 {s * (walls / 2 + 0.03)} 2.25" size="4.2 0.03 2.25" rgba="{c}"/>' for s, c in ((1, "0.80 0.78 0.74 1"), (-1, "0.75 0.85 0.95 0.13")))
    if corner:  # the inner walls are glass, so that one sees through them
        solid, glass, w, far = "0.80 0.78 0.74 1", "0.75 0.85 0.95 0.16", corner, 4.6
        box = lambda x, y, a, b, c: f'<geom type="box" pos="{x} {y} 1.6" size="{a} {b} 1.6" rgba="{c}"/>'
        sides = (box((w - far) / 2, w + 0.03, (w + far) / 2, 0.03, solid) + box(w + 0.03, (w - far) / 2, 0.03, (w + far) / 2 + 0.06, solid)
                 + box(-far / 2, -0.03, far / 2, 0.03, glass) + box(-0.03, -far / 2, 0.03, far / 2, glass))
    lacquer = "0.025 0.025 0.03"
    return f"""<mujoco><visual><global offwidth="1280" offheight="720" fovy="38"/><quality shadowsize="4096"/><headlight ambient="0.33 0.33 0.33" diffuse="0.32 0.32 0.32" specular="0.2 0.2 0.2"/></visual>
<asset><texture name="sky" type="skybox" builtin="gradient" rgb1="0.90 0.91 0.93" rgb2="0.62 0.66 0.72" width="256" height="256"/>
<texture name="floor" type="2d" builtin="checker" rgb1="0.66 0.55 0.43" rgb2="0.62 0.51 0.40" width="256" height="256"/><material name="floor" texture="floor" texrepeat="16 16" reflectance="0.08"/>
<material name="lacquer" rgba="{lacquer} 1" specular="0.9" shininess="0.9"/><material name="gold" rgba="0.80 0.60 0.22 1" specular="0.7" shininess="0.6"/><material name="string" rgba="0.90 0.88 0.82 1" specular="1"/>
<material name="ivory" rgba="0.97 0.96 0.92 1"/><material name="ebony" rgba="0.04 0.04 0.04 1"/><material name="felt" rgba="0.50 0.06 0.08 1"/><material name="wood" rgba="0.72 0.53 0.32 1"/><material name="steel" rgba="0.7 0.7 0.74 1"/>{"".join(assets)}</asset>
<default><geom contype="0" conaffinity="0"/></default>
<worldbody><light pos="2 -4 9" dir="-0.2 0.4 -1" diffuse="0.6 0.6 0.58" directional="true"/><geom type="plane" size="12 12 0.1" material="floor"/>{sides}
<body name="load" mocap="true"><body pos="{MIDDLE[0]} {MIDDLE[1]} {UP}">{"".join(grand)}</body></body>{uavs}</worldbody></mujoco>"""


def main():
    p = argparse.ArgumentParser()
    p.add_argument("out"), p.add_argument("caption"), p.add_argument("flight")
    p.add_argument("--walls", type=float, default=0), p.add_argument("--seconds", type=float, default=1e9), p.add_argument("--still", nargs=2)
    p.add_argument("--corner", type=float, default=0, help="m, the width of both arms of a corner, seen from above its inner side")
    p.add_argument("--fast", type=int, default=1, help="times as fast")
    p.add_argument("--lower", type=float, default=1.75, help="m, that all is shown lower: the bench flies at 3 m and has no floor")
    a = p.parse_args()
    flight = np.loadtxt(a.flight)
    flight = flight[flight[:, 0] <= a.seconds][::a.fast]
    flight[:, [3, 10, 17, 24, 31]] -= a.lower
    if a.still:
        flight = flight[[np.argmin(abs(flight[:, 0] - float(a.still[1])))]]
    model = mujoco.MjModel.from_xml_string(world(a.walls, a.corner))
    data = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, 720, 1280)
    camera = mujoco.MjvCamera()
    font = ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", 24)
    hooks = np.array([h["at"] for h in GRAND["hooks"]])
    half = math.radians(-GRAND["turned_deg"]) / 2  # the flight has the frame of the principal axes
    back = np.array([math.cos(half), 0, 0, math.sin(half)])
    turn = lambda q, v: (lambda m: (mujoco.mju_quat2Mat(m, q), m.reshape(3, 3) @ v)[1])(np.zeros(9))
    ff = None if a.still else subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1280x720", "-r", "25", "-i", "-", "-pix_fmt", "yuv420p", "-crf", "20", a.out], stdin=subprocess.PIPE)
    for row in flight:
        t, load = row[0], row[1:8].copy()
        whole = np.zeros(4)
        mujoco.mju_mulQuat(whole, load[3:], back)
        load[3:] = whole
        data.mocap_pos[0], data.mocap_quat[0] = load[:3], load[3:]
        for i in range(4):
            data.mocap_pos[i + 1], data.mocap_quat[i + 1] = row[8 + 7 * i:11 + 7 * i], row[11 + 7 * i:15 + 7 * i]
        mujoco.mj_forward(model, data)
        camera.lookat[:] = [0, 0, 1.75]
        camera.distance, camera.elevation, camera.azimuth = (9.2, -9, 118 + 0.5 * t) if a.walls else (7.6, -17, 108 + 0.9 * t)
        if a.corner:
            camera.lookat[:] = [0.1, 0.1, 0.9]
            camera.distance, camera.elevation, camera.azimuth = 11.5, -52, 45
        renderer.update_scene(data, camera)
        for i in range(4):
            u = row[8 + 7 * i:15 + 7 * i]
            geom = renderer.scene.geoms[renderer.scene.ngeom]
            mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.zeros(9), np.array([0.15, 0.15, 0.17, 1], dtype=np.float32))
            mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.007, load[:3] + turn(load[3:], hooks[i]), u[:3] + turn(u[3:], np.array([0, 0, -0.15])))
            renderer.scene.ngeom += 1
        image = Image.fromarray(renderer.render())
        roll = math.degrees(math.acos(max(-1, min(1, turn(load[3:], np.array([0.0, 0, 1]))[2]))))
        ImageDraw.Draw(image).text((28, 24), f"{a.caption}\n{t:4.1f} s   roll {roll:3.0f}\u00b0", fill=(30, 30, 34), font=font, spacing=8)
        if a.still:
            image.save(a.still[0])
        else:
            ff.stdin.write(np.asarray(image).tobytes())
    if ff:
        ff.stdin.close()
        ff.wait()


if __name__ == "__main__":
    main()
