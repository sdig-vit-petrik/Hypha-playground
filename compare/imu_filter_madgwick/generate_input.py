#!/usr/bin/env python3
"""usage: generate_input.py <seed> <rate_hz> <seconds>  >  input.csv

A deterministic IMU and magnetometer sequence: a body that turns under a slow, smooth angular
velocity, measured with a gyroscope bias and Gaussian noise on all three sensors. The same
seed gives the same file, byte for byte. Floats are written with repr(), so a reader gets
back the exact doubles. Stamps are fixed: 1700000000 s plus the sample index over the rate.
"""
import math
import random
import sys

START_NS = 1_700_000_000 * 1_000_000_000
GRAVITY = 9.81
WORLD_FIELD = (0.0, 2.0e-5, -4.0e-5)  # tesla, ENU frame
GYRO_BIAS = 0.01  # rad/s
GYRO_NOISE, ACCEL_NOISE, MAG_NOISE = 0.005, 0.05, 1.0e-6


def true_angular_velocity(t):
    return (0.5 * math.sin(2 * math.pi * 0.13 * t),
            0.4 * math.sin(2 * math.pi * 0.07 * t + 1.0),
            0.6 * math.sin(2 * math.pi * 0.05 * t + 2.0))


def multiply(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def rotate_to_body(q, v):
    """The vector v of the world frame, written in the body frame of orientation q."""
    w, x, y, z = q
    conjugate = (w, -x, -y, -z)
    _, bx, by, bz = multiply(multiply(conjugate, (0.0, *v)), q)
    return (bx, by, bz)


def main(seed, rate_hz, seconds):
    rng = random.Random(seed)
    dt = 1.0 / rate_hz
    q = (1.0, 0.0, 0.0, 0.0)
    print("stamp_ns,wx,wy,wz,ax,ay,az,mx,my,mz")
    for i in range(round(seconds * rate_hz)):
        omega = true_angular_velocity(i * dt)
        gyro = [w + GYRO_BIAS + rng.gauss(0.0, GYRO_NOISE) for w in omega]
        accel = [a + rng.gauss(0.0, ACCEL_NOISE) for a in rotate_to_body(q, (0.0, 0.0, GRAVITY))]
        mag = [m + rng.gauss(0.0, MAG_NOISE) for m in rotate_to_body(q, WORLD_FIELD)]
        stamp_ns = START_NS + round(i * 1e9 / rate_hz)
        print(",".join([str(stamp_ns)] + [repr(v) for v in gyro + accel + mag]))
        angle = math.sqrt(sum(w * w for w in omega)) * dt
        axis = [w * dt / angle for w in omega] if angle > 0.0 else (0.0, 0.0, 1.0)
        half = angle / 2
        step = (math.cos(half), *(a * math.sin(half) for a in axis))
        q = multiply(q, step)
        norm = math.sqrt(sum(c * c for c in q))
        q = tuple(c / norm for c in q)


if __name__ == "__main__":
    main(int(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]))
