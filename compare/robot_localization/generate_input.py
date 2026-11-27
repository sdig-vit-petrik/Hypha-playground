#!/usr/bin/env python3
"""usage: generate_input.py <seed> <rate_hz> <seconds>  >  input.csv

A deterministic sequence of sensor messages from a vehicle that drives a figure of eight on a
plane: an IMU at rate_hz and wheel odometry at rate_hz / 2, each with Gaussian noise. The same
seed gives the same file, byte for byte; floats are written with repr().

The first column of a row is the trajectory time in ns (the probes stamp a message with the
start of the replay plus this); odometry comes half an IMU period after the IMU sample of the
same instant, so no two messages have one stamp. An odom row has the twist in the body frame
(`linear_*`, `angular_*`); an IMU row has the orientation, the angular velocity (`angular_*`) and
the linear acceleration (`acceleration_*`) in the body frame; the other columns of a row are
empty. The `sigma_*` columns are the standard deviations of the noise on that row's group of
values, which the probes write as the variances of the message.

The path is a Lissajous curve, x = A sin(theta) and y = B sin(2 theta), shifted to start at the
origin with the heading 0, which is the initial state of the filter. `truth(t)` is the state at
trajectory time t, used by the report.
"""
import math
import random
import sys

GRAVITY = 9.80665
A, B = 6.0, 3.0  # m, the half width and half height of the eight
OMEGA = 0.3  # rad/s, of the parameter theta: one lap takes 21 s
THETA0 = math.pi / 4  # the heading is 0 there
SIGMA = {"linear": 0.05, "angular": 0.02, "orientation": 0.02, "acceleration": 0.1}
COLUMNS = (["t_ns", "kind"]
           + ["linear_" + c for c in "xyz"] + ["angular_" + c for c in "xyz"]
           + ["orientation_" + c for c in "xyzw"] + ["acceleration_" + c for c in "xyz"]
           + ["sigma_" + k for k in SIGMA])


def truth(t):
    """The state at time t: position and heading in the world frame, speed, yaw rate and
    forward acceleration in the body frame (the vehicle does not slide)."""
    theta = OMEGA * t + THETA0
    dx, dy = A * OMEGA * math.cos(theta), 2 * B * OMEGA * math.cos(2 * theta)
    ddx, ddy = -A * OMEGA ** 2 * math.sin(theta), -4 * B * OMEGA ** 2 * math.sin(2 * theta)
    speed = math.hypot(dx, dy)
    return {"x": A * (math.sin(theta) - math.sin(THETA0)),
            "y": B * (math.sin(2 * theta) - math.sin(2 * THETA0)),
            "yaw": math.atan2(dy, dx),
            "speed": speed,
            "yaw_rate": (dx * ddy - dy * ddx) / speed ** 2,
            "forward_acceleration": (dx * ddx + dy * ddy) / speed}


def noisy(rng, value, sigma):
    return repr(value + rng.gauss(0.0, sigma))


def odom_row(rng, t_ns):
    state = truth(t_ns / 1e9)
    return {"t_ns": t_ns, "kind": "odom",
            "linear_x": noisy(rng, state["speed"], SIGMA["linear"]),
            "linear_y": noisy(rng, 0.0, SIGMA["linear"]), "linear_z": noisy(rng, 0.0, SIGMA["linear"]),
            "angular_x": noisy(rng, 0.0, SIGMA["angular"]), "angular_y": noisy(rng, 0.0, SIGMA["angular"]),
            "angular_z": noisy(rng, state["yaw_rate"], SIGMA["angular"]),
            "sigma_linear": SIGMA["linear"], "sigma_angular": SIGMA["angular"]}


def imu_row(rng, t_ns):
    state = truth(t_ns / 1e9)
    half = (state["yaw"] + rng.gauss(0.0, SIGMA["orientation"])) / 2
    return {"t_ns": t_ns, "kind": "imu",
            "angular_x": noisy(rng, 0.0, SIGMA["angular"]), "angular_y": noisy(rng, 0.0, SIGMA["angular"]),
            "angular_z": noisy(rng, state["yaw_rate"], SIGMA["angular"]),
            "orientation_x": 0.0, "orientation_y": 0.0,
            "orientation_z": repr(math.sin(half)), "orientation_w": repr(math.cos(half)),
            "acceleration_x": noisy(rng, state["forward_acceleration"], SIGMA["acceleration"]),
            "acceleration_y": noisy(rng, state["speed"] * state["yaw_rate"], SIGMA["acceleration"]),
            "acceleration_z": noisy(rng, GRAVITY, SIGMA["acceleration"]),
            "sigma_angular": SIGMA["angular"], "sigma_orientation": SIGMA["orientation"],
            "sigma_acceleration": SIGMA["acceleration"]}


def main(seed, rate_hz, seconds):
    rng = random.Random(seed)
    count = round(seconds * rate_hz)
    imu = [(round(i * 1e9 / rate_hz), imu_row) for i in range(count)]
    odom = [(round((i + 0.5) * 1e9 / rate_hz), odom_row) for i in range(0, count, 2)]
    print(",".join(COLUMNS))
    for t_ns, make_row in sorted(imu + odom, key=lambda event: event[0]):
        row = make_row(rng, t_ns)
        print(",".join(str(row.get(column, "")) for column in COLUMNS))


if __name__ == "__main__":
    main(int(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]))
