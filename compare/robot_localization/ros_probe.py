#!/usr/bin/env python3
"""usage: ros_probe.py <input.csv> <output.csv> <rate_hz> <started_file>

The ROS 1 probe of the comparison. It replays input.csv (generate_input.py) and records what the
filter publishes. Its twin for Hypha is hypha_probe.cpp: keep the two in step.

A message is stamped with the start of the replay plus the row's time. Two modes:

- Real time (the default): the replay starts at the wall time and sends each row when due.
  rate_hz is not used (the rates are in the input). The monotonic time just before each publish
  call is `t_sent_ns` of <output.csv>'s companion sent.csv (t_ns, kind, t_sent_ns).
- Lockstep (SIM_TIME set; the node runs on /use_sim_time): the probe is the clock. The start of
  the replay is START_NS. For each update time of the filter, UPDATE_NS after the one before, it
  publishes the messages stamped before it, then /clock at it, and waits for the output the
  update sends. The filter's timer is therefore due once per step and sees exactly those messages.

<output.csv> has one row per `/odometry/filtered` message: its stamp (stamp_ns) and the same
less the start of the replay (t_ns), the monotonic time of its arrival, the state and the
variances on the diagonal of its covariances, and the arrival of the `/tf` message with the
same stamp (empty if none came).
"""
import csv
import os
import sys
import threading
import time

import rospy
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage

ODOM_TOPIC, IMU_TOPIC = "/wheel/odom", "/imu/data"
OUTPUT_TOPIC, TF_TOPIC = "/odometry/filtered", "/tf"
START_NS = 1_699_999_983_000_000_000  # a multiple of UPDATE_NS and of the 5 ms of the clock driver
UPDATE_NS = 33_333_333  # the period of the filter (frequency 30 Hz), as both nodes make it
READY_TIMEOUT_S = 60.0
SETTLE_S = 1.0
DRAIN_S = 3.0
LOCKSTEP_SETTLE_S = 0.005  # after the messages of a step, before the clock: they cross sockets
LOCKSTEP_OUTPUT_TIMEOUT_S = 10.0
STAMP_TOLERANCE_NS = 1000  # the filter stamps an update with a time in seconds as a double: 0.24 us at 1.7e9
LOCKSTEP_DRAIN_NS = 1_000_000_000
SPIN_NS = 300_000  # the last stretch before an event is waited for in a loop, not by sleeping
QUEUE = 1000
STATE_COLUMNS = (["x", "y", "z", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz"]
                 + ["var_" + n for n in ("x", "y", "z", "roll", "pitch", "yaw", "vx", "vy", "vz", "wx", "wy", "wz")])
COLUMNS = ["stamp_ns", "t_ns", "t_received_ns"] + STATE_COLUMNS + ["tf_t_received_ns", "tf_frames"]


def read_input(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def vector(v, x, y, z):
    v.x, v.y, v.z = x, y, z


def diagonal(variance):
    covariance = [0.0] * 9
    for i in (0, 4, 8):
        covariance[i] = variance
    return covariance


def stamp_of(stamp_ns):
    return rospy.Time(stamp_ns // 1_000_000_000, stamp_ns % 1_000_000_000)


def message_of(row, stamp_ns):
    """The Odometry or Imu message of an input row."""
    values = {k: float(v) for k, v in row.items() if k not in ("t_ns", "kind") and v != ""}
    if row["kind"] == "odom":
        m = Odometry()
        m.header.frame_id, m.child_frame_id = "odom", "base_link"
        m.pose.pose.orientation.w = 1.0
        vector(m.twist.twist.linear, values["linear_x"], values["linear_y"], values["linear_z"])
        vector(m.twist.twist.angular, values["angular_x"], values["angular_y"], values["angular_z"])
        for i in range(3):
            m.twist.covariance[7 * i] = values["sigma_linear"] ** 2
            m.twist.covariance[7 * (i + 3)] = values["sigma_angular"] ** 2
    else:
        m = Imu()
        m.header.frame_id = "base_link"
        o = m.orientation
        o.x, o.y, o.z, o.w = (values["orientation_" + c] for c in "xyzw")
        vector(m.angular_velocity, values["angular_x"], values["angular_y"], values["angular_z"])
        vector(m.linear_acceleration, values["acceleration_x"], values["acceleration_y"], values["acceleration_z"])
        m.orientation_covariance = diagonal(values["sigma_orientation"] ** 2)
        m.angular_velocity_covariance = diagonal(values["sigma_angular"] ** 2)
        m.linear_acceleration_covariance = diagonal(values["sigma_acceleration"] ** 2)
    m.header.stamp = stamp_of(stamp_ns)
    return m


def state_of(m):
    p, o, v, w = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear, m.twist.twist.angular
    return ([p.x, p.y, p.z, o.x, o.y, o.z, o.w, v.x, v.y, v.z, w.x, w.y, w.z]
            + [m.pose.covariance[7 * i] for i in range(6)] + [m.twist.covariance[7 * i] for i in range(6)])


class Recorder:
    """The rows of the outputs, by stamp; a row is made by whichever of the two messages comes first."""

    def __init__(self, start_ns):
        self.start_ns = start_ns
        self.rows = {}
        self.newest_stamp_ns = 0
        self.lock = threading.Lock()
        self.arrived = threading.Condition(self.lock)

    def _row(self, stamp_ns):
        return self.rows.setdefault(stamp_ns, {**{c: "" for c in COLUMNS},
                                               "stamp_ns": stamp_ns, "t_ns": stamp_ns - self.start_ns})

    def on_output(self, m):
        t = time.monotonic_ns()
        with self.arrived:
            self._row(m.header.stamp.to_nsec()).update(
                {"t_received_ns": t, **dict(zip(STATE_COLUMNS, state_of(m)))})
            self.newest_stamp_ns = max(self.newest_stamp_ns, m.header.stamp.to_nsec())
            self.arrived.notify_all()

    def on_tf(self, m):
        t = time.monotonic_ns()
        tf = m.transforms[0]
        with self.lock:
            self._row(tf.header.stamp.to_nsec()).update(
                {"tf_t_received_ns": t, "tf_frames": tf.header.frame_id + ">" + tf.child_frame_id})

    def wait_for(self, stamp_ns):
        """True when the output stamped stamp_ns has arrived, within LOCKSTEP_OUTPUT_TIMEOUT_S."""
        deadline = time.monotonic() + LOCKSTEP_OUTPUT_TIMEOUT_S
        with self.arrived:
            while self.newest_stamp_ns < stamp_ns - STAMP_TOLERANCE_NS:
                if not self.arrived.wait(deadline - time.monotonic()):
                    return False
        return True

    def write(self, path):
        with open(path, "w", newline="") as f:
            writer = csv.DictWriter(f, COLUMNS)
            writer.writeheader()
            writer.writerows(self.rows[s] for s in sorted(self.rows) if self.rows[s]["t_received_ns"] != "")


def write_sent(rows, sent):
    with open("sent.csv", "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["t_ns", "kind", "t_sent_ns"])
        writer.writerows((r["t_ns"], r["kind"], t) for r, t in zip(rows, sent))


def replay(rows, publishers, base_ns, sent):
    start = time.monotonic_ns()
    for i, row in enumerate(rows):
        message = message_of(row, base_ns + int(row["t_ns"]))
        while (wait := start + int(row["t_ns"]) - time.monotonic_ns()) > 0:
            if wait > SPIN_NS:
                time.sleep((wait - SPIN_NS) / 1e9)
        sent[i] = time.monotonic_ns()
        publishers[row["kind"]].publish(message)


def lockstep(rows, publishers, clock, recorder, sent):
    """Steps the clock through the update times; each is the filter's one update of the step."""
    i, k = 0, 0
    last_ns = START_NS + int(rows[-1]["t_ns"])
    while True:
        k += 1
        update_ns = START_NS + k * UPDATE_NS
        published = False
        while i < len(rows) and START_NS + int(rows[i]["t_ns"]) < update_ns:
            message = message_of(rows[i], START_NS + int(rows[i]["t_ns"]))
            sent[i] = time.monotonic_ns()
            publishers[rows[i]["kind"]].publish(message)
            i, published = i + 1, True
        if published:
            time.sleep(LOCKSTEP_SETTLE_S)
        clock.publish(Clock(clock=stamp_of(update_ns)))
        if i > 0 and not recorder.wait_for(update_ns):
            sys.exit("ros_probe: no output stamped %d within %d s of the clock" % (update_ns, LOCKSTEP_OUTPUT_TIMEOUT_S))
        if i == len(rows) and update_ns > last_ns + LOCKSTEP_DRAIN_NS:
            return


def main(input_path, output_path, started_path):
    rows = read_input(input_path)
    sent = [""] * len(rows)
    lockstep_mode = "SIM_TIME" in os.environ
    base_ns = START_NS if lockstep_mode else None
    recorder = Recorder(base_ns)

    rospy.init_node("compare_probe")
    publishers = {"odom": rospy.Publisher(ODOM_TOPIC, Odometry, queue_size=QUEUE),
                  "imu": rospy.Publisher(IMU_TOPIC, Imu, queue_size=QUEUE)}
    rospy.Subscriber(OUTPUT_TOPIC, Odometry, recorder.on_output, queue_size=QUEUE, tcp_nodelay=True)
    rospy.Subscriber(TF_TOPIC, TFMessage, recorder.on_tf, queue_size=QUEUE, tcp_nodelay=True)
    clock = rospy.Publisher("/clock", Clock, queue_size=1) if lockstep_mode else None

    deadline = time.monotonic() + READY_TIMEOUT_S
    while any(p.get_num_connections() == 0 for p in [*publishers.values(), *([clock] if clock else [])]):
        if time.monotonic() > deadline:
            sys.exit("ros_probe: the node did not subscribe within %d s" % READY_TIMEOUT_S)
        time.sleep(0.05)
    if lockstep_mode:
        clock.publish(Clock(clock=stamp_of(START_NS)))
    time.sleep(SETTLE_S)

    open(started_path, "w").close()
    if lockstep_mode:
        lockstep(rows, publishers, clock, recorder, sent)
    else:
        recorder.start_ns = time.time_ns()
        replay(rows, publishers, recorder.start_ns, sent)
        time.sleep(DRAIN_S)
    recorder.write(output_path)
    write_sent(rows, sent)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], sys.argv[4])
