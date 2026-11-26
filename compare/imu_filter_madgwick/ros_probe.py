#!/usr/bin/env python3
"""usage: ros_probe.py <input.csv> <output.csv> <rate_hz> <started_file>

The ROS 1 probe of the comparison. Replays input.csv at rate_hz: for each row it publishes
the magnetometer message, then the IMU message with the same stamp, and notes the monotonic
time just before the IMU publish call (t_sent_ns). It records the monotonic time on entering
the callback of the /imu/data message and of the /tf message with the same stamp
(t_received_ns, tf_t_received_ns). The output file has one row per input row; a column of an
output that never came is empty. started_file is created when the replay begins.
Its twin for Hypha is hypha_probe.cpp: keep the two in step.
"""
import csv
import sys
import time

import rospy
from sensor_msgs.msg import Imu, MagneticField
from tf2_msgs.msg import TFMessage

FRAME_ID = "imu_link"
READY_TIMEOUT_S = 60.0
SETTLE_S = 1.0
DRAIN_S = 3.0
QUEUE = 1000
COLUMNS = (["stamp_ns", "t_sent_ns", "t_received_ns"]
           + ["orientation_" + c for c in "xyzw"]
           + ["orientation_covariance_%d" % i for i in range(9)]
           + ["angular_velocity_" + c for c in "xyz"]
           + ["linear_acceleration_" + c for c in "xyz"]
           + ["frame_id", "tf_t_received_ns"]
           + ["tf_rotation_" + c for c in "xyzw"]
           + ["tf_frames"])
FIRST_OUTPUT_COLUMN = COLUMNS.index("orientation_x")


def read_input(path):
    with open(path) as f:
        return [[int(row[0])] + [float(v) for v in row[1:]] for row in list(csv.reader(f))[1:]]


def vector(v, x, y, z):
    v.x, v.y, v.z = x, y, z


def stamp_of(stamp_ns):
    return rospy.Time(stamp_ns // 1_000_000_000, stamp_ns % 1_000_000_000)


def imu_message(stamp, wx, wy, wz, ax, ay, az):
    m = Imu()
    m.header.stamp = stamp_of(stamp)
    m.header.frame_id = FRAME_ID
    vector(m.angular_velocity, wx, wy, wz)
    vector(m.linear_acceleration, ax, ay, az)
    return m


def mag_message(stamp, mx, my, mz):
    m = MagneticField()
    m.header.stamp = stamp_of(stamp)
    m.header.frame_id = FRAME_ID
    vector(m.magnetic_field, mx, my, mz)
    return m


def main(input_path, output_path, rate_hz, started_path):
    samples = read_input(input_path)
    rows = {s[0]: [s[0]] + [""] * (len(COLUMNS) - 1) for s in samples}
    received = set()

    def on_imu(m):
        t = time.monotonic_ns()
        row = rows[m.header.stamp.to_nsec()]
        if row[2] == "":
            o, c, w, a = m.orientation, m.orientation_covariance, m.angular_velocity, m.linear_acceleration
            row[2] = t
            row[FIRST_OUTPUT_COLUMN:FIRST_OUTPUT_COLUMN + 19] = [
                o.x, o.y, o.z, o.w, *c, w.x, w.y, w.z, a.x, a.y, a.z]
            row[COLUMNS.index("frame_id")] = m.header.frame_id
            received.add(row[0])

    def on_tf(m):
        t = time.monotonic_ns()
        tf = m.transforms[0]
        row = rows[tf.header.stamp.to_nsec()]
        if row[COLUMNS.index("tf_t_received_ns")] == "":
            r = tf.transform.rotation
            row[COLUMNS.index("tf_t_received_ns"):] = [
                t, r.x, r.y, r.z, r.w, tf.header.frame_id + ">" + tf.child_frame_id]

    rospy.init_node("compare_probe")
    imu_pub = rospy.Publisher("/imu/data_raw", Imu, queue_size=QUEUE)
    mag_pub = rospy.Publisher("/imu/mag", MagneticField, queue_size=QUEUE)
    rospy.Subscriber("/imu/data", Imu, on_imu, queue_size=QUEUE, tcp_nodelay=True)
    rospy.Subscriber("/tf", TFMessage, on_tf, queue_size=QUEUE, tcp_nodelay=True)

    deadline = time.monotonic() + READY_TIMEOUT_S
    while imu_pub.get_num_connections() == 0 or mag_pub.get_num_connections() == 0:
        if time.monotonic() > deadline:
            sys.exit("ros_probe: the node did not subscribe within %d s" % READY_TIMEOUT_S)
        time.sleep(0.05)
    time.sleep(SETTLE_S)

    period_ns = round(1e9 / rate_hz)
    open(started_path, "w").close()
    start = time.monotonic_ns()
    for i, (stamp, wx, wy, wz, ax, ay, az, mx, my, mz) in enumerate(samples):
        imu = imu_message(stamp, wx, wy, wz, ax, ay, az)
        mag = mag_message(stamp, mx, my, mz)
        wait = start + i * period_ns - time.monotonic_ns()
        if wait > 0:
            time.sleep(wait / 1e9)
        mag_pub.publish(mag)
        rows[stamp][1] = time.monotonic_ns()
        imu_pub.publish(imu)

    drain_end = time.monotonic() + DRAIN_S
    while len(received) < len(samples) and time.monotonic() < drain_end:
        time.sleep(0.01)

    with open(output_path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(COLUMNS)
        writer.writerows(rows[s[0]] for s in samples)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], float(sys.argv[3]), sys.argv[4])
