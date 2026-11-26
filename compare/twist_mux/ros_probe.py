#!/usr/bin/env python3
"""usage: ros_probe.py <input.csv> <output.csv> <rate_hz> <started_file>

The ROS 1 probe of the comparison. Replays the events of input.csv (generate_input.py) on the
monotonic clock: for each row it publishes the Twist (linear.x its value, linear.y its index)
or the Bool of the row's topic, and notes the monotonic time just before the publish call
(t_sent_ns). It records the monotonic time on entering the callback of each message of the
output topic, matched to its row by linear.x. The output file has one row per input row; the
columns of an output that never came are empty. rate_hz is not used (the rates are in the
input). started_file is created when the replay begins.
Its twin for Hypha is hypha_probe.cpp: keep the two in step.
"""
import csv
import sys
import time

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

OUTPUT_TOPIC = "/cmd_vel_out"
READY_TIMEOUT_S = 60.0
SETTLE_S = 1.0
DRAIN_S = 3.0
SPIN_NS = 300_000  # the last stretch before an event is waited for in a loop, not by sleeping
QUEUE = 1000
COLUMNS = ["stamp_ns", "t_sent_ns", "t_received_ns", "outputs", "out_input"]


def read_input(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def main(input_path, output_path, started_path):
    events = read_input(input_path)
    rows = [[int(e["stamp_ns"]), "", "", 0, ""] for e in events]
    row_of_value = {int(e["value"]): row for e, row in zip(events, rows) if e["kind"] == "velocity"}

    def on_output(m):
        t = time.monotonic_ns()
        row = row_of_value[int(m.linear.x)]
        if row[2] == "":
            row[2], row[4] = t, int(m.linear.y)
        row[3] += 1

    rospy.init_node("compare_probe")
    publishers = {topic: rospy.Publisher(topic, Twist if kind == "velocity" else Bool, queue_size=QUEUE)
                  for topic, kind in {e["topic"]: e["kind"] for e in events}.items()}
    rospy.Subscriber(OUTPUT_TOPIC, Twist, on_output, queue_size=QUEUE, tcp_nodelay=True)

    deadline = time.monotonic() + READY_TIMEOUT_S
    while any(p.get_num_connections() == 0 for p in publishers.values()):
        if time.monotonic() > deadline:
            sys.exit("ros_probe: the node did not subscribe within %d s" % READY_TIMEOUT_S)
        time.sleep(0.05)
    time.sleep(SETTLE_S)

    messages = []
    for e in events:
        if e["kind"] == "velocity":
            m = Twist()
            m.linear.x, m.linear.y = float(e["value"]), float(e["index"])
        else:
            m = Bool(data=e["value"] == "1")
        messages.append(m)

    open(started_path, "w").close()
    start = time.monotonic_ns()
    for e, row, message in zip(events, rows, messages):
        due = start + int(e["stamp_ns"]) - rows[0][0]
        while (wait := due - time.monotonic_ns()) > 0:
            if wait > SPIN_NS:
                time.sleep((wait - SPIN_NS) / 1e9)
        row[1] = time.monotonic_ns()
        publishers[e["topic"]].publish(message)

    time.sleep(DRAIN_S)
    with open(output_path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(COLUMNS)
        writer.writerows(rows)
    print("ros_probe: %d outputs received" % sum(row[3] for row in rows), file=sys.stderr)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], sys.argv[4])
