#!/usr/bin/env python3
"""Readiness of the ROS 2 stack (run_stack.sh): every node of --nodes is in the graph, and every topic of --topics has a publisher and a subscriber (the
recorder) -- a topic is "seen" when it is advertised: the outputs carry data only once the player runs, and the player starts after this.

    ready.py --nodes a,b,c --topics /t1,/t2 --deadline <epoch seconds>

One probe node (not the daemon: nothing here starts `ros2 daemon`), left when the deadline passes or all is seen. Prints one JSON line
{"ready", "t", "missing_nodes", "missing_topics", "seen_nodes": {name: t}}; exit 0 when ready, 1 on the deadline.
"""
import argparse
import json
import sys
import time

import rclpy


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--nodes", required=True)
    parser.add_argument("--topics", required=True)
    parser.add_argument("--deadline", type=float, required=True, help="epoch seconds")
    args = parser.parse_args()
    nodes = [n for n in args.nodes.split(",") if n]
    topics = [t for t in args.topics.split(",") if t]

    rclpy.init(args=["--ros-args", "-r", "__node:=ready_probe"])
    probe = rclpy.create_node("ready_probe", start_parameter_services=False, enable_rosout=False)
    seen = {}
    missing_nodes, missing_topics = list(nodes), list(topics)
    while True:
        rclpy.spin_once(probe, timeout_sec=0.2)
        now = time.time()
        names = {name for name, _ in probe.get_node_names_and_namespaces()}
        for n in nodes:
            if n in names and n not in seen:
                seen[n] = now
        missing_nodes = [n for n in nodes if n not in seen]
        missing_topics = [t for t in topics
                          if not (probe.get_publishers_info_by_topic(t) and probe.get_subscriptions_info_by_topic(t))]
        if not missing_nodes and not missing_topics:
            break
        if now >= args.deadline:
            break
    ready = not missing_nodes and not missing_topics
    print(json.dumps({"ready": ready, "t": time.time(), "missing_nodes": missing_nodes, "missing_topics": missing_topics,
                      "seen_nodes": seen}))
    probe.destroy_node()
    rclpy.shutdown()
    return 0 if ready else 1


if __name__ == "__main__":
    sys.exit(main())
