#!/usr/bin/env python3
"""The Isuzu bag for the ROS 2 side, with the cloud in the layout that Autoware's nodes read: XYZIRC.

    xyzirc_bag.py <in .db3> <out dir>        (in the image, ROS 2 environment sourced; numpy and rosbag2_py)

The bag holds /sensing/lidar/concatenated/pointcloud as XYZI (x, y, z, intensity: four float32, 16 bytes a point). autoware_core 1.10.0's
ground filter reads only XYZIRC (`intensity` and `return_type` uint8, `channel` uint16, 16 bytes a point) and refuses an XYZI cloud
("The pointcloud layout is not compatible with PointXYZIRCAEDT or PointXYZIRC"). The Hypha side plays isuzu-localization-bag1.mcap, which
`hypha convert --xyzirc` made from the same recording with this rewrite (apps/hypha_tools/src/point_layout.rs): each intensity rounded and held
to 0..255, return type and channel 0, row_step = width * 16. This script makes the same rewrite, offline, so that the stack on ROS 2
does not do the conversion in its measured processes, as the Hypha side does not either. Both sides then read the same points.

Only the topics of the comparison are written, each with the type, the offered QoS and the times of the original:
/sensing/lidar/concatenated/pointcloud (rewritten), /sensing/imu/imu_data, /lvx_client/gsof/ins_solution_49,
/lvx_client/gsof/ins_solution_rms_50, /tf_static.
"""
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import PointCloud2, PointField

CLOUD = "/sensing/lidar/concatenated/pointcloud"
TOPICS = [CLOUD, "/sensing/imu/imu_data", "/lvx_client/gsof/ins_solution_49", "/lvx_client/gsof/ins_solution_rms_50", "/tf_static"]
XYZI = [("x", 0), ("y", 4), ("z", 8), ("intensity", 12)]
POINT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "u1"), ("return_type", "u1"), ("channel", "<u2")])
assert POINT.itemsize == 16


def to_xyzirc(cloud: PointCloud2) -> float:
    """Rewrite in place (the rule of hypha_tools::point_layout::xyzi_to_xyzirc); returns the highest intensity seen."""
    fields = [(f.name, f.offset, f.datatype, f.count) for f in cloud.fields]
    if fields != [(n, o, PointField.FLOAT32, 1) for n, o in XYZI] or cloud.point_step != 16 or cloud.is_bigendian:
        raise ValueError(f"not a little-endian XYZI cloud of 16 bytes a point: {fields}, point_step {cloud.point_step}")
    points = cloud.width * cloud.height
    if len(cloud.data) != points * 16:
        raise ValueError(f"{len(cloud.data)} bytes of data, not {points} points of 16 bytes")
    source = np.frombuffer(bytes(cloud.data), dtype="<f4").reshape(points, 4)
    out = np.zeros(points, dtype=POINT)
    out["x"], out["y"], out["z"] = source[:, 0], source[:, 1], source[:, 2]
    intensity = np.nan_to_num(source[:, 3], nan=0.0)
    out["intensity"] = np.floor(np.clip(intensity, 0.0, 255.0) + 0.5).astype("u1")  # rounded (half up: all values are >= 0) and held
    cloud.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="intensity", offset=12, datatype=PointField.UINT8, count=1),
        PointField(name="return_type", offset=13, datatype=PointField.UINT8, count=1),
        PointField(name="channel", offset=14, datatype=PointField.UINT16, count=1),
    ]
    cloud.row_step = cloud.width * 16
    cloud.data = out.tobytes()
    return float(np.max(source[:, 3])) if points else 0.0


def main(argv) -> int:
    if len(argv) != 3:
        print(__doc__, file=sys.stderr)
        return 2
    source, target = Path(argv[1]), Path(argv[2])
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(source), storage_id="sqlite3"), rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=TOPICS))
    known = {t.name: t for t in reader.get_all_topics_and_types()}
    missing = [t for t in TOPICS if t not in known]
    if missing:
        print(f"xyzirc_bag.py: not in the bag: {missing}", file=sys.stderr)
        return 1
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(target), storage_id="sqlite3"), rosbag2_py.ConverterOptions("", ""))
    for name in TOPICS:
        topic = known[name]
        cloud_type = "sensor_msgs/msg/PointCloud2" if name == CLOUD else topic.type
        writer.create_topic(rosbag2_py.TopicMetadata(name, cloud_type, topic.serialization_format, topic.offered_qos_profiles))
    counts = {name: 0 for name in TOPICS}
    peak = 0.0
    while reader.has_next():
        name, data, stamp = reader.read_next()
        if name == CLOUD:
            cloud = deserialize_message(data, PointCloud2)
            peak = max(peak, to_xyzirc(cloud))
            data = serialize_message(cloud)
        writer.write(name, data, stamp)
        counts[name] += 1
    del writer
    print("written", target, counts, f"highest intensity seen {peak}")
    if peak <= 0.5:
        print("xyzirc_bag.py: every intensity rounds to 0 (the recording holds no intensity on the 0..255 scale)", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
