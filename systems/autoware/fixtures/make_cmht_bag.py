#!/usr/bin/env python3
"""Turns a drive of the CMHT autonomous dataset (downtown Hamilton) into a rosbag2 bag that `hypha convert` turns into an MCAP for the stack.

usage: make_cmht_bag.py <drive.mcap> <out.db3> [start_s [duration_s]]
       hypha convert --xyzirc /sensing/lidar/concatenated/pointcloud -o cmht.mcap <out.db3>
       (needs: pip install mcap mcap-ros2-support numpy pillow kiss-icp)

The dataset (McMaster's CMHT, CC0, https://doi.org/10.20383/103.01024; one MCAP a drive in Voxel51/cmht-autonomous-driving on Hugging Face)
records a Velodyne HDL-32E, a front camera, the GNSS and IMU of the lidar, a radar and a thermal camera, with 3D labels. Its MCAP needs these
for the stack:

- Every header is stamped `sec: 1`: each message takes its log time, and a scan of the lidar the time it began, one scan period (0.1 s)
  before it was logged, as a Velodyne driver stamps it (the concatenated cloud of the Isuzu bags is stamped 166 ms before its log time).
- Every frame is `map`, but the clouds are in the lidar. The cloud goes out in `base_link`, on the ground below the lidar: the lidar is 1.68 m
  above the ground plane, rolled 0.62 deg and pitched 2.12 deg (a RANSAC fit of the ground within 15 m, the median of 11 scans of the first 34 s).
  The tf_static has base_link -> velodyne_top -> camera_front/camera_optical_link, and gnss_link at the lidar (the GNSS is in the lidar). It
  is sent once a second, so that a replay can start anywhere in the drive (a player that starts later skips a single one).
- There is no camera_info and no calibration. The dataset's 2D labels of the front camera are projections of its 3D labels (in the lidar), so
  the camera is fitted to them: a pinhole with no distortion, its focal length, principal point and pose in the lidar, which reproduce the edges
  of 232 unclipped boxes of the first 34 s to 0.01 px (p90 0.04 px). The images (1280 x 720 `bgr8`, 9 Hz) go out as JPEG CompressedImage
  (quality 90), with that camera_info.
- The GNSS gives a new position about every 4 s and the IMU is not calibrated (the gyro's offset at rest is 0.2-0.3), so neither can carry the
  EKF. Upstream's EKF fuses the pose of a scan matcher (NDT on a map); here a lidar odometry (KISS-ICP on the clouds in base_link, run here,
  offline) stands in for it: its pose (`/localization/pose_estimator/pose_with_covariance`) and its twist (the motion between scans,
  `/localization/twist_estimator/twist_with_covariance`) are what the EKF takes. The odometry is turned onto the GNSS track (a 2D fit of
  rotation and offset over the positions of the drive), so `map` is the local east-north-up frame about the first fix; the fix is in the bag
  as recorded (`/sensing/gnss/fix`), for the map of the viewer. The pose is planar (its position and heading on the ground, z = 0): the
  odometry's pitch drifts over kilometres (it climbs 540 m on a drive whose road rises about 100 m), and base_link is on the ground.

The radar, the thermal camera, the IMU and the labels are left out.
"""
import io
import math
import sqlite3
import struct
import sys

import numpy as np
from kiss_icp.config import KISSConfig
from kiss_icp.kiss_icp import KissICP
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
from PIL import Image

QUALITY = 90
LIDAR_HEIGHT = 1.678
LIDAR_ROLL_DEG, LIDAR_PITCH_DEG = 0.62, 2.12
# the front camera fitted to the 2D labels: focal length and principal point in pixels; the pose of the optical frame in the lidar
CAMERA_F, CAMERA_CX, CAMERA_CY = 738.353164, 619.141670, 370.766125
CAMERA_IN_LIDAR_T = (0.15663997, -0.20493971, -0.14575463)
CAMERA_IN_LIDAR_Q = (0.55147311, -0.52070363, 0.44449143, -0.47662617)  # x, y, z, w
WIDTH, HEIGHT = 1280, 720
SCAN_NS = 100_000_000  # the HDL-32E at 10 Hz: a scan is stamped at its start, logged at its end
POSE_COV = (0.05, 0.05, 0.05, 0.001, 0.001, 0.001)  # variances: x, y, z [m^2], roll, pitch, yaw [rad^2]
TWIST_COV = (0.04, 0.04, 0.04, 0.0025, 0.0025, 0.0025)

BASE, LIDAR, CAMERA, GNSS, MAP = "base_link", "velodyne_top", "camera_front/camera_optical_link", "gnss_link", "map"
T_TF, T_CLOUD = "/tf_static", "/sensing/lidar/concatenated/pointcloud"
T_IMAGE, T_INFO = "/sensing/camera/front/image_raw/compressed", "/sensing/camera/front/camera_info"
T_FIX = "/sensing/gnss/fix"
T_POSE, T_TWIST = "/localization/pose_estimator/pose_with_covariance", "/localization/twist_estimator/twist_with_covariance"
TYPES = {
    T_TF: "tf2_msgs/msg/TFMessage",
    T_CLOUD: "sensor_msgs/msg/PointCloud2",
    T_IMAGE: "sensor_msgs/msg/CompressedImage",
    T_INFO: "sensor_msgs/msg/CameraInfo",
    T_FIX: "sensor_msgs/msg/NavSatFix",
    T_POSE: "geometry_msgs/msg/PoseWithCovarianceStamped",
    T_TWIST: "geometry_msgs/msg/TwistWithCovarianceStamped",
}


class Cdr:
    """The little-endian CDR of ROS 2: alignments count from after the 4 byte encapsulation header."""

    def __init__(self):
        self.b = bytearray(b"\x00\x01\x00\x00")

    def align(self, n):
        self.b += b"\0" * (-(len(self.b) - 4) % n)

    def u8(self, v):
        self.b.append(v)

    def u16(self, v):
        self.align(2)
        self.b += struct.pack("<H", v)

    def u32(self, v):
        self.align(4)
        self.b += struct.pack("<I", v)

    def i32(self, v):
        self.align(4)
        self.b += struct.pack("<i", v)

    def f64(self, *v):
        self.align(8)
        self.b += struct.pack("<%dd" % len(v), *v)

    def string(self, s):
        raw = s.encode() + b"\0"
        self.u32(len(raw))
        self.b += raw

    def blob(self, data):
        self.u32(len(data))
        self.b += data

    def header(self, stamp, frame):
        self.i32(stamp // 1_000_000_000)
        self.u32(stamp % 1_000_000_000)
        self.string(frame)


def quat_of(m):
    """The quaternion (x, y, z, w) of a rotation matrix."""
    w = math.sqrt(max(0.0, 1 + m[0, 0] + m[1, 1] + m[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + m[0, 0] - m[1, 1] - m[2, 2])) / 2, m[2, 1] - m[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - m[0, 0] + m[1, 1] - m[2, 2])) / 2, m[0, 2] - m[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - m[0, 0] - m[1, 1] + m[2, 2])) / 2, m[1, 0] - m[0, 1])
    return x, y, z, w


def lidar_in_base():
    """The rotation that takes the lidar's ground normal to the vertical of base_link (the shortest one), and the lidar's offset."""
    n = np.array([-math.tan(math.radians(LIDAR_PITCH_DEG)), math.tan(math.radians(LIDAR_ROLL_DEG)), 1.0])
    n /= np.linalg.norm(n)
    z = np.array([0.0, 0.0, 1.0])
    v, c = np.cross(n, z), n @ z
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    rot = np.eye(3) + vx + vx @ vx / (1 + c)
    return rot, np.array([0.0, 0.0, LIDAR_HEIGHT])


def tf_static(stamp, rot, offset):
    w = Cdr()
    w.u32(3)
    for parent, child, t, q in (
        (BASE, LIDAR, offset, quat_of(rot)),
        (BASE, GNSS, offset, (0.0, 0.0, 0.0, 1.0)),
        (LIDAR, CAMERA, CAMERA_IN_LIDAR_T, CAMERA_IN_LIDAR_Q),
    ):
        w.header(stamp, parent)
        w.string(child)
        w.f64(*t)
        w.f64(*q)
    return bytes(w.b)


def cloud(stamp, xyzi):
    w = Cdr()
    w.header(stamp, BASE)
    w.u32(1), w.u32(len(xyzi))
    w.u32(4)
    for i, name in enumerate("x y z intensity".split()):
        w.string(name), w.u32(4 * i), w.u8(7), w.u32(1)  # FLOAT32
    w.u8(0), w.u32(16), w.u32(16 * len(xyzi))
    w.blob(xyzi.astype("<f4").tobytes())
    w.u8(1)
    return bytes(w.b)


def jpeg(stamp, m):
    assert m.encoding == "bgr8" and (m.width, m.height) == (WIDTH, HEIGHT), (m.encoding, m.width, m.height)
    rgb = Image.frombuffer("RGB", (m.width, m.height), bytes(m.data), "raw", "BGR", m.step, 1)
    out = io.BytesIO()
    rgb.save(out, "JPEG", quality=QUALITY)
    w = Cdr()
    w.header(stamp, CAMERA)
    w.string("bgr8; jpeg compressed bgr8")
    w.blob(out.getvalue())
    return bytes(w.b)


def camera_info(stamp):
    w = Cdr()
    w.header(stamp, CAMERA)
    w.u32(HEIGHT), w.u32(WIDTH), w.string("plumb_bob")
    w.u32(5), w.f64(0.0, 0.0, 0.0, 0.0, 0.0)
    w.f64(CAMERA_F, 0, CAMERA_CX, 0, CAMERA_F, CAMERA_CY, 0, 0, 1)
    w.f64(1, 0, 0, 0, 1, 0, 0, 0, 1)
    w.f64(CAMERA_F, 0, CAMERA_CX, 0, 0, CAMERA_F, CAMERA_CY, 0, 0, 0, 1, 0)
    w.u32(0), w.u32(0)
    w.u32(0), w.u32(0), w.u32(0), w.u32(0), w.u8(0)
    return bytes(w.b)


def fix(stamp, m):
    w = Cdr()
    w.header(stamp, GNSS)
    w.b.append(m.status.status & 0xFF)
    w.u16(m.status.service or 1)
    w.f64(m.latitude, m.longitude, m.altitude)
    w.f64(4.0, 0, 0, 0, 4.0, 0, 0, 0, 16.0)  # the dataset gives none: 2 m across, 4 m up
    w.u8(2)  # COVARIANCE_TYPE_DIAGONAL_KNOWN
    return bytes(w.b)


def covariance(diag):
    c = [0.0] * 36
    for i, v in enumerate(diag):
        c[i * 7] = v
    return c


def pose(stamp, T):
    w = Cdr()
    w.header(stamp, MAP)
    w.f64(*T[:3, 3])
    w.f64(*quat_of(T[:3, :3]))
    w.f64(*covariance(POSE_COV))
    return bytes(w.b)


def twist(stamp, v, wz):
    w = Cdr()
    w.header(stamp, BASE)
    w.f64(*v, 0.0, 0.0, wz)
    w.f64(*covariance(TWIST_COV))
    return bytes(w.b)


def planar(poses):
    """The poses on the ground: their position in the plane and their heading, with no roll, pitch or height."""
    out = np.repeat(np.eye(4)[None], len(poses), axis=0)
    yaw = np.arctan2(poses[:, 1, 0], poses[:, 0, 0])
    out[:, 0, 0], out[:, 0, 1], out[:, 1, 0], out[:, 1, 1] = np.cos(yaw), -np.sin(yaw), np.sin(yaw), np.cos(yaw)
    out[:, :2, 3] = poses[:, :2, 3]
    return out


def enu(lat, lon, lat0, lon0):
    """East and north of (lat, lon) from (lat0, lon0), in metres, on the sphere (a drive of a few km)."""
    r = 6378137.0
    return (math.radians(lon - lon0) * r * math.cos(math.radians(lat0)), math.radians(lat - lat0) * r)


def align_to_gnss(times, poses, fixes):
    """The 2D rotation and offset that best put the odometry's positions on the GNSS track (east-north about the first fix)."""
    lat0, lon0 = fixes[0][1], fixes[0][2]
    updates, last = [], None
    for t, lat, lon in fixes:
        if (lat, lon) != last:  # the fix repeats its last position between updates
            updates.append((t, *enu(lat, lon, lat0, lon0)))
            last = (lat, lon)
    g = np.array(updates)
    inside = (g[:, 0] >= times[0]) & (g[:, 0] <= times[-1])
    g = g[inside]
    odo = np.c_[np.interp(g[:, 0], times, poses[:, 0, 3]), np.interp(g[:, 0], times, poses[:, 1, 3])]
    if len(g) < 3 or np.ptp(g[:, 1:], axis=0).max() < 20:
        print(f"the GNSS moved too little for a fit ({len(g)} updates): map is the odometry's start", file=sys.stderr)
        return np.eye(4), (lat0, lon0)
    a, b = odo - odo.mean(0), g[:, 1:] - g[:, 1:].mean(0)
    u, _, vt = np.linalg.svd(a.T @ b)
    r2 = (u @ vt).T
    if np.linalg.det(r2) < 0:
        vt[-1] *= -1
        r2 = (u @ vt).T
    t2 = g[:, 1:].mean(0) - r2 @ odo.mean(0)
    residual = np.linalg.norm(odo @ r2.T + t2 - g[:, 1:], axis=1)
    print(f"odometry on the GNSS: {len(g)} updates, yaw {math.degrees(math.atan2(r2[1, 0], r2[0, 0])):.1f} deg, "
          f"residual median {np.median(residual):.1f} m, p90 {np.percentile(residual, 90):.1f} m", file=sys.stderr)
    T = np.eye(4)
    T[:2, :2], T[:2, 3] = r2, t2
    return T, (lat0, lon0)


def main():
    src, dst = sys.argv[1], sys.argv[2]
    start = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
    duration = float(sys.argv[4]) if len(sys.argv) > 4 else math.inf
    rot, offset = lidar_in_base()
    cfg = KISSConfig()
    cfg.data.max_range, cfg.data.min_range, cfg.data.deskew = 80.0, 3.0, False
    cfg.mapping.voxel_size = 1.0
    odometry = KissICP(cfg)

    out = sqlite3.connect(dst)
    out.executescript(
        """
        CREATE TABLE IF NOT EXISTS schema(schema_version INTEGER PRIMARY KEY, ros_distro TEXT NOT NULL);
        CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT NOT NULL, type TEXT NOT NULL,
          serialization_format TEXT NOT NULL, offered_qos_profiles TEXT NOT NULL);
        CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER NOT NULL, timestamp INTEGER NOT NULL,
          data BLOB NOT NULL);
        """
    )
    ids = {name: i + 1 for i, name in enumerate(TYPES)}
    out.executemany("INSERT INTO topics VALUES (?,?,?,?,?)", [(ids[n], n, t, "cdr", "") for n, t in TYPES.items()])

    def put(topic, stamp, data):
        out.execute("INSERT INTO messages(topic_id, timestamp, data) VALUES (?,?,?)", (ids[topic], stamp, data))

    times, poses, fixes, first, next_tf = [], [], [], None, 0
    counts = dict.fromkeys(TYPES, 0)
    with open(src, "rb") as f:
        reader = make_reader(f, decoder_factories=[DecoderFactory()])
        for _, channel, message, m in reader.iter_decoded_messages(topics=["/Lidar", "/Camera", "/Gps"]):
            stamp = message.log_time
            if first is None:
                first = stamp
            if stamp < first + start * 1e9:
                continue
            if stamp > first + (start + duration) * 1e9:
                break
            if stamp >= next_tf:
                put(T_TF, stamp, tf_static(stamp, rot, offset))
                counts[T_TF] += 1
                next_tf = stamp + 1_000_000_000
            if channel.topic == "/Lidar":
                a = np.frombuffer(bytes(m.data), np.uint8).reshape(-1, m.point_step)
                xyzi = np.c_[a[:, :12].copy().view("<f4").reshape(-1, 3), a[:, 16:20].copy().view("<f4")]
                xyzi = xyzi[np.isfinite(xyzi).all(1)]
                xyzi[:, :3] = xyzi[:, :3] @ rot.T + offset
                put(T_CLOUD, stamp, cloud(stamp - SCAN_NS, xyzi))
                odometry.register_frame(xyzi[:, :3].astype(np.float64), np.zeros(len(xyzi)))
                times.append(stamp)
                poses.append(odometry.last_pose.copy())
                counts[T_CLOUD] += 1
            elif channel.topic == "/Camera":
                put(T_IMAGE, stamp, jpeg(stamp, m))
                put(T_INFO, stamp, camera_info(stamp))
                counts[T_IMAGE] += 1
                counts[T_INFO] += 1
            else:
                put(T_FIX, stamp, fix(stamp, m))
                fixes.append((stamp * 1e-9, m.latitude, m.longitude))
                counts[T_FIX] += 1
            if sum(counts.values()) % 2000 == 0:
                print(f"{(stamp - first) * 1e-9:.0f} s of the drive", file=sys.stderr)
                out.commit()

    poses = planar(np.array(poses))
    seconds = np.array(times) * 1e-9
    to_map, origin = align_to_gnss(seconds, poses, fixes)
    poses = np.einsum("ij,njk->nik", to_map, poses)
    for k, stamp in enumerate(times):
        put(T_POSE, stamp, pose(stamp - SCAN_NS, poses[k]))
        a, b = max(k - 1, 0), min(k + 1, len(times) - 1)
        if a == b:
            continue
        rel = np.linalg.inv(poses[a]) @ poses[b]  # the motion between the scans around this one, in base_link
        dt = seconds[b] - seconds[a]
        put(T_TWIST, stamp, twist(stamp - SCAN_NS, rel[:3, 3] / dt, math.atan2(rel[1, 0], rel[0, 0]) / dt))
        counts[T_TWIST] += 1
    counts[T_POSE] = len(times)
    out.commit()
    out.close()
    for topic, n in counts.items():
        print(f"{topic}: {n}", file=sys.stderr)
    print(f"map origin (the first fix): latitude {origin[0]!r}, longitude {origin[1]!r}", file=sys.stderr)


main()
