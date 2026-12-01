#!/usr/bin/env python3
"""Cuts the three cameras of an Isuzu bag into a rosbag2 bag that `hypha convert` turns into an MCAP.

usage: make_camera_slice.py <all-sensors-bag4.db3> <out.db3> <seconds> [start_utc_s]
       hypha convert --topic ... -o isuzu_cameras_slice.mcap <out.db3>   (the topics are printed)

The bag holds the cameras as raw `bgr8` images (`/lucid_vision/camera_N/raw_image`, 465 x 720) and their
`camera_info`. The cameras of the vehicle send them over a link that compresses, so the slice holds
each frame as a JPEG `sensor_msgs/CompressedImage` (`<topic>/compressed`, quality 90, the format string
of image_transport), which gives the decompressor something to decompress. The camera infos are copied
unchanged. The window starts at `start_utc_s` (default: the start of the lidar slice, 1656075302.395).
"""
import io
import sqlite3
import struct
import sys

from PIL import Image

QUALITY = 90
DEFAULT_START = 1656075302.395013283


class Cdr:
    """The little-endian CDR of ROS 2: alignments count from after the 4 byte encapsulation header."""

    def __init__(self, data):
        self.d, self.o = data, 4

    def align(self, n):
        self.o = 4 + ((self.o - 4 + n - 1) & ~(n - 1))

    def u32(self):
        self.align(4)
        (v,) = struct.unpack_from("<I", self.d, self.o)
        self.o += 4
        return v

    def i32(self):
        self.align(4)
        (v,) = struct.unpack_from("<i", self.d, self.o)
        self.o += 4
        return v

    def string(self):
        n = self.u32()
        s = self.d[self.o : self.o + n - 1].decode()
        self.o += n
        return s

    def u8(self):
        v = self.d[self.o]
        self.o += 1
        return v

    def bytes(self, n):
        v = self.d[self.o : self.o + n]
        self.o += n
        return v


class CdrWriter:
    def __init__(self):
        self.b = bytearray(b"\x00\x01\x00\x00")

    def align(self, n):
        while (len(self.b) - 4) % n:
            self.b.append(0)

    def u32(self, v):
        self.align(4)
        self.b += struct.pack("<I", v)

    def i32(self, v):
        self.align(4)
        self.b += struct.pack("<i", v)

    def string(self, s):
        raw = s.encode() + b"\0"
        self.u32(len(raw))
        self.b += raw


def compress(data):
    c = Cdr(data)
    sec, nsec, frame = c.i32(), c.u32(), c.string()
    height, width, encoding = c.u32(), c.u32(), c.string()
    c.u8()  # is_bigendian
    step = c.u32()
    n = c.u32()
    assert encoding == "bgr8" and step == width * 3 and n == height * step, (encoding, step, n)
    rgb = Image.frombuffer("RGB", (width, height), c.bytes(n), "raw", "BGR", 0, 1)
    jpeg = io.BytesIO()
    rgb.save(jpeg, "JPEG", quality=QUALITY)
    w = CdrWriter()
    w.i32(sec), w.u32(nsec), w.string(frame)
    w.string("bgr8; jpeg compressed bgr8")
    w.u32(len(jpeg.getvalue()))
    w.b += jpeg.getvalue()
    return bytes(w.b)


def main():
    src, dst, seconds = sys.argv[1], sys.argv[2], float(sys.argv[3])
    start = float(sys.argv[4]) if len(sys.argv) > 4 else DEFAULT_START
    t0, t1 = int(start * 1e9), int((start + seconds) * 1e9)
    inp = sqlite3.connect(f"file:{src}?mode=ro", uri=True)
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
    topics = []
    for tid, name, typ, fmt, qos in inp.execute(
        "SELECT id, name, type, serialization_format, offered_qos_profiles FROM topics "
        "WHERE name LIKE '/lucid_vision/%'"
    ):
        image = name.endswith("/raw_image")
        out_name, out_type = (name + "/compressed", "sensor_msgs/msg/CompressedImage") if image else (name, typ)
        out.execute("INSERT INTO topics VALUES (?,?,?,?,?)", (tid, out_name, out_type, fmt, qos))
        topics.append(out_name)
        for ts, data in inp.execute(
            "SELECT timestamp, data FROM messages WHERE topic_id=? AND timestamp>=? AND timestamp<? ORDER BY timestamp",
            (tid, t0, t1),
        ):
            out.execute(
                "INSERT INTO messages(topic_id, timestamp, data) VALUES (?,?,?)",
                (tid, ts, compress(data) if image else data),
            )
    out.commit()
    print(" ".join(f"--topic {t}" for t in topics))


main()
