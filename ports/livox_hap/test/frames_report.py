#!/usr/bin/env python3
"""The frames that `hypha topic echo -p /livox/lidar` printed against the packets the simulator sent.

usage: frames_report.py <frames.csv> <send times> <time type>

The CSV has one row per frame, of which the first columns are kept: %time (the send stamp of the
frame, ns), header.stamp.secs, header.stamp.nsecs, width, and data0 to data3, the four bytes of the
x of the first point. <send times> is the file the simulator wrote with --send-times: the time in ns
at which it sent each point packet.

The packet that completes a frame is its first packet plus the packets it holds minus one. Its
first packet is found
  - with a synchronised lidar (time type 1) from the stamp of the frame: the stamp of packet n is
    1.7e18 ns + n x 212,400 ns;
  - without (time type 0) from the first point itself: the simulator's x in mm is
    1000 + (37 g) mod 20000 for the point g, so x gives g mod 20000, and the stamp (the time the node
    received the packet) picks the packet among those 20,000 points apart.
The report is the time from the send of the last packet to the send stamp of the frame, and, for a
synchronised lidar, whether each printed frame is a frame that the stamps cut: the cut is the
rule of the driver written again here from the protocol (the last point of the frame is in a whole
millisecond that is a multiple of 100, at least 99 ms after its first point), so a packet lost
inside a frame, or at its end, would make it differ.
"""
import array
import statistics
import struct
import sys

PACKET_NS = 212_400
POINT_NS = 2_212  # 2124 x 0.1 us over 96 points, as the SDK's callback divides them
POINTS = 96
START_NS = 1_700_000_000_000_000_000

frames_csv, times_file, time_type = sys.argv[1], sys.argv[2], int(sys.argv[3])
sent = array.array("q")
with open(times_file, "rb") as handle:
    sent.frombytes(handle.read())

lines = [line.rstrip("\n").split(",") for line in open(frames_csv) if line.strip()]
header, rows = lines[0], lines[1:]
column = {name: index for index, name in enumerate(header)}


def expected_frames(packets):
    """(first packet, packets) of the frames that the stamps cut out of a stream of `packets` packets."""
    frames, first = set(), 0
    for packet in range(packets):
        last_ns = START_NS + packet * PACKET_NS + (POINTS - 1) * POINT_NS
        first_ns = START_NS + first * PACKET_NS
        if (last_ns // 1_000_000) % 100 == 0 and last_ns - first_ns >= 99_000_000:
            frames.add((first, packet - first + 1))
            first = packet + 1
    return frames


def packet_of_first_point(row, stamp_ns):
    if time_type == 1:
        return round((stamp_ns - START_NS) / PACKET_NS)
    x = struct.unpack("<f", bytes(int(row[column[f"data{index}"]]) for index in range(4)))[0]
    x_mm = round(x * 1000)
    point_mod = ((x_mm - 1000) * pow(37, -1, 20000)) % 20000
    near = min(range(len(sent)), key=lambda index: abs(sent[index] - stamp_ns))  # within a few ms
    candidates = [point_mod + 20000 * k for k in range(near * POINTS // 20000 - 2, near * POINTS // 20000 + 3)]
    point = min(candidates, key=lambda candidate: abs(candidate - near * POINTS))
    return point // POINTS


frames = []
for row in rows:
    send_ns = int(row[column["%time"]])
    stamp_ns = int(row[column["header.stamp.secs"]]) * 1_000_000_000 + int(row[column["header.stamp.nsecs"]])
    frames.append((packet_of_first_point(row, stamp_ns), int(row[column["width"]]) // POINTS, send_ns))

print(f"frames printed: {len(frames)}, of {sum(f[1] for f in frames)} packets")
if time_type == 1:
    grid = expected_frames(len(sent))
    different = [(first, packets) for first, packets, _ in frames if (first, packets) not in grid]
    print(f"printed frames that are not a frame of the stamps' cut: {len(different)} of {len(frames)}")

delays = [(send_ns - sent[first + packets - 1]) / 1e6 for first, packets, send_ns in frames if 0 <= first + packets - 1 < len(sent)]
if delays:
    delays.sort()
    print(f"last packet sent to frame stamped [ms], n = {len(delays)}: min {delays[0]:.2f}  median "
          f"{statistics.median(delays):.2f}  p90 {delays[int(len(delays) * 0.9) - 1]:.2f}  max {delays[-1]:.2f}")
