#!/usr/bin/env python3
"""Writes a small, synthetic pcap of one Hesai PandarXT-32 (protocol 6.1) to run the driver
without hardware. The data is made up, not recorded; only the packet layout is the vendor's
(libhesai/UdpProtocol/udp_protocol_v6_1.h, libhesai/UdpParser/include/udp6_1_parser.h).

    make_xt32_pcap.py <out.pcap> [frames [lost]]

Every frame is PACKETS_PER_FRAME packets of 1080 bytes, 8 blocks of 32 channels each: 64000
points at 10 Hz, 0.18 degrees between two blocks. All numbers are fixed, so a test can compute
what each point has to be:

    distance of channel c in block b   (1000 + 10 * c + b) * 4 mm
    reflectivity in packet p           (7 * p + 3 * b + c) mod 256
    azimuth of block b in packet p     ((8 * p + b) * 18) mod 36000, in 0.01 degrees
    time of packet p of frame f        BASE_UNIX_S + f * 0.1 s + p * 400 us, in the packet's
                                       UTC field (seconds, big endian) and timestamp (us)
    sequence number of a packet        0, 1, 2, ... in the order of the file

With `lost` the sequence numbers jump by `lost` once, before the first packet of frame 2: the
driver sees that many packets lost, though the file holds every packet.
"""
import struct
import sys

BASE_UNIX_S = 1_700_000_000
CHANNELS = 32
BLOCKS = 8
PACKETS_PER_FRAME = 250
FRAME_US = 100_000
PACKET_US = FRAME_US // PACKETS_PER_FRAME
UDP_PORT = 2368
DISTANCE_UNIT_MM = 4
MOTOR_RPM = 600


def distance_raw(channel, block):
    return 1000 + 10 * channel + block


def reflectivity(packet, block, channel):
    return (7 * packet + 3 * block + channel) % 256


def azimuth(packet, block):
    return ((BLOCKS * packet + block) * 18) % 36000


def lidar_packet(frame, packet, sequence):
    """One 1080 byte UDP payload: pre-header, header, 8 blocks, tail."""
    pre_header = struct.pack("<2sBBBB", b"\xee\xff", 6, 1, 0, 0)
    header = struct.pack("<BBBBBB", CHANNELS, BLOCKS, 0, DISTANCE_UNIT_MM, 0, 1)  # status: seq
    body = b""
    for block in range(BLOCKS):
        body += struct.pack("<H", azimuth(packet, block))
        for channel in range(CHANNELS):
            body += struct.pack("<HBB", distance_raw(channel, block),
                                reflectivity(packet, block, channel), 255)
    time_us = frame * FRAME_US + packet * PACKET_US
    unix_s = BASE_UNIX_S + time_us // 1_000_000
    reserved = struct.pack("<HB", 0, 0)
    tail = (reserved * 3
            + struct.pack("<BBH", 0, 0x37, MOTOR_RPM)       # shutdown, strongest return, rpm
            + b"\x00\x00" + struct.pack(">I", unix_s)       # UTC field 0: seconds since 1970
            + struct.pack("<IBI", time_us % 1_000_000, 0, sequence))
    payload = pre_header + header + body + tail
    assert len(payload) == 1080, len(payload)
    return payload


def ip_checksum(header):
    total = sum(struct.unpack(">10H", header))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return ~total & 0xFFFF


def ethernet_frame(payload):
    udp = struct.pack(">HHHH", 10110, UDP_PORT, 8 + len(payload), 0)
    ip = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(udp) + len(payload), 0,
                               0x4000, 64, 17, 0, bytes([192, 168, 1, 201]),
                               bytes([255, 255, 255, 255])))
    ip[10:12] = struct.pack(">H", ip_checksum(bytes(ip)))
    ethernet = b"\xff" * 6 + bytes([0x00, 0x0A, 0x35, 0x00, 0x1E, 0x53]) + b"\x08\x00"
    return ethernet + bytes(ip) + udp + payload


def write_pcap(path, frames, lost):
    with open(path, "wb") as out:
        out.write(struct.pack("<IHHiIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, 1))
        sequence = 0
        for frame in range(frames):
            if frame == 2:
                sequence += lost
            for packet in range(PACKETS_PER_FRAME):
                data = ethernet_frame(lidar_packet(frame, packet, sequence))
                time_us = frame * FRAME_US + packet * PACKET_US
                out.write(struct.pack("<IIII", BASE_UNIX_S + time_us // 1_000_000,
                                      time_us % 1_000_000, len(data), len(data)))
                out.write(data)
                sequence += 1


if __name__ == "__main__":
    write_pcap(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 6,
               int(sys.argv[3]) if len(sys.argv) > 3 else 0)
