"""Readers of the two output recordings of a run of the Autoware comparison, with the standard library only (the host that makes the report has no
mcap or lz4 package; CI has none either).

    read_hypha_outputs(<outputs.mcap>)   Hypha's `hypha record`: an MCAP file whose chunks are lz4 and whose messages are ROS 1 serialised (`ros1msg`)
    read_ros2_outputs(<outputs dir>)     `ros2 bag record -s sqlite3`: <dir>/*.db3, the messages are CDR (little endian)

Both return {"tracking": [(stamp_ns, objects)], "kinematic": [(stamp_ns, x, y)]} in the order of recording: the header stamp of each message of
/perception/object_recognition/tracking/objects (and the number of tracked objects in it) and of /localization/kinematic_state (and the position of its
pose). Anything that is not as expected raises BagError: the report then says that the run's outputs could not be read, it never counts them as 0.

Hypha's recording also holds the `~/state` (`/<node>/state`, hypha_msgs/NodeState, published every second of the clock) of every node: read_hypha_outputs adds
"states": {node: the last NodeState decoded} (a node whose state is not in the recording is not in it). The clock stops with the player, so the last state of a node is
at most about a second before the end of the player: its `dropped` counters are those of the whole window up to there.
"""
from __future__ import annotations

import sqlite3
import struct
from pathlib import Path

TRACKING = "/perception/object_recognition/tracking/objects"
KINEMATIC = "/localization/kinematic_state"


class BagError(Exception):
    pass


# --------------------------------------------------------------------------------------------------------------------------------------------
# LZ4 (the frame format of the MCAP chunks)

def lz4_block(src: bytes, out: bytearray) -> None:
    """Decompress one LZ4 block, appending to `out` (which holds the earlier blocks of a frame: a match may reach back into them)."""
    i, n = 0, len(src)
    try:
        while i < n:
            token = src[i]
            i += 1
            literals = token >> 4
            if literals == 15:
                while True:
                    extra = src[i]
                    i += 1
                    literals += extra
                    if extra != 255:
                        break
            out += src[i:i + literals]
            i += literals
            if i >= n:  # the last sequence has literals only
                break
            offset = src[i] | (src[i + 1] << 8)
            i += 2
            length = token & 15
            if length == 15:
                while True:
                    extra = src[i]
                    i += 1
                    length += extra
                    if extra != 255:
                        break
            length += 4
            start = len(out) - offset
            if offset == 0 or start < 0:
                raise BagError("lz4: a match reaches before the start of the data")
            if offset >= length:
                out += out[start:start + length]
            else:  # an overlapping match repeats the last `offset` bytes
                for k in range(length):
                    out.append(out[start + k])
    except IndexError:
        raise BagError("lz4: the block ends inside a sequence") from None


def lz4_frame(data: bytes) -> bytes:
    if data[:4] != b"\x04\x22\x4d\x18":
        raise BagError("lz4: not a frame")
    flags = data[4]
    i = 6
    if flags & 0x08:  # content size
        i += 8
    if flags & 0x01:  # dictionary id
        i += 4
    i += 1  # header checksum
    out = bytearray()
    while True:
        (size,) = struct.unpack_from("<I", data, i)
        i += 4
        if size == 0:
            break
        raw = size & 0x80000000
        size &= 0x7FFFFFFF
        block = data[i:i + size]
        i += size
        if flags & 0x10:  # block checksum
            i += 4
        if raw:
            out += block
        else:
            lz4_block(block, out)
    return bytes(out)


# --------------------------------------------------------------------------------------------------------------------------------------------
# MCAP

def _records(buf: bytes, pos: int = 0, end: int | None = None):
    end = len(buf) if end is None else end
    while pos + 9 <= end:
        opcode = buf[pos]
        (length,) = struct.unpack_from("<Q", buf, pos + 1)
        if pos + 9 + length > end:
            raise BagError("mcap: a record runs past the end of the file")
        yield opcode, buf[pos + 9:pos + 9 + length]
        pos += 9 + length


def _string(body: bytes, offset: int):
    (n,) = struct.unpack_from("<I", body, offset)
    return body[offset + 4:offset + 4 + n], offset + 4 + n


def mcap_messages(path: Path, definitions: dict | None = None):
    """-> {topic: [(log_time_ns, payload)]} of an MCAP file (messages in chunks, lz4 or uncompressed, or at the top level).
    `definitions`, when given, gets {topic: the text of its schema}."""
    data = Path(path).read_bytes()
    if data[:8] != b"\x89MCAP0\r\n":
        raise BagError(f"{path}: not an MCAP file")
    channels: dict[int, str] = {}
    schemas: dict[int, str] = {}
    result: dict[str, list] = {}

    def handle(opcode: int, body: bytes) -> None:
        if opcode == 3:  # schema: id u16, name, encoding, data
            (schema_id,) = struct.unpack_from("<H", body, 0)
            _, offset = _string(body, 2)
            _, offset = _string(body, offset)
            schemas[schema_id] = _string(body, offset)[0].decode(errors="replace")
        elif opcode == 4:  # channel: id u16, schema id u16, topic, message encoding, metadata
            channel_id, schema_id = struct.unpack_from("<HH", body, 0)
            topic, _ = _string(body, 4)
            channels[channel_id] = topic.decode()
            if definitions is not None:
                definitions[topic.decode()] = schemas.get(schema_id, "")
        elif opcode == 5:  # message: channel u16, sequence u32, log time u64, publish time u64, data
            channel_id, _, log_time, _ = struct.unpack_from("<HIQQ", body, 0)
            result.setdefault(channels.get(channel_id, f"#{channel_id}"), []).append((log_time, body[22:]))
        elif opcode == 6:  # chunk: start u64, end u64, uncompressed size u64, crc u32, compression, records size u64, records
            _, _, size, _ = struct.unpack_from("<QQQI", body, 0)
            compression, offset = _string(body, 28)
            (length,) = struct.unpack_from("<Q", body, offset)
            records = body[offset + 8:offset + 8 + length]
            if compression == b"lz4":
                records = lz4_frame(records)
            elif compression == b"zstd":
                try:
                    import zstandard
                except ImportError:
                    raise BagError("mcap: a zstd chunk and no zstandard module") from None
                records = zstandard.ZstdDecompressor().decompress(records, max_output_size=size)
            elif compression != b"":
                raise BagError(f"mcap: chunk compression {compression!r}")
            if len(records) != size:
                raise BagError("mcap: a chunk is not the size it says")
            for op, b in _records(records):
                handle(op, b)

    for opcode, body in _records(data, 8):
        handle(opcode, body)
    return result


# --------------------------------------------------------------------------------------------------------------------------------------------
# message bodies: ROS 1 serialisation (no alignment, no encapsulation) and CDR (aligned to the start of the data after the 4 byte header)

def _ros1_header(payload: bytes):
    """-> (stamp_ns, offset after the header): seq u32, stamp (sec u32, nsec u32), frame_id string"""
    seq, sec, nsec = struct.unpack_from("<III", payload, 0)
    n = struct.unpack_from("<I", payload, 12)[0]
    return sec * 1_000_000_000 + nsec, 16 + n


def decode_ros1_odometry(payload: bytes):
    stamp, i = _ros1_header(payload)
    n = struct.unpack_from("<I", payload, i)[0]  # child_frame_id
    i += 4 + n
    x, y, _z = struct.unpack_from("<ddd", payload, i)
    return stamp, x, y


def decode_ros1_tracked_objects(payload: bytes):
    stamp, i = _ros1_header(payload)
    (count,) = struct.unpack_from("<I", payload, i)
    return stamp, count


def decode_ros1_node_state(payload: bytes, cycles: bool = True):
    """hypha_msgs/NodeState -> {node, state, inputs: [{topic, verdict, dropped, rejected, undecodable}], log_lines_dropped}; ROS 1 serialisation (strings with a u32
    length, no alignment): node, state u8, reason and cycles[] (name, state u8, reason, steps u64, age_nanos u64, due_nanos u64) since Hypha 0.6.0
    (`cycles` False: a recording of an older one, without the two), inputs[] (topic, data_type, md5, verdict u8, age_nanos u64, stagnant u8, dropped u64, rejected u64, undecodable u64),
    log_lines_dropped u64, log_write_failures u64, checks[] (not read)"""
    i = 0

    def string():
        nonlocal i
        (n,) = struct.unpack_from("<I", payload, i)
        value = payload[i + 4:i + 4 + n]
        if len(value) != n:
            raise IndexError("a string runs past the end")
        i += 4 + n
        return value.decode(errors="replace")
    node = string()
    state = payload[i]
    i += 1
    if cycles:
        string()
        (count,) = struct.unpack_from("<I", payload, i)
        i += 4
        for _ in range(count):
            string()
            i += 1
            string()
            i += 24
    (count,) = struct.unpack_from("<I", payload, i)
    i += 4
    inputs = []
    for _ in range(count):
        topic = string()
        string()
        string()
        verdict = payload[i]
        i += 1
        _age, _stagnant, dropped, rejected, undecodable = struct.unpack_from("<QBQQQ", payload, i)
        i += 33
        inputs.append({"topic": topic, "verdict": verdict, "dropped": dropped, "rejected": rejected, "undecodable": undecodable})
    (log_dropped,) = struct.unpack_from("<Q", payload, i)
    return {"node": node, "state": state, "inputs": inputs, "log_lines_dropped": log_dropped}


class _Cdr:
    def __init__(self, payload: bytes):
        if len(payload) < 4 or payload[1] not in (1, 3):  # 0x0001 little endian CDR (0x0003: with parameter list headers, also little endian)
            raise BagError("cdr: not little endian CDR")
        self.data = payload
        self.pos = 4

    def align(self, n: int) -> None:
        self.pos += (-(self.pos - 4)) % n

    def take(self, fmt: str):
        """one primitive after the other, each aligned to its own size"""
        values = []
        for code in fmt:
            size = struct.calcsize(code)
            self.align(size)
            values.append(struct.unpack_from("<" + code, self.data, self.pos)[0])
            self.pos += size
        return tuple(values)

    def string(self) -> bytes:
        (n,) = self.take("I")
        value = self.data[self.pos:self.pos + n]
        self.pos += n
        return value

    def header(self) -> int:
        sec, nsec = self.take("iI")
        self.string()
        return sec * 1_000_000_000 + nsec


def decode_cdr_odometry(payload: bytes):
    cdr = _Cdr(payload)
    stamp = cdr.header()
    cdr.string()  # child_frame_id
    x, y, _z = cdr.take("ddd")
    return stamp, x, y


def decode_cdr_tracked_objects(payload: bytes):
    cdr = _Cdr(payload)
    stamp = cdr.header()
    (count,) = cdr.take("I")
    return stamp, count


# --------------------------------------------------------------------------------------------------------------------------------------------

def _decode_all(messages: dict, kinematic, tracking) -> dict:
    try:
        return {"tracking": [tracking(p) for p in messages.get(TRACKING, [])],
                "kinematic": [kinematic(p) for p in messages.get(KINEMATIC, [])]}
    except (struct.error, IndexError) as error:
        raise BagError(f"a message does not decode: {error}") from None


def read_hypha_outputs(path: Path) -> dict:
    definitions: dict[str, str] = {}
    messages = {topic: [payload for _, payload in rows] for topic, rows in mcap_messages(Path(path), definitions).items()}
    result = _decode_all(messages, decode_ros1_odometry, decode_ros1_tracked_objects)
    states = {}
    for topic, rows in messages.items():
        if topic.endswith("/state") and rows and topic.count("/") == 2:
            try:
                state = decode_ros1_node_state(rows[-1], cycles="hypha_msgs/NodeCycle" in definitions.get(topic, ""))
            except (struct.error, IndexError):
                raise BagError(f"the last message of {topic} does not decode as a NodeState") from None
            states[state["node"]] = state
    result["states"] = states
    return result


def read_ros2_outputs(directory: Path) -> dict:
    files = sorted(Path(directory).glob("*.db3"))
    if not files:
        raise BagError(f"{directory}: no .db3 file")
    messages: dict[str, list] = {}
    for file in files:
        try:
            connection = sqlite3.connect(f"file:{file}?mode=ro", uri=True)
            try:
                topics = dict(connection.execute("select id, name from topics"))
                for topic_id, data in connection.execute("select topic_id, data from messages order by id"):
                    messages.setdefault(topics[topic_id], []).append(bytes(data))
            finally:
                connection.close()
        except sqlite3.Error as error:
            raise BagError(f"{file}: {error}") from None
    return _decode_all(messages, decode_cdr_odometry, decode_cdr_tracked_objects)


def read_outputs(run_dir: Path, layout: str) -> dict:
    """The outputs of a run directory: outputs.mcap for hypha, outputs/ (rosbag2) for the ROS 2 layouts."""
    run_dir = Path(run_dir)
    if layout == "hypha":
        path = run_dir / "outputs.mcap"
        if not path.is_file():
            raise BagError(f"{path}: missing")
        return read_hypha_outputs(path)
    path = run_dir / "outputs"
    if not path.is_dir():
        raise BagError(f"{path}: missing")
    return read_ros2_outputs(path)
