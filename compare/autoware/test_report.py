"""Tests of report.py and bags.py on small synthetic run directories.

    python3 -m unittest compare/autoware/test_report.py

A run directory here has what run_stack.sh writes (pids.txt, samples.jsonl, snapshots.jsonl, events.env, exit_code, host_load.txt, drop_caches.txt,
unlisted.txt, node-logs/) and the output recording of its side: an MCAP file with lz4 chunks and ROS 1 messages (hypha), or a rosbag2 sqlite3 bag with CDR
messages (the ROS 2 layouts). Both are written here byte by byte, independently of the readers.
"""
import json
import math
import sqlite3
import struct
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bags  # noqa: E402
import report  # noqa: E402

T0 = 1000.0
HZ = 100  # CLK_TCK


# ---------------------------------------------------------------------------------------------------------------- the recordings

def ros1_header(stamp_ns, frame=b"map"):
    return struct.pack("<III", 0, stamp_ns // 10**9, stamp_ns % 10**9) + struct.pack("<I", len(frame)) + frame


def ros1_odometry(stamp_ns, x, y):
    child = b"base_link"
    return ros1_header(stamp_ns) + struct.pack("<I", len(child)) + child + struct.pack("<ddd", x, y, 0.0) + b"\0" * 100


def ros1_tracked(stamp_ns, n):
    return ros1_header(stamp_ns) + struct.pack("<I", n) + b"\0" * 8


def record(opcode, body):
    return bytes([opcode]) + struct.pack("<Q", len(body)) + body


def mstring(text):
    data = text.encode()
    return struct.pack("<I", len(data)) + data


def lz4_frame_raw(data):
    """an LZ4 frame whose only block is stored (the high bit of the block size), independent blocks, no checksums"""
    return b"\x04\x22\x4d\x18" + bytes([0x60, 0x70, 0x00]) + struct.pack("<I", len(data) | 0x80000000) + data + struct.pack("<I", 0)


def ros1_node_state(node, inputs, log_dropped=0, cycles=True):
    """hypha_msgs/NodeState: node, state, reason and cycles[] (name, state, reason, steps, age_nanos, due_nanos; since Hypha 0.6.0), inputs[] (topic, data_type, md5, verdict, age_nanos, stagnant, dropped, rejected, undecodable), log counters, checks[]"""
    out = mstring(node) + bytes([0])
    if cycles:
        out += mstring("idle") + struct.pack("<I", 1) + mstring("main") + bytes([0]) + mstring("idle") + struct.pack("<QQQ", 7, 8, 9)
    out += struct.pack("<I", len(inputs))
    for topic, dropped in inputs:
        out += mstring(topic) + mstring("pkg/T") + mstring("d9d213e8c146065ec958333c617eb1a6") + bytes([0]) + struct.pack("<QBQQQ", 5, 0, dropped, 0, 0)
    return out + struct.pack("<QQ", log_dropped, 0) + struct.pack("<I", 0)


def write_mcap(path, tracking, kinematic, compress=True, states=(), cycles=True):
    """tracking: [(stamp_ns, n)], kinematic: [(stamp_ns, x, y)], states: [(node, [(topic, dropped)])] one NodeState message each (the last is what counts)"""
    out = b"\x89MCAP0\r\n" + record(1, mstring("") + mstring(""))
    out += record(3, struct.pack("<H", 1) + mstring("nav_msgs/Odometry") + mstring("ros1msg") + struct.pack("<I", 0))
    out += record(3, struct.pack("<H", 2) + mstring("autoware_perception_msgs/TrackedObjects") + mstring("ros1msg") + struct.pack("<I", 0))
    out += record(3, struct.pack("<H", 3) + mstring("hypha_msgs/NodeState") + mstring("ros1msg") + mstring("string node\nuint8 state\n" + ("hypha_msgs/NodeCycle[] cycles\n" if cycles else "")))
    out += record(4, struct.pack("<HH", 1, 1) + mstring(bags.KINEMATIC) + mstring("ros1") + struct.pack("<I", 0))
    out += record(4, struct.pack("<HH", 2, 2) + mstring(bags.TRACKING) + mstring("ros1") + struct.pack("<I", 0))
    inner = b""
    for k, (node, inputs) in enumerate(states):
        out += record(4, struct.pack("<HH", 10 + k, 3) + mstring(f"/{node}/state") + mstring("ros1") + struct.pack("<I", 0))
        for j in range(2):  # an earlier message with more drops than the last would be a decreasing counter; the last one is the one read
            inner += record(5, struct.pack("<HIQQ", 10 + k, j, 5 + j, 5 + j) + ros1_node_state(node, inputs, cycles=cycles))
    for i, (stamp, x, y) in enumerate(kinematic):
        inner += record(5, struct.pack("<HIQQ", 1, i, stamp, stamp) + ros1_odometry(stamp, x, y))
    for i, (stamp, n) in enumerate(tracking):
        inner += record(5, struct.pack("<HIQQ", 2, i, stamp, stamp) + ros1_tracked(stamp, n))
    if compress:
        body = struct.pack("<QQQI", 0, 0, len(inner), 0) + mstring("lz4") + struct.pack("<Q", len(lz4_frame_raw(inner))) + lz4_frame_raw(inner)
        out += record(6, body)
    else:
        out += inner
    out += record(2, b"\0" * 20)
    path.write_bytes(out + b"\x89MCAP0\r\n")


def pad(buf, n):
    buf.extend(b"\0" * ((-(len(buf) - 4)) % n))  # CDR aligns to the start of the data after the 4 byte encapsulation header


def cdr_header(buf, stamp_ns):
    pad(buf, 4)
    buf.extend(struct.pack("<iI", stamp_ns // 10**9, stamp_ns % 10**9))
    pad(buf, 4)
    buf.extend(struct.pack("<I", 4) + b"map\0")


def cdr_odometry(stamp_ns, x, y):
    buf = bytearray(b"\x00\x01\x00\x00")
    cdr_header(buf, stamp_ns)
    pad(buf, 4)
    buf.extend(struct.pack("<I", 10) + b"base_link\0")
    pad(buf, 8)
    buf.extend(struct.pack("<ddd", x, y, 0.0) + b"\0" * 100)
    return bytes(buf)


def cdr_tracked(stamp_ns, n):
    buf = bytearray(b"\x00\x01\x00\x00")
    cdr_header(buf, stamp_ns)
    pad(buf, 4)
    buf.extend(struct.pack("<I", n) + b"\0" * 8)
    return bytes(buf)


def write_db3(directory, tracking, kinematic):
    directory.mkdir(parents=True)
    connection = sqlite3.connect(directory / "outputs_0.db3")
    connection.execute("create table topics (id integer primary key, name text, type text, serialization_format text, offered_qos_profiles text)")
    connection.execute("create table messages (id integer primary key, topic_id integer, timestamp integer, data blob)")
    connection.execute("insert into topics values (1, ?, 'nav_msgs/msg/Odometry', 'cdr', '')", (bags.KINEMATIC,))
    connection.execute("insert into topics values (2, ?, 'autoware_perception_msgs/msg/TrackedObjects', 'cdr', '')", (bags.TRACKING,))
    for stamp, x, y in kinematic:
        connection.execute("insert into messages (topic_id, timestamp, data) values (1, ?, ?)", (stamp, cdr_odometry(stamp, x, y)))
    for stamp, n in tracking:
        connection.execute("insert into messages (topic_id, timestamp, data) values (2, ?, ?)", (stamp, cdr_tracked(stamp, n)))
    connection.commit()
    connection.close()


# ---------------------------------------------------------------------------------------------------------------- the run directories

def proc_entry(role, pid, ticks=0, vol=0, invol=0, threads=1, pss=1000, rss=2000, pss_shmem=0, alive=True):
    if not alive:
        return {"pid": pid, "alive": False, "role": role, "utime": None, "stime": None, "voluntary_ctxt_switches": None, "nonvoluntary_ctxt_switches": None,
                "threads": None, "rss_kb": None, "pss_kb": None, "uss_kb": None, "pss_shmem_kb": None}
    return {"pid": pid, "alive": True, "role": role, "utime": ticks, "stime": 0, "voluntary_ctxt_switches": vol, "nonvoluntary_ctxt_switches": invol,
            "threads": threads, "rss_kb": rss, "pss_kb": pss, "uss_kb": 500, "pss_shmem_kb": pss_shmem}


def container(t, usage_usec, anon=100 * 2**20, shmem=0, throttled=0, ctxt=0, load=1.0, steal=0, cpu_total=0, kernel=(0, 0, 0), udp_pages=0, sockets=0, frag=0):
    return {"cpu_pressure": None, "cpu_usage_usec": usage_usec, "cpu_user_usec": usage_usec, "cpu_system_usec": 0, "nr_periods": 0, "nr_throttled": throttled,
            "throttled_usec": 0, "memory_current": 200 * 2**20, "memory_peak": 300 * 2**20, "mem_anon": anon, "mem_file": 50 * 2**20, "mem_shmem": shmem,
            "loadavg": [load, load + 1, load + 2], "ctxt": ctxt, "shm": {"/dev/shm": {"total_kb": 2097152, "used_kb": 1024}},
            "cpu_steal_ticks": steal, "cpu_total_ticks": cpu_total,
            "mem_sock": kernel[0], "mem_kernel": kernel[1], "mem_slab": kernel[2], "mem_kernel_stack": 2 * 2**20, "mem_pagetables": 0,
            "sockstat": {"page_size": 4096, "sockets_used": 20, "tcp_inuse": 0, "tcp_mem_pages": 3, "udp_inuse": sockets, "udp_mem_pages": 100 + udp_pages, "frag_inuse": 0,
                         "frag_memory_bytes": frag, "tcp6_inuse": 0, "udp6_inuse": 0}}


class Series:
    """A series directory in a temporary directory"""

    def __init__(self, test):
        self.tmp = tempfile.TemporaryDirectory()
        test.addCleanup(self.tmp.cleanup)
        self.dir = Path(self.tmp.name)
        self.rows = []
        (self.dir / "meta.env").write_text("host_model=Test1,1\nhost_cpu=Test CPU\nhost_cpus=4\nhost_memory_bytes=17179869184\ncontainer_runtime=test\n")

    def add(self, layout, number, attempt=1, tracking=360, kinematic=1800, exit_code=0, gate="ok", load1=0.5, load1_after=0.6, throttled=0, unlisted="",
            cache="yes", daemon=False, pss=1000, cpu_ticks=1000, nodes=2, speed=10.0, offset=0.0, log="", stack_threads=(1, 1), extra_node_threads=None,
            tracks=100, vol=500, invol=50, name=None, shmem=0, ready=1, params_check="ok", states=None, vm_load=(0.3, 0.2, 0.1), vm_gate="ok", position=None,
            steal=0, kernel=(0, 0, 0), udp_pages=0, sockets=0, frag=0, dead_at_tail=None, gone_file=None, ready_cpu=10, sock_baseline=(3, 100)):
        # the figures grow linearly over the 40 s of the window (start to tail); the player is gone at `end` and `tail`
        name = name or (f"{layout}-{number}" + ("-retry" if attempt > 1 else ""))
        run = self.dir / name
        (run / "node-logs").mkdir(parents=True)
        pids = ["# name pid role hosted-nodes"]
        names = [f"n{i}" for i in range(nodes)]
        for i, n in enumerate(names):
            pids.append(f"{n} {100 + i} node -")
        pids += ["recorder 50 recorder -", "sampler 51 sampler -"]
        if layout != "hypha":
            pids.append("launcher 40 launcher -")
        pids.append("player 60 player -")
        (run / "pids.txt").write_text("\n".join(pids) + "\n")

        def procs(t_frac, with_player, threads_at):
            """processes at a fraction of the window (0 at start, 1 at tail); cpu ticks and switches grow linearly"""
            p = {}
            for i, n in enumerate(names):
                th = threads_at(i, t_frac)
                p[n] = proc_entry("node", 100 + i, ticks=int(10 + cpu_ticks / nodes * t_frac), vol=int(5 + vol * 40 * t_frac / nodes), invol=int(1 + invol * 40 * t_frac / nodes),
                                  threads=th, pss=pss if i or pss is not None else None)
                if pss is None:
                    p[n]["pss_kb"] = None
            p["recorder"] = proc_entry("recorder", 50, ticks=int(5 + 20 * t_frac), threads=2)
            p["sampler"] = proc_entry("sampler", 51, ticks=int(2 + 5 * t_frac))
            if layout != "hypha":
                p["launcher"] = proc_entry("launcher", 40, ticks=int(3 + 4 * t_frac), threads=5)
            if with_player:
                p["player"] = proc_entry("player", 60, ticks=int(100 * min(t_frac, 0.9)), vol=int(200 * min(t_frac, 0.9)), threads=3)
            return p

        def threads_at(i, f):
            return stack_threads[0] if f < 0.5 else stack_threads[1]

        window = 40.0

        def snap(label, frac, with_player):
            return {"t": T0 + frac * window, "mono": 0, "label": label, "processes": procs(frac, with_player, threads_at),
                    "container": container(T0 + frac * window, int(1_000_000 + 20_000_000 * frac), shmem=shmem, throttled=throttled, ctxt=int(1_000_000 + 40_000 * 40 * frac),
                                           load=1.0 + frac, steal=int(500 + steal * frac), cpu_total=int(10_000 + 4000 * frac), kernel=kernel,
                                           udp_pages=int(udp_pages * (1 - abs(2 * frac - 1))), sockets=sockets, frag=int(frag * frac))}

        snaps = [snap("ready", -0.2, False), snap("start", 0.0, False), snap("end", 0.925, True), snap("tail", 1.0, True)]
        # the player is gone at `end` and at `tail`
        for s in snaps[2:]:
            s["processes"]["player"] = proc_entry("player", 60, alive=False)
        for dead in (dead_at_tail or []):
            snaps[3]["processes"][dead] = proc_entry("node", 100, alive=False)
        (run / "snapshots.jsonl").write_text("".join(json.dumps(s) + "\n" for s in snaps))
        samples = [snap(None, i / window, True) for i in range(0, 38)]
        for s in samples:
            s.pop("label")
        (run / "samples.jsonl").write_text("".join(json.dumps(s) + "\n" for s in samples))
        (run / "events.env").write_text("layout=%s\nt_play_start=%f\nt_play_end=%f\nplayer_rc=0\nwindow_s=37.0\nstatus=0\nready=%d\nready_timeout_s=20\ntime_to_ready_s=%.3f\n"
                                        "tail_s=3\nperf_available=0\nt_ready=%f\n" % (layout, T0, T0 + 37, ready, 8.5, T0 - 5.0)
                                        + ("daemon_at_end=1\n" if daemon else "") + (f"params_check={params_check}\n" if layout != "hypha" and params_check else "")
                                        )
        if layout != "hypha":
            (run / "verify_params.txt").write_text("FAIL /perception/x:\n       a: the node does not declare it\n" if params_check == "failed" else "ok   /x: 3 parameters\n")
        if sock_baseline is not None:
            (run / "sockstat_baseline.txt").write_text(f"sockets: used 4\nTCP: inuse 0 orphan 0 tw 0 alloc 0 mem {sock_baseline[0]}\nUDP: inuse 0 mem {sock_baseline[1]}\nRAW: inuse 0\nFRAG: inuse 0 memory 0\n")
        if gone_file:
            (run / "gone.txt").write_text("\n".join(gone_file) + "\n")
        (run / "exit_code").write_text(f"{exit_code}\n")
        (run / "host_load.txt").write_text(f"load1={load1}\nload5=4.5\nload15=6.5\nwaited_s=0\nlimit=3.0\ngate={gate}\ntime=2026-12-11T00:00:00Z\n"
                                           f"vm_load1={vm_load[0]}\nvm_load5={vm_load[1]}\nvm_load15={vm_load[2]}\nvm_limit=2.0\nvm_waited_s=0\nvm_gate={vm_gate}\nload1_after={load1_after}\n")
        (run / "drop_caches.txt").write_text(f"before:\nafter:\ncache_dropped={cache}\n")
        (run / "unlisted.txt").write_text(unlisted)
        (run / "node-logs" / ("launch.log" if layout != "hypha" else "n0.log")).write_text(log)
        (run / "node-logs" / "player.log").write_text("hypha play: '/tf_static' published 1 messages\nhypha play: '/sensing/imu/imu_data' published 10 messages\n")
        n_kin = kinematic
        kin = []
        for i in range(n_kin):
            stamp = 10**9 * 1000 + i * 20_000_000 + (3_000_000 if layout != "hypha" else 0)  # ROS 2 stamps are not on the same grid as Hypha's
            kin.append((stamp, speed * (stamp - 10**9 * 1000) / 1e9 + offset, 0.0))
        trk = [(10**9 * 1000 + i * 100_000_000, tracks + (i % 3)) for i in range(tracking)]
        if layout == "hypha":
            node_states = [(n, [("/in/a", 0), ("/in/b", 0)]) for n in names] if states is None else states
            write_mcap(run / "outputs.mcap", trk, kin, states=node_states)
        else:
            write_db3(run / "outputs", trk, kin)
        self.rows.append("\t".join([layout, str(number), str(attempt), str(position if position is not None else report.LAYOUTS.index(layout) + 1), name, str(exit_code),
                                    str(throttled), gate, vm_gate, cache, "yes", "-"]))
        (self.dir / "runs.tsv").write_text("layout\tround\tattempt\tposition\tdir\texit_code\tnr_throttled\tload_gate\tvm_gate\tcache_dropped\tvalid\twhy\n" + "\n".join(self.rows) + "\n")
        return run

    def analyse(self):
        return report.analyse(self.dir)

    def run(self, results, name):
        return next(r for l in results["layouts"].values() for r in l["runs"] if r["dir"] == name)


def reasons(results, name):
    return [r["code"] for item in results["invalid"] if item["dir"] == name for r in item["reasons"]]


# ---------------------------------------------------------------------------------------------------------------- the tests

class Lz4Tests(unittest.TestCase):
    def test_block_with_overlapping_match(self):
        # 3 literals "abc", a match of 9 bytes at offset 3 (overlapping), then the last literal "d"
        block = bytes([0x35]) + b"abc" + struct.pack("<H", 3) + bytes([0x10]) + b"d"
        out = bytearray()
        bags.lz4_block(block, out)
        self.assertEqual(bytes(out), b"abcabcabcabcd")

    def test_match_into_the_block_before(self):
        # linked blocks: the second block copies from the first
        out = bytearray(b"hello world ")
        block = bytes([0x00 | 2]) + struct.pack("<H", 12) + bytes([0x10]) + b"!"  # no literals, match length 2+4=6 at offset 12, then "!"
        bags.lz4_block(block, out)
        self.assertEqual(bytes(out), b"hello world hello !")

    def test_frame_with_a_stored_block_and_one_compressed(self):
        stored = b"xyz"
        compressed = bytes([0x30]) + b"abc"  # literals only
        frame = (b"\x04\x22\x4d\x18" + bytes([0x40, 0x70, 0x00]) + struct.pack("<I", 3 | 0x80000000) + stored
                 + struct.pack("<I", len(compressed)) + compressed + struct.pack("<I", 0))
        self.assertEqual(bags.lz4_frame(frame), b"xyzabc")

    def test_truncated_block_raises(self):
        with self.assertRaises(bags.BagError):
            bags.lz4_block(bytes([0xF0]), bytearray())


class BagTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.dir = Path(self.tmp.name)
        self.tracking = [(1_000_000_000 * 5 + i * 100_000_000, i) for i in range(4)]
        self.kinematic = [(1_000_000_000 * 5 + i * 20_000_000, 1.5 + i, -2.5 * i) for i in range(6)]

    def test_mcap_with_lz4_chunk(self):
        write_mcap(self.dir / "o.mcap", self.tracking, self.kinematic)
        self.assertEqual(bags.read_hypha_outputs(self.dir / "o.mcap"), {"tracking": self.tracking, "kinematic": self.kinematic, "states": {}})

    def test_mcap_with_top_level_messages(self):
        write_mcap(self.dir / "o.mcap", self.tracking, self.kinematic, compress=False)
        self.assertEqual(len(bags.read_hypha_outputs(self.dir / "o.mcap")["kinematic"]), 6)

    def test_rosbag2_cdr(self):
        write_db3(self.dir / "bag", self.tracking, self.kinematic)
        self.assertEqual(bags.read_ros2_outputs(self.dir / "bag"), {"tracking": self.tracking, "kinematic": self.kinematic})

    def test_not_an_mcap(self):
        (self.dir / "o.mcap").write_bytes(b"nope")
        with self.assertRaises(bags.BagError):
            bags.read_hypha_outputs(self.dir / "o.mcap")


class EkfTests(unittest.TestCase):
    def test_interpolation_at_the_other_stamps(self):
        ref = [(i * 20_000_000, i * 0.2, 0.0) for i in range(50)]            # 10 m/s, 50 Hz
        other = [(i * 20_000_000 + 7_000_000, i * 0.2 + 0.07 + 0.01, 0.0) for i in range(1, 40)]  # shifted by 7 ms (0.07 m at 10 m/s) and 1 cm
        d = report.ekf_difference(ref, other)
        self.assertEqual(d["compared"], 39)
        self.assertAlmostEqual(d["median_m"], 0.01, places=6)
        self.assertAlmostEqual(d["max_m"], 0.01, places=6)

    def test_outside_the_reference_or_in_a_gap_is_not_compared(self):
        ref = [(0, 0.0, 0.0), (10_000_000, 0.1, 0.0), (1_000_000_000, 10.0, 0.0)]
        other = [(5_000_000, 0.05, 0.0), (500_000_000, 5.0, 0.0), (2_000_000_000, 20.0, 0.0), (-1, 0.0, 0.0)]
        self.assertEqual(report.ekf_difference(ref, other)["compared"], 1)

    def test_empty_is_none(self):
        d = report.ekf_difference([(0, 0.0, 0.0)], [(5, 1.0, 1.0)])
        self.assertIsNone(d["median_m"])


class ReportTests(unittest.TestCase):
    def three(self, **kwargs):
        s = Series(self)
        for layout in report.LAYOUTS:
            s.add(layout, 1, **kwargs)
        return s

    def test_count_mismatch_invalid(self):
        s = Series(self)
        s.add("hypha", 1, tracking=365)
        s.add("composable", 1, tracking=340)
        s.add("multiprocess", 1, tracking=365)
        results = s.analyse()
        self.assertEqual(reasons(results, "composable-1"), ["count"])
        self.assertEqual(reasons(results, "hypha-1"), [])
        self.assertEqual(results["layouts"]["composable"]["n_used"], 0)
        self.assertTrue(any(i["dir"] == "composable-1" for i in results["invalid"]))

    def test_consistently_off_layout_invalidates_only_itself(self):
        s = Series(self)
        for n in (1, 2, 3):
            s.add("hypha", n)
            s.add("composable", n, tracking=324, kinematic=1620)  # 10 % low in every run
            s.add("multiprocess", n)
        results = s.analyse()
        self.assertEqual(sorted(i["dir"] for i in results["invalid"]), ["composable-1", "composable-2", "composable-3"])
        self.assertTrue(all(set(reasons(results, f"composable-{n}")) == {"count"} for n in (1, 2, 3)))
        self.assertEqual(results["layouts"]["hypha"]["n_used"], 3)
        self.assertEqual(results["layouts"]["multiprocess"]["n_used"], 3)

    def test_one_stray_run_is_the_only_one_invalid(self):
        s = Series(self)
        for n in (1, 2, 3):
            s.add("hypha", n)
            s.add("composable", n, tracking=360 if n != 2 else 340)
            s.add("multiprocess", n)
        results = s.analyse()
        self.assertEqual([i["dir"] for i in results["invalid"]], ["composable-2"])
        self.assertEqual(reasons(results, "composable-2"), ["count"])

    def test_counts_within_one_percent_are_valid(self):
        s = Series(self)
        s.add("hypha", 1, kinematic=1810)
        s.add("composable", 1, kinematic=1805)
        s.add("multiprocess", 1, kinematic=1815)
        self.assertEqual(s.analyse()["invalid"], [])

    def test_zero_kinematic_state_invalid(self):
        s = Series(self)
        s.add("hypha", 1, kinematic=0)
        s.add("composable", 1, kinematic=0)
        results = s.analyse()
        self.assertIn("empty_output", reasons(results, "hypha-1"))
        self.assertIn("empty_output", reasons(results, "composable-1"))
        self.assertNotIn("count", reasons(results, "hypha-1"))

    def test_zero_tracking_invalid_on_one_side_only(self):
        s = self.three()
        s.add("composable", 2, tracking=0)
        results = s.analyse()
        self.assertIn("empty_output", reasons(results, "composable-2"))
        self.assertEqual(reasons(results, "composable-1"), [])

    def test_null_pss_not_compared(self):
        s = Series(self)
        s.add("hypha", 1, pss=None)
        s.add("composable", 1)
        results = s.analyse()
        self.assertIn("pss_mean_mib", results["layouts"]["hypha"]["median"]["stack"])  # the key is there, and null
        self.assertIsNone(results["layouts"]["hypha"]["median"]["stack"]["pss_mean_mib"])
        text = report.render(results)
        row = next(line for line in text.splitlines() if line.startswith("| memory: PSS sum of the nodes, mean"))
        self.assertIn("n/a", row)
        self.assertNotIn("| 0.0 |", row)
        ratio_cells = row.split("|")
        self.assertEqual(ratio_cells[-3].strip(), "n/a")  # no ratio against a missing figure
        self.assertTrue(any("PSS not readable" in f for f in s.run(results, "hypha-1")["flags"]))

    def test_host_load_listed(self):
        s = Series(self)
        s.add("hypha", 1, load1=63.19, load1_after=57.98, gate="timeout")
        s.add("composable", 1, load1=0.42, load1_after=0.9)
        text = report.render(s.analyse())
        row = next(line for line in text.splitlines() if line.startswith("| hypha | hypha-1 |"))
        self.assertIn("63.19", row)
        self.assertIn("57.98", row)
        self.assertIn("FLAGGED", row)
        self.assertIn("0.42", next(line for line in text.splitlines() if line.startswith("| ros2-composable | composable-1 |")))

    def test_daemon_at_end_invalid(self):
        s = Series(self)
        s.add("composable", 1, daemon=True)
        self.assertEqual(reasons(s.analyse(), "composable-1"), ["daemon_at_end"])

    def test_other_validity_reasons(self):
        s = Series(self)
        s.add("hypha", 1, exit_code=3)
        s.add("hypha", 2, throttled=4)
        s.add("hypha", 3, unlisted="  901  1  1 100 5 sleep 1000\n")
        s.add("hypha", 4, cache="no")
        s.add("hypha", 5, log="[2026-12-11T00:00:00Z] [ERROR] [hypha/subscriber] hypha: subscriber of topic 'x' lost its transport\n")
        s.add("hypha", 6)
        r = s.analyse()
        self.assertEqual(reasons(r, "hypha-1"), ["exit_code"])
        self.assertEqual(reasons(r, "hypha-2"), ["throttled"])
        self.assertEqual(reasons(r, "hypha-3"), ["unlisted"])
        self.assertEqual(reasons(r, "hypha-4"), ["cache"])
        self.assertEqual(reasons(r, "hypha-5"), ["dropped_input"])
        self.assertEqual(reasons(r, "hypha-6"), [])

    def test_a_missing_file_makes_a_run_invalid_not_valid(self):
        s = Series(self)
        run = s.add("hypha", 1)
        (run / "unlisted.txt").unlink()
        (run / "drop_caches.txt").unlink()
        r = s.analyse()
        self.assertEqual(reasons(r, "hypha-1"), ["missing", "missing"])

    def test_flagged_runs_excluded_when_enough_clean(self):
        s = Series(self)
        for n in (1, 2, 3):
            s.add("hypha", n, cpu_ticks=1000)
        s.add("hypha", 4, cpu_ticks=5000, gate="timeout", load1=60.0)
        results = s.analyse()
        hypha = results["layouts"]["hypha"]
        self.assertEqual(hypha["n_used"], 3)
        self.assertNotIn("hypha-4", hypha["used"])
        self.assertAlmostEqual(hypha["median"]["stack"]["cpu_s"], 10.0)
        self.assertEqual(results["meta"]["runs_flagged"], 1)
        self.assertIn("**1 flagged as run on a loaded host**", report.render(results))
        self.assertEqual(s.run(results, "hypha-4")["status"], "flagged")  # shown, marked, not hidden

    def test_flagged_runs_kept_when_too_few_clean(self):
        s = Series(self)
        for n in (1, 2):
            s.add("hypha", n, cpu_ticks=1000)
        s.add("hypha", 3, cpu_ticks=5000, gate="timeout")
        hypha = s.analyse()["layouts"]["hypha"]
        self.assertEqual(hypha["n_used"], 3)
        self.assertIn("flagged", hypha["basis"])
        self.assertAlmostEqual(hypha["median"]["stack"]["cpu_s"], 10.0)  # median of 10, 10, 50

    def test_window_is_start_to_tail_and_stack_is_nodes_only(self):
        s = Series(self)
        s.add("composable", 1, cpu_ticks=2000, nodes=2, vol=500, invol=50)
        m = s.analyse()["layouts"]["composable"]["runs"][0]["metrics"]
        self.assertAlmostEqual(m["stack"]["cpu_s"], 20.0)           # 2000 ticks of 100 Hz, nodes only (launcher 4 s, recorder 20 ticks apart)
        self.assertAlmostEqual(m["stack"]["cpu_mean_pct"], 50.0)    # over the 40 s of start to tail
        self.assertAlmostEqual(m["launcher"]["cpu_s"], 0.04)
        self.assertAlmostEqual(m["recorder"]["cpu_s"], 0.2)
        self.assertAlmostEqual(m["everything"]["cpu_s"], 20.0 + 0.04 + 0.2 + 0.9 * 1.0)  # + the player, which counts from 0
        self.assertAlmostEqual(m["stack"]["vol_per_s"], 500.0, delta=2)
        self.assertEqual(m["stack"]["threads_tail"], 2)
        self.assertNotIn("sampler", m)

    def test_player_counts_from_zero_at_its_last_live_sample(self):
        s = Series(self)
        s.add("hypha", 1)
        m = s.analyse()["layouts"]["hypha"]["runs"][0]["metrics"]
        # the player is not in the start snapshot and is gone at end and tail: its last sample is at 37/40 of the window with 0.9 * 100 ticks
        self.assertAlmostEqual(m["player"]["cpu_s"], 0.9, delta=0.02)

    def test_thread_count_drop_is_flagged(self):
        s = Series(self)
        s.add("composable", 1, stack_threads=(13, 11))
        run = s.analyse()["layouts"]["composable"]["runs"][0]
        self.assertTrue(any("threads of n0 (node) fell from 13 to 11" in f for f in run["flags"]))
        self.assertEqual(run["reasons"], [])  # a flag, not invalid

    def test_peak_cpu_is_the_largest_one_second_rate(self):
        s = Series(self)
        s.add("hypha", 1, cpu_ticks=1000)
        m = s.analyse()["layouts"]["hypha"]["runs"][0]["metrics"]["stack"]
        self.assertAlmostEqual(m["cpu_peak_pct"], 25.0, delta=1.0)  # 10 s of CPU in 40 s, evenly: 25 % of one CPU

    def test_container_figures(self):
        s = Series(self)
        s.add("hypha", 1, shmem=30 * 2**20)
        c = s.analyse()["layouts"]["hypha"]["runs"][0]["metrics"]["container"]
        self.assertAlmostEqual(c["anon_shmem_tail_mib"], 130.0)
        self.assertAlmostEqual(c["cpu_s"], 20.0)
        self.assertEqual(c["nr_throttled"], 0)
        self.assertAlmostEqual(c["ctxt_per_s"], 40_000.0)

    def test_ratios_and_hypha_worse(self):
        s = Series(self)
        s.add("hypha", 1, cpu_ticks=2000)
        s.add("composable", 1, cpu_ticks=1000)
        s.add("multiprocess", 1, cpu_ticks=4000)
        results = s.analyse()
        text = report.render(results)
        composable = text.split("## Headline: hypha against ros2-composable")[1].split("## Headline: hypha against ros2-multiprocess")[0]
        multiprocess = text.split("## Headline: hypha against ros2-multiprocess")[1].split("## Figures per layout")[0]
        row = next(line for line in composable.splitlines() if line.startswith("| CPU seconds of the stack"))
        self.assertIn("| 0.50 |", row)
        self.assertIn("**Hypha is higher**", row)
        self.assertIn("Hypha is higher than ros2-composable on: CPU seconds of the stack", composable)
        row = next(line for line in multiprocess.splitlines() if line.startswith("| CPU seconds of the stack"))
        self.assertIn("| 2.00 |", row)
        self.assertIn("ROS 2 is higher", row)

    def test_ekf_difference_against_hypha(self):
        s = Series(self)
        s.add("hypha", 1)
        s.add("composable", 1, offset=0.05)
        s.add("multiprocess", 1, offset=0.0)
        eq = s.analyse()["equal_work"]
        self.assertEqual(eq["reference_run"], "hypha-1")
        self.assertAlmostEqual(eq["ekf_vs_hypha"]["composable"]["median_m"], 0.05, places=4)
        self.assertAlmostEqual(eq["ekf_vs_hypha"]["multiprocess"]["max_m"], 0.0, places=4)
        self.assertGreater(eq["ekf_vs_hypha"]["composable"]["compared"], 1000)

    def test_tracks_per_frame_and_counts(self):
        s = Series(self)
        s.add("hypha", 1, tracks=100)
        s.add("composable", 1, tracks=90)
        eq = s.analyse()["equal_work"]
        self.assertEqual(eq["tracks_per_frame_median"]["hypha"], 101)
        self.assertEqual(eq["tracks_per_frame_median"]["composable"], 91)
        self.assertEqual(eq["counts"]["hypha"]["tracking"]["median"], 360)

    def test_results_json_keys_and_render(self):
        s = self.three()
        results = s.analyse()
        self.assertEqual(set(results), {"layouts", "equal_work", "invalid", "meta"})
        for layout in report.LAYOUTS:
            self.assertTrue({"runs", "median", "min", "max"} <= set(results["layouts"][layout]))
        json.dumps(results)  # serialisable
        self.assertEqual(len(results["layouts"]["hypha"]["runs"]), 1)
        self.assertIn("metrics", results["layouts"]["hypha"]["runs"][0])
        text = report.render(results)
        for heading in ("## Headline: hypha against ros2-composable", "## Headline: hypha against ros2-multiprocess", "## Equal work", "## Invalid runs",
                        "## Setup and caveats", "## Figures per node"):
            self.assertIn(heading, text)

    def test_main_writes_results_json(self):
        s = self.three()
        import io
        import contextlib
        buffer = io.StringIO()
        with contextlib.redirect_stdout(buffer):
            self.assertEqual(report.main([str(s.dir), "--no-params-table"]), 0)
        results = json.loads((s.dir / "results.json").read_text())
        self.assertIn("layouts", results)
        self.assertIn("# Autoware stack on Hypha and on ROS 2", buffer.getvalue())

    def test_old_format_dir_without_runs_tsv(self):
        s = self.three()
        (s.dir / "runs.tsv").unlink()
        results = s.analyse()
        self.assertEqual({r["dir"] for l in results["layouts"].values() for r in l["runs"]}, {"hypha-1", "composable-1", "multiprocess-1"})

    def test_player_table_has_pss_rss_and_threads(self):
        text = report.render(self.three().analyse())
        section = text.split("### Player only")[1].split("### Recorder")[0]
        for row in ("PSS sum, mean", "PSS sum, peak", "RSS sum, mean", "threads at tail"):
            self.assertIn(row, section)

    def test_node_missing_from_the_start_snapshot_is_invalid_not_counted_from_zero(self):
        s = Series(self)
        run = s.add("composable", 1)
        snaps = [json.loads(line) for line in (run / "snapshots.jsonl").read_text().splitlines()]
        for snap in snaps:
            if snap["label"] == "start":
                del snap["processes"]["n1"]  # a node that started (or was respawned) after the start snapshot
        (run / "snapshots.jsonl").write_text("".join(json.dumps(x) + "\n" for x in snaps))
        results = s.analyse()
        self.assertEqual(reasons(results, "composable-1"), ["missing"])
        self.assertIn("n1", results["invalid"][0]["reasons"][0]["text"])
        self.assertIsNone(s.run(results, "composable-1")["metrics"]["stack"]["cpu_s"])  # n/a, not the start-up added from 0

    def test_recorder_missing_from_the_start_snapshot_is_a_flag_the_player_is_not(self):
        s = Series(self)
        run = s.add("hypha", 1)
        snaps = [json.loads(line) for line in (run / "snapshots.jsonl").read_text().splitlines()]
        for snap in snaps:
            if snap["label"] == "start":
                del snap["processes"]["recorder"]
        (run / "snapshots.jsonl").write_text("".join(json.dumps(x) + "\n" for x in snaps))
        r = s.run(s.analyse(), "hypha-1")
        self.assertEqual(r["reasons"], [])
        self.assertTrue(any("recorder recorder is not in the start snapshot" in f for f in r["flags"]))
        self.assertIsNone(r["metrics"]["recorder"]["cpu_s"])
        self.assertIsNotNone(r["metrics"]["player"]["cpu_s"])  # the player is the one process that counts from 0

    def test_everything_sums_the_processes_alive_at_each_point(self):
        s = Series(self)
        s.add("hypha", 1)
        m = s.analyse()["layouts"]["hypha"]["runs"][0]["metrics"]
        # nodes n0, n1 and the recorder are alive at every point (3000 kB of PSS), the player only in the samples (4000 kB)
        self.assertAlmostEqual(m["everything"]["pss_peak_mib"], 4000 / 1024)
        self.assertLess(m["everything"]["pss_mean_mib"], 4000 / 1024)
        self.assertGreater(m["everything"]["pss_mean_mib"], 3000 / 1024)

    def test_ros2_log_words_are_a_flag_not_a_verdict(self):
        s = Series(self)
        s.add("composable", 1, log="[WARN] [1.0] [x]: Message Filter dropping message: frame 'a' at time 1.0\n")
        r = s.run(s.analyse(), "composable-1")
        self.assertEqual(r["reasons"], [])
        self.assertTrue(any("not a verdict" in f for f in r["flags"]))

    def test_run_to_run_note_only_with_two_runs(self):
        s = Series(self)
        s.add("hypha", 1)
        s.add("composable", 1)
        self.assertNotIn("The run-to-run rows are the noise floor", report.render(s.analyse()))
        s.add("hypha", 2)
        self.assertIn("The run-to-run rows are the noise floor", report.render(s.analyse()))

    def test_noise_control_warns_when_the_localization_nodes_differ(self):
        s = Series(self)
        s.add("hypha", 1)
        s.add("composable", 1, cpu_ticks=2000)
        s.add("multiprocess", 1, cpu_ticks=1000)
        results = s.analyse()
        noise = results["meta"]["noise_control"]
        self.assertTrue(noise["warning"])
        self.assertAlmostEqual(noise["difference_pct"], 100.0)
        text = report.render(results)
        # here the two layouts differ by the shared nodes alone, so the stack difference is as large as the shared nodes' one: not "exceeds"
        self.assertNotIn("exceeds the layout difference", text)
        self.assertIn("is as large as it", text)
        self.assertIn("composable-1 | ", text)  # the per-process table has the run

    def test_noise_control_quiet_when_equal(self):
        s = Series(self)
        s.add("hypha", 1)
        s.add("composable", 1, cpu_ticks=1000)
        s.add("multiprocess", 1, cpu_ticks=1100)
        results = s.analyse()
        self.assertFalse(results["meta"]["noise_control"]["warning"])
        self.assertNotIn("WARNING", report.render(results))

    def test_marker_when_the_bases_differ(self):
        s = Series(self)
        for n in (1, 2, 3):
            s.add("hypha", n)
        s.add("composable", 1, gate="timeout")
        text = report.render(s.analyse())
        self.assertIn("**The two columns are not on the same basis:**", text)
        self.assertIn("Medians over: hypha 3 run(s), none flagged; ros2-composable 1 run(s), 1 of them flagged (host loaded).", text)

    def test_text_that_depends_on_the_data(self):
        self.assertIn("327 MB mcap", report.bag_sizes_text({"bag_hypha_bytes": "326890806", "bag_ros2_xyzirc_bytes": "491712512"}))
        self.assertIn("492 MB db3", report.bag_sizes_text({"bag_hypha_bytes": "326890806", "bag_ros2_xyzirc_bytes": "491712512"}))
        self.assertNotIn("MB", report.bag_sizes_text({}))
        s = Series(self)
        s.add("hypha", 1, nodes=3, log="[2026-12-11T00:00:00Z] [WARN] [hypha/transport] hypha_shm: topic '/a/b': a full publisher pool takes 1300036400 bytes of the 2147483648 bytes of /dev/shm (650 samples)\n")
        s.add("composable", 1)
        text = report.render(s.analyse())
        self.assertIn("the publisher pool of `/a/b` reserves 1.3 GB of the 2 GiB", text)
        self.assertIn("the 3 nodes of", text)
        self.assertIn("one thread each", text)
        s2 = Series(self)
        s2.add("hypha", 1, stack_threads=(2, 2))
        self.assertIn("more than one thread", report.render(s2.analyse()))
        self.assertNotIn("reserves", report.render(s2.analyse()))

    def test_beyond_sections(self):
        table = "## ekf\n\nbody\n\nROS 2 does beyond the port:\n\n- a\n- b\n\n## gnss\n\nROS 2 does beyond the port:\n\n- c\n"
        self.assertEqual(report.beyond_sections(table), [("ekf", ["a", "b"]), ("gnss", ["c"])])

    def test_drop_checks_say_what_is_not_derivable(self):
        text = report.render(self.three().analyse())
        self.assertIn("not derivable", text)


def edit_snapshots(run, change):
    snaps = [json.loads(line) for line in (run / "snapshots.jsonl").read_text().splitlines()]
    for snap in snaps:
        change(snap)
    (run / "snapshots.jsonl").write_text("".join(json.dumps(x) + "\n" for x in snaps))


class FinalFixTests(unittest.TestCase):
    """The findings of the whole-branch review: readiness, parameters, nodes gone at the tail, steal, sockets, start-up, toolchains, the noise wording"""

    def test_not_ready_run_is_invalid(self):
        s = Series(self)
        s.add("hypha", 1, ready=0)
        s.add("composable", 1)
        results = s.analyse()
        self.assertEqual(reasons(results, "hypha-1"), ["not_ready"])
        self.assertEqual(reasons(results, "composable-1"), [])
        self.assertIn("20 s after the launch", results["invalid"][0]["reasons"][0]["text"])

    def test_events_without_ready_is_a_missing_file_not_a_ready_run(self):
        s = Series(self)
        run = s.add("hypha", 1)
        text = (run / "events.env").read_text().replace("ready=1\n", "")
        (run / "events.env").write_text(text)
        self.assertEqual(reasons(s.analyse(), "hypha-1"), ["missing"])

    def test_params_check_failed_is_invalid_on_ros2_and_names_the_failure(self):
        s = Series(self)
        s.add("multiprocess", 1, params_check="failed")
        s.add("composable", 1)
        s.add("hypha", 1)
        results = s.analyse()
        self.assertEqual(reasons(results, "multiprocess-1"), ["params"])
        self.assertIn("the node does not declare it", results["invalid"][0]["reasons"][0]["text"])
        self.assertEqual(reasons(results, "composable-1"), [])
        self.assertEqual(reasons(results, "hypha-1"), [])  # Hypha has no such step and none is asked of it

    def test_params_check_absent_on_ros2_is_missing(self):
        s = Series(self)
        s.add("composable", 1, params_check=None)
        self.assertEqual(reasons(s.analyse(), "composable-1"), ["missing"])

    def test_a_node_gone_at_the_tail_is_invalid(self):
        s = Series(self)
        s.add("multiprocess", 1, dead_at_tail=["n1"])
        results = s.analyse()
        self.assertEqual(reasons(results, "multiprocess-1"), ["gone"])
        self.assertIn("n1", results["invalid"][0]["reasons"][0]["text"])

    def test_gone_file_of_the_runner_is_invalid_too(self):
        s = Series(self)
        s.add("hypha", 1, gone_file=["n0"])
        self.assertEqual(reasons(s.analyse(), "hypha-1"), ["gone"])

    def test_launcher_missing_from_the_start_snapshot_is_invalid(self):
        s = Series(self)
        run = s.add("composable", 1)
        edit_snapshots(run, lambda snap: snap["processes"].pop("launcher") if snap["label"] == "start" else None)
        results = s.analyse()
        self.assertEqual(reasons(results, "composable-1"), ["missing"])
        self.assertIn("launcher launcher", results["invalid"][0]["reasons"][0]["text"])

    def test_a_missing_stack_node_makes_the_point_n_a_not_a_smaller_sum(self):
        # PSS of two nodes, 1000 kB each: a point at which one of them is gone is n/a, it is not 1000 kB
        s = Series(self)
        run = s.add("hypha", 1, nodes=2, pss=1000)
        data = report.read_jsonl(run / "snapshots.jsonl") + report.read_jsonl(run / "samples.jsonl")
        by = {x.get("label"): x for x in data if x.get("label")}
        points = report.window_points(report.read_jsonl(run / "snapshots.jsonl"), report.read_jsonl(run / "samples.jsonl"))[0]
        start = by["start"]
        victim = points[len(points) // 2]
        victim["processes"]["n1"] = {"pid": 101, "alive": False, "role": "node"}
        m = report.scope_metrics(["n0", "n1"], points, start, 40.0)
        self.assertAlmostEqual(m["pss_mean_mib"], 2000 / 1024)  # the other points are all 2 x 1000 kB, the point of the gap is left out
        self.assertAlmostEqual(m["pss_peak_mib"], 2000 / 1024)
        # the player may be absent from a point (gone at end and tail): that stays a sum of the processes there
        m = report.scope_metrics(["n0", "n1", "player"], points, start, 40.0, late_ok=("player",))
        self.assertIsNotNone(m["pss_mean_mib"])
        # and with no allowance a gone process is n/a everywhere it is gone
        self.assertIsNone(report.scope_metrics(["n0", "player"], [p for p in points if p["processes"].get("player", {}).get("alive") is False], start, 40.0)["pss_mean_mib"])

    def test_steal_is_a_delta_in_seconds_and_a_zero_reading_is_said(self):
        s = Series(self)
        s.add("hypha", 1, steal=0)
        results = s.analyse()
        c = results["layouts"]["hypha"]["runs"][0]["metrics"]["container"]
        self.assertEqual(c["steal_s"], 0.0)
        self.assertEqual(c["steal_pct_of_vm_cpu"], 0.0)
        self.assertEqual(results["meta"]["steal"], {"runs_read": 1, "max_s": 0.0, "max_run": "hypha-1"})
        text = report.render(results)
        self.assertIn("is 0 in all 1 run(s) read", text)
        self.assertIn("host contention is not visible through it", text)

    def test_nonzero_steal_is_reported_with_its_run(self):
        s = Series(self)
        s.add("hypha", 1, steal=0)
        s.add("composable", 1, steal=200)  # 2.0 s over the window of 40 s, of 4000 ticks of VM time
        results = s.analyse()
        c = results["layouts"]["composable"]["runs"][0]["metrics"]["container"]
        self.assertAlmostEqual(c["steal_s"], 2.0)
        self.assertAlmostEqual(c["steal_pct_of_vm_cpu"], 5.0)
        self.assertIn("largest 2.00 s (composable-1)", report.render(results))

    def test_steal_not_readable_is_n_a_not_0(self):
        s = Series(self)
        run = s.add("hypha", 1)
        for name in ("snapshots.jsonl", "samples.jsonl"):
            rows = report.read_jsonl(run / name)
            for row in rows:
                row["container"]["cpu_steal_ticks"] = None
                row["container"]["cpu_total_ticks"] = None
            (run / name).write_text("".join(json.dumps(x) + "\n" for x in rows))
        results = s.analyse()
        self.assertIsNone(results["layouts"]["hypha"]["runs"][0]["metrics"]["container"]["steal_s"])
        self.assertEqual(results["meta"]["steal"]["runs_read"], 0)
        self.assertIn("not readable in any run", report.render(results))

    def test_socket_memory_is_the_peak_and_mean_above_the_baseline_of_before_the_container(self):
        s = Series(self)
        # the fake counter is 3 + 100 pages (+ udp_pages in a triangle that peaks in the middle of the window); the baseline file says 3 + 100
        s.add("composable", 1, udp_pages=256, sockets=25, frag=8 * 2**20)
        c = s.analyse()["layouts"]["composable"]["runs"][0]["metrics"]["container"]
        self.assertAlmostEqual(c["sock_mem_baseline_mib"], 103 * 4096 / 2**20)
        self.assertAlmostEqual(c["sock_mem_peak_mib"], 1.0)    # 256 pages of 4096 B at the middle
        self.assertGreater(c["sock_mem_mean_mib"], 0.4)        # the triangle's mean is about half the peak
        self.assertLess(c["sock_mem_mean_mib"], 0.6)
        self.assertEqual(c["udp_sockets_tail"], 25)            # udp6 reads 0 in the fake: a zero reading adds 0
        self.assertAlmostEqual(c["frag_memory_peak_mib"], 8.0)

    def test_a_baseline_above_the_counter_gives_negative_figures_nothing_is_clamped(self):
        s = Series(self)
        s.add("composable", 1, sock_baseline=(3, 612))  # 512 pages above the fake counter of 103
        c = s.analyse()["layouts"]["composable"]["runs"][0]["metrics"]["container"]
        self.assertAlmostEqual(c["sock_mem_peak_mib"], -(612 + 3 - 103) * 4096 / 2**20)
        self.assertLess(c["sock_mem_mean_mib"], 0)

    def test_no_baseline_file_makes_the_socket_figures_n_a_and_a_flag(self):
        s = Series(self)
        s.add("composable", 1, sock_baseline=None)
        r = s.run(s.analyse(), "composable-1")
        self.assertEqual(r["reasons"], [])
        self.assertIsNone(r["metrics"]["container"]["sock_mem_peak_mib"])
        self.assertIsNone(r["metrics"]["container"]["sock_mem_baseline_mib"])
        self.assertTrue(any("no sockstat baseline" in f for f in r["flags"]))

    def test_baseline_parser(self):
        self.assertEqual(report.parse_sockstat_baseline("TCP: inuse 1 orphan 0 tw 0 alloc 2 mem 5\nUDP: inuse 3 mem 7\n"), 12)
        self.assertIsNone(report.parse_sockstat_baseline("TCP: inuse 1 mem 5\n"))  # no UDP line
        self.assertIsNone(report.parse_sockstat_baseline(""))
        self.assertIsNone(report.parse_sockstat_baseline(None))

    def test_socket_memory_without_sockstat_is_n_a(self):
        s = Series(self)
        run = s.add("composable", 1)
        for name in ("snapshots.jsonl", "samples.jsonl"):
            rows = report.read_jsonl(run / name)
            for row in rows:
                row["container"]["sockstat"] = None
            (run / name).write_text("".join(json.dumps(x) + "\n" for x in rows))
        results = s.analyse()
        c = results["layouts"]["composable"]["runs"][0]["metrics"]["container"]
        self.assertIsNone(c["sock_mem_peak_mib"])
        self.assertIsNone(c["udp_sockets_tail"])
        self.assertIn("`/proc/net/sockstat` was not readable in any run", report.render(results))

    def test_the_socket_text_says_once_that_it_is_vm_wide_and_that_1_hz_can_miss_peaks(self):
        s = Series(self)
        s.add("composable", 1)
        text = report.render(s.analyse())
        self.assertEqual(text.count("can miss a short peak"), 1)
        self.assertEqual(text.count("the whole VM is in them"), 1)
        self.assertIn("just before the run's container starts", text)

    def test_the_kernel_memory_text_follows_the_data(self):
        s = Series(self)
        s.add("hypha", 1)
        s.add("composable", 1, udp_pages=100)
        text = report.render(s.analyse())
        self.assertIn("this VM charges no kernel memory to the cgroup", text)
        self.assertIn("ROS 2 would look cheaper than it is", text)
        s2 = Series(self)
        s2.add("composable", 1, kernel=(2 * 2**20, 0, 3 * 2**20))
        text2 = report.render(s2.analyse())
        self.assertNotIn("this VM charges no kernel memory", text2)
        self.assertIn("the cgroup is charged for kernel memory here", text2)

    def test_memory_headline_is_the_pss_sum_and_the_container_is_context(self):
        s = Series(self)
        s.add("hypha", 1)
        s.add("composable", 1)
        text = report.render(s.analyse())
        headline = text.split("## Headline: hypha against ros2-composable")[1].split("## Headline")[0]
        self.assertIn("memory: PSS sum of the nodes, mean over the window", headline)
        self.assertIn("context: memory of the container (incl. launcher and recorder): anon + shmem at tail", headline)
        self.assertNotIn("load average", headline)  # the VM's load is context in the container table, not a headline figure
        self.assertIn("load average, 1 min, mean over the window (VM-wide", text)

    def test_startup_section(self):
        s = Series(self)
        s.add("hypha", 1)
        s.add("composable", 1)
        results = s.analyse()
        st = results["layouts"]["hypha"]["runs"][0]["metrics"]["startup"]
        self.assertAlmostEqual(st["time_to_ready_s"], 8.5)
        self.assertAlmostEqual(st["ready_to_play_s"], 5.0)  # t_play_start - t_ready of events.env
        self.assertAlmostEqual(st["cpu_at_ready_s"], 2 * int(10 + 1000 / 2 * -0.2) / 100)  # two nodes at the `ready` snapshot (frac -0.2)
        self.assertAlmostEqual(st["pss_at_ready_mib"], 2000 / 1024)
        self.assertAlmostEqual(st["memory_peak_at_ready_mib"], 300.0)
        self.assertIsNone(report.get(results["layouts"]["hypha"]["runs"][0]["metrics"], "startup.launcher_cpu_at_ready_s"))  # no launcher on Hypha: n/a
        text = report.render(results)
        self.assertIn("## Startup (before the window)", text)
        self.assertIn("time to ready", text)
        self.assertIn("| PSS sum of the nodes at ready, MiB | 2.0 |", text)

    def test_startup_without_a_ready_snapshot_is_n_a(self):
        s = Series(self)
        run = s.add("hypha", 1)
        rows = [r for r in report.read_jsonl(run / "snapshots.jsonl") if r["label"] != "ready"]
        (run / "snapshots.jsonl").write_text("".join(json.dumps(x) + "\n" for x in rows))
        st = s.analyse()["layouts"]["hypha"]["runs"][0]["metrics"]["startup"]
        self.assertIsNone(st["cpu_at_ready_s"])
        self.assertIsNone(st["pss_at_ready_mib"])
        self.assertIsNone(st["memory_peak_at_ready_mib"])

    def test_dropped_counters_of_the_state_make_a_hypha_run_invalid(self):
        s = Series(self)
        s.add("hypha", 1, states=[("n0", [("/applanix/lvx_client/gnss/fix", 17), ("/b", 0)]), ("n1", [("/x", 0)])])
        results = s.analyse()
        self.assertEqual(reasons(results, "hypha-1"), ["dropped_input"])
        self.assertIn("n0 reports 17 dropped", results["invalid"][0]["reasons"][0]["text"])
        self.assertEqual(s.run(results, "hypha-1")["state_dropped"], [{"node": "n0", "topic": "/applanix/lvx_client/gnss/fix", "dropped": 17}])

    def test_a_node_without_a_state_in_the_recording_is_a_flag_not_a_drop(self):
        s = Series(self)
        s.add("hypha", 1, states=[("n0", [("/a", 0)])])  # n1 published none
        r = s.run(s.analyse(), "hypha-1")
        self.assertEqual(r["reasons"], [])
        self.assertEqual(r["state_silent"], ["n1"])
        self.assertTrue(any("their dropped counters are unread" in f for f in r["flags"]))

    def test_a_recording_with_no_state_at_all_is_missing_not_clean(self):
        s = Series(self)
        s.add("hypha", 1, states=[])
        self.assertEqual(reasons(s.analyse(), "hypha-1"), ["missing"])

    def test_ros2_runs_have_no_state_check(self):
        s = Series(self)
        s.add("composable", 1)
        r = s.run(s.analyse(), "composable-1")
        self.assertEqual(r["reasons"], [])
        self.assertIsNone(r["state_dropped"])

    def test_node_state_decoder(self):
        state = bags.decode_ros1_node_state(ros1_node_state("gnss_poser", [("/a", 3), ("/b", 0)], log_dropped=2))
        self.assertEqual(state["node"], "gnss_poser")
        self.assertEqual([(i["topic"], i["dropped"]) for i in state["inputs"]], [("/a", 3), ("/b", 0)])
        self.assertEqual(state["log_lines_dropped"], 2)
        with self.assertRaises((IndexError, struct.error)):  # what read_hypha_outputs takes for a message that does not decode
            bags.decode_ros1_node_state(ros1_node_state("n", [("/a", 1)])[:20])

    def test_the_states_of_a_recording_older_than_hypha_0_6_are_read_too(self):
        for cycles in (True, False):
            with self.subTest(cycles=cycles), tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / "outputs.mcap"
                write_mcap(path, [(1, 2)], [(1, 0.0, 0.0)], states=[("ekf", [("/a", 3)])], cycles=cycles)
                (state,) = bags.read_hypha_outputs(path)["states"].values()
                self.assertEqual((state["node"], state["inputs"][0]["topic"], state["inputs"][0]["dropped"]), ("ekf", "/a", 3))

    def test_vm_gate_timeout_flags_the_run_and_the_table_shows_the_vm_load(self):
        s = Series(self)
        s.add("hypha", 1, vm_load=(2.5, 1.5, 0.75), vm_gate="timeout")
        s.add("composable", 1)
        results = s.analyse()
        self.assertTrue(s.run(results, "hypha-1")["flagged"])
        self.assertFalse(s.run(results, "composable-1")["flagged"])
        row = next(line for line in report.render(results).splitlines() if line.startswith("| hypha | hypha-1 |"))
        self.assertIn("2.50 / 1.50 / 0.75", row)
        self.assertIn("4.50 / 6.50", row)  # the host's 5 and 15 minute load before the run
        self.assertIn("timeout", row)

    PERMUTATIONS = [("hypha", "composable", "multiprocess"), ("hypha", "multiprocess", "composable"), ("composable", "hypha", "multiprocess"),
                    ("composable", "multiprocess", "hypha"), ("multiprocess", "hypha", "composable"), ("multiprocess", "composable", "hypha")]

    def series_of_rounds(self, orders):
        s = Series(self)
        for n, order in enumerate(orders, 1):
            for position, layout in enumerate(order, 1):
                s.add(layout, n, position=position)
        return s

    def test_six_rounds_are_balanced_and_the_text_says_exactly_that(self):
        s = self.series_of_rounds(self.PERMUTATIONS)
        results = s.analyse()
        self.assertEqual([r["position"] for r in results["layouts"]["hypha"]["runs"]], [1, 1, 2, 3, 2, 3])
        text = report.render(results)
        self.assertIn("round 1: hypha, ros2-composable, ros2-multiprocess; round 2: hypha, ros2-multiprocess, ros2-composable;", text)
        self.assertIn("so every layout stood in every position 2 time(s) and, within a round, followed each of the two others 2 time(s)", text)
        self.assertIn("which the design does not balance", text)
        self.assertNotIn("does not: a layout's figures may carry", text)

    def test_a_series_that_is_not_six_complete_rounds_says_it_is_not_balanced(self):
        text = report.render(self.series_of_rounds(self.PERMUTATIONS[:3]).analyse())
        self.assertIn("balances positions and predecessors only over a multiple of 6 complete rounds, so here it does not", text)
        self.assertNotIn("every layout stood in every position", text)

    def test_every_run_names_its_predecessor_and_a_retry_names_the_failed_attempt(self):
        s = Series(self)
        s.add("hypha", 1, position=1)
        s.add("composable", 1, position=2, exit_code=3)
        s.add("composable", 1, attempt=2, position=2)
        s.add("multiprocess", 1, position=3)
        results = s.analyse()
        self.assertEqual([results["layouts"][l]["runs"][-1]["predecessor"][1] for l in ("composable", "multiprocess")], ["composable-1", "composable-1-retry"])
        self.assertIsNone(s.run(results, "hypha-1")["predecessor"])
        text = report.render(results)
        row = next(line for line in text.splitlines() if line.startswith("| ros2-composable | composable-1-retry |"))
        self.assertIn("| composable-1 |", row)
        self.assertIn("| none |", next(line for line in text.splitlines() if line.startswith("| hypha | hypha-1 |")))
        self.assertIn("retry of the same run 1x", text)

    def test_the_flagged_paragraph_covers_the_vm_gate(self):
        s = Series(self)
        s.add("hypha", 1, vm_gate="unknown")
        text = report.render(s.analyse())
        self.assertIn("`vm_gate=timeout`, or `unknown`", text)

    def test_toolchain_lines_name_a_difference_and_a_sameness(self):
        env = {"toolchain_hypha_gcc": "gcc (Ubuntu 15.2.0-16ubuntu1) 15.2.0", "toolchain_hypha_libc6": "2.43", "toolchain_hypha_libpcl-dev": "1.15.1",
               "toolchain_ros2_gcc": "gcc 11.4.0", "toolchain_ros2_libc6": "2.35", "toolchain_ros2_libpcl-dev": "1.12.1", "toolchain_ros2_ros-humble-rclcpp": "16.0.23"}
        text = "\n".join(report.toolchain_lines(env))
        self.assertIn("gcc (Ubuntu 15.2.0-16ubuntu1) 15.2.0; libc6 2.43", text)
        self.assertIn("ros-humble-rclcpp 16.0.23", text)
        self.assertIn("not built with the same compiler and libraries** (gcc, libc6, libpcl-dev)", text)
        self.assertIn("cuts both ways", text)
        same = {k: "x" for k in env}
        self.assertIn("are the same on both sides", "\n".join(report.toolchain_lines(same)))
        self.assertIn("not recorded for this series", "\n".join(report.toolchain_lines({})))

    def test_noise_wording_depends_on_the_stack_difference(self):
        noisy = {"nodes": ["a"], "composable_cpu_s": 20.0, "multiprocess_cpu_s": 10.0, "difference_pct": 100.0, "threshold_pct": 25, "warning": True, "stack_difference_pct": 80.0}
        text = "\n".join(report.noise_lines(noisy))
        self.assertIn("the noise exceeds the layout difference", text)
        self.assertIn("may be noise or an effect of the layout itself on those nodes (thread contention", text)
        quiet_stack = dict(noisy, stack_difference_pct=300.0)
        text = "\n".join(report.noise_lines(quiet_stack))
        self.assertNotIn("exceeds the layout difference", text)
        self.assertIn("comparable", text)
        self.assertIn("(300 %)", text)
        self.assertIn("thread contention", text)
        self.assertNotIn("WARNING", text)

    def test_text_comes_from_the_data_not_from_constants(self):
        s = Series(self)
        s.add("hypha", 1)
        s.add("composable", 1)
        results = s.analyse()
        text = report.render(results)
        self.assertNotIn("readiness probe", text)
        self.assertIn("snapshot 3 s after it exits", text)
        self.assertIn("whole container VM (test)", text)  # the runtime is the one of meta.env
        for run in (r for l in results["layouts"].values() for r in l["runs"]):
            run["events"]["tail_s"] = "7"
        self.assertIn("snapshot 7 s after it exits", report.render(results))
        self.assertIn("`perf` is not installed in the containers", report.render(results))

    def test_load_averages_5_and_15_are_in_the_container_table(self):
        s = Series(self)
        s.add("hypha", 1)
        c = s.analyse()["layouts"]["hypha"]["runs"][0]["metrics"]["container"]
        self.assertAlmostEqual(c["load5_tail"], 3.0)   # the fake load is (2.0, 3.0, 4.0) at tail
        self.assertAlmostEqual(c["load15_tail"], 4.0)
        self.assertIn("load average, 15 min, at tail", report.render(s.analyse()))

    def test_uss_row(self):
        s = Series(self)
        s.add("hypha", 1)
        m = s.analyse()["layouts"]["hypha"]["runs"][0]["metrics"]["stack"]
        self.assertAlmostEqual(m["uss_mean_mib"], 1000 / 1024)  # two nodes of 500 kB
        self.assertIn("USS sum (private pages only), mean, MiB", report.render(s.analyse()))


class OrderTests(unittest.TestCase):
    """scripts/compare-autoware.sh --order: the layout order of each round, rotated; nothing is built or run"""

    def order(self, rounds, layouts=None):
        import os
        import subprocess
        env = dict(os.environ)
        env.pop("LAYOUTS", None)
        if layouts:
            env["LAYOUTS"] = layouts
        script = HERE.parent.parent / "scripts" / "compare-autoware.sh"
        done = subprocess.run(["bash", str(script), "--order"] + ([] if rounds is None else [str(rounds)]), capture_output=True, text=True, env=env)
        self.assertEqual(done.returncode, 0, done.stderr)
        return done.stdout.splitlines()

    def test_six_rounds_are_the_six_permutations_in_lexicographic_order_of_the_positions(self):
        lines = self.order(6)
        self.assertEqual(lines, ["round 1: hypha composable multiprocess", "round 2: hypha multiprocess composable", "round 3: composable hypha multiprocess",
                                 "round 4: composable multiprocess hypha", "round 5: multiprocess hypha composable", "round 6: multiprocess composable hypha"])
        self.assertEqual(len({line.split(": ")[1] for line in lines}), 6)
        positions, follows = {}, {}
        for line in lines:
            order = line.split(": ")[1].split()
            for i, layout in enumerate(order):
                positions[(layout, i)] = positions.get((layout, i), 0) + 1
                if i:
                    follows[(layout, order[i - 1])] = follows.get((layout, order[i - 1]), 0) + 1
        self.assertEqual(set(positions.values()), {2})   # each layout in each position twice
        self.assertEqual(len(positions), 9)
        self.assertEqual(set(follows.values()), {2})     # within a round, each layout follows each of the others twice
        self.assertEqual(len(follows), 6)

    def test_round_seven_starts_over_and_the_default_is_six_rounds(self):
        self.assertEqual(self.order(7)[6], "round 7: hypha composable multiprocess")
        self.assertEqual(len(self.order(None)), 6)

    def test_layouts_can_be_given_and_two_layouts_alternate(self):
        self.assertEqual(self.order(3, "composable hypha"), ["round 1: composable hypha", "round 2: hypha composable", "round 3: composable hypha"])
        self.assertEqual(self.order(2, "a b c d")[1], "round 2: a b d c")


class RetryTests(unittest.TestCase):
    """scripts/compare-autoware.sh `record`: which runs the script retries (invalid for a reason it can see), run on directories made here"""

    HARNESS = r"""
set -euo pipefail
src="$1"; series="$2"
log() { :; }
eval "$(sed -n '/^throttled() {/,/^}/p' "$src")"
eval "$(sed -n '/^record() {/,/^}/p' "$src")"
# the reasons that report.py would derive from the run alone: here a file of the run (the real check_run is tested on a real run directory below)
check_run() { cut -f1 "$series/$2/fake_reasons" 2> /dev/null || true; }
printf 'layout\tround\tattempt\tposition\tdir\texit_code\tnr_throttled\tload_gate\tvm_gate\tcache_dropped\tvalid\twhy\n' > "$series/runs.tsv"
gate=ok; vm_gate=ok
for case in good unlisted daemon not_ready cache params throttled exit3 empty dropped both; do
  mkdir -p "$series/$case"; : > "$series/$case/events.env"; : > "$series/$case/unlisted.txt"
  nr=0; rc=0; dropped=yes
  case "$case" in
    unlisted) echo "  901  1  1 100 5 sleep 1000" > "$series/$case/unlisted.txt" ;;
    daemon) echo "daemon_at_end=1" >> "$series/$case/events.env" ;;
    not_ready) echo "ready=0" >> "$series/$case/events.env" ;;
    cache) dropped=no ;;
    params) echo "params_check=failed" >> "$series/$case/events.env" ;;
    throttled) nr=2 ;;
    exit3) rc=3 ;;
    empty) printf 'empty_output\tx has 0 messages\n' > "$series/$case/fake_reasons" ;;
    dropped) printf 'dropped_input\ta node reports a lost input\n' > "$series/$case/fake_reasons" ;;
    both) echo "ready=0" >> "$series/$case/events.env"; printf 'not_ready\tx\ngone\ty\n' > "$series/$case/fake_reasons" ;;
  esac
  echo "{\"container\":{\"nr_throttled\":$nr}}" > "$series/$case/samples.jsonl"
  record hypha 1 1 1 "$case" || echo "retry $case"
done
"""

    def test_what_is_retried_and_what_is_not(self):
        import subprocess
        import tempfile
        script = HERE.parent.parent / "scripts" / "compare-autoware.sh"
        with tempfile.TemporaryDirectory() as tmp:
            done = subprocess.run(["bash", "-c", self.HARNESS, "harness", str(script), tmp], capture_output=True, text=True)
            self.assertEqual(done.returncode, 0, done.stderr)
            retried = sorted(line.split()[1] for line in done.stdout.splitlines() if line.startswith("retry "))
            self.assertEqual(retried, ["both", "cache", "daemon", "dropped", "empty", "exit3", "not_ready", "params", "throttled", "unlisted"])
            rows = {r["dir"]: r for r in report.read_runs_tsv(Path(tmp) / "runs.tsv")}
            self.assertEqual(rows["good"]["valid"], "yes")
            self.assertEqual(rows["good"]["why"], "-")
            self.assertEqual(rows["unlisted"]["why"], "unlisted")
            self.assertEqual(rows["not_ready"]["why"], "not_ready")
            self.assertEqual(rows["throttled"]["why"], "throttled")
            self.assertEqual(rows["exit3"]["why"], "exit_code")
            # the report's reasons of a run alone are retried on and are in `why`; one that the script saw too is there once
            self.assertEqual(rows["empty"]["why"], "empty_output")
            self.assertEqual(rows["empty"]["valid"], "no")
            self.assertEqual(rows["dropped"]["why"], "dropped_input")
            self.assertEqual(rows["both"]["why"], "not_ready,gone")


# ---------------------------------------------------------------------------------------------------------------- #113 and #114: the fixes of the first series

EKF_DROP = ("[2026-12-11T23:07:45.251Z] [sim {sim}] [WARN] [ekf_localizer] [EKF] Twist staging queue is exceeding max_queue_size (32); dropped 1 oldest message(s). "
            "The timer callback may be starved. Consider increasing max_queue_size or reducing input frequency.\n")
EKF_ACTIVATED = "[2026-12-11T23:07:45.281Z] [sim {sim}] [INFO] [isuzu_initializer] the EKF is activated\n"


def write_logs(run, ekf=None, initializer=None):
    (run / "node-logs" / "ekf_localizer.log").write_text(ekf or "")
    if initializer is not None:
        (run / "node-logs" / "isuzu_initializer.log").write_text(initializer)


class EkfDropBeforeActivationTests(unittest.TestCase):
    def test_a_staging_drop_before_the_ekf_is_activated_is_not_a_dropped_input(self):
        s = Series(self)
        run = s.add("hypha", 1)
        write_logs(run, ekf=EKF_DROP.format(sim="1656074811.000000"), initializer="[sim 0.000000] [INFO] [hypha/transport] x\n" + EKF_ACTIVATED.format(sim="1656074811.031899"))
        r = s.run(s.analyse(), "hypha-1")
        self.assertEqual(r["reasons"], [])
        self.assertEqual(r["dropped_input_lines"], [])

    def test_a_staging_drop_after_the_activation_is_one(self):
        s = Series(self)
        run = s.add("hypha", 1)
        write_logs(run, ekf=EKF_DROP.format(sim="1656074812.500000"), initializer=EKF_ACTIVATED.format(sim="1656074811.031899"))
        r = s.run(s.analyse(), "hypha-1")
        self.assertEqual([x["code"] for x in r["reasons"]], ["dropped_input"])
        self.assertIn("ekf_localizer.log", r["dropped_input_lines"][0])

    def test_without_an_activation_line_every_drop_counts_as_before(self):
        for initializer in (None, "[sim 1.0] [INFO] [isuzu_initializer] the initial pose: 1, 2 in map\n"):
            with self.subTest(initializer=initializer):
                s = Series(self)
                run = s.add("hypha", 1)
                write_logs(run, ekf=EKF_DROP.format(sim="1656074811.000000"), initializer=initializer)
                self.assertEqual(reasons(s.analyse(), "hypha-1"), ["dropped_input"])

    def test_only_the_staging_queue_of_the_ekf_is_ignored(self):
        s = Series(self)
        run = s.add("hypha", 1)
        other = "[2026-12-11T23:07:45.251Z] [sim 1656074811.000000] [WARN] [hypha/subscriber] subscriber of topic 'x' lost its transport\n"
        write_logs(run, ekf=EKF_DROP.format(sim="1656074811.000000") + other, initializer=EKF_ACTIVATED.format(sim="1656074811.031899"))
        r = s.run(s.analyse(), "hypha-1")
        self.assertEqual([x["code"] for x in r["reasons"]], ["dropped_input"])
        self.assertEqual(len(r["dropped_input_lines"]), 1)
        self.assertIn("lost its transport", r["dropped_input_lines"][0])

    def test_the_real_log_lines(self):
        # the lines are those of the first series (20261211T224807Z hypha-3), copied
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            (run / "node-logs").mkdir()
            write_logs(run, ekf="[2026-12-11T23:07:45.251Z] [sim 1656074811.000000] [WARN] [ekf_localizer] [EKF] Twist staging queue is exceeding max_queue_size (32); dropped 1 "
                                "oldest message(s). The timer callback may be starved. Consider increasing max_queue_size or reducing input frequency.\n",
                       initializer="[2026-12-11T23:07:45.281Z] [sim 1656074811.031899] [INFO] [isuzu_initializer] the EKF is activated\n")
            self.assertEqual(report.ekf_activation_time(run), 1656074811.031899)
            self.assertEqual(report.dropped_input_lines(run, "hypha"), [])


class CheckRunTests(unittest.TestCase):
    def check(self, series, name, layout):
        import contextlib
        import io
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = report.main(["--check-run", str(series), name, layout])
        return code, [line.split("\t")[0] for line in out.getvalue().splitlines()]

    def test_a_good_run_has_no_reason_and_exit_0(self):
        s = Series(self)
        s.add("hypha", 1)
        self.assertEqual(self.check(s.dir, "hypha-1", "hypha"), (0, []))

    def test_the_reasons_of_one_run_alone(self):
        s = Series(self)
        s.add("hypha", 1, tracking=0)
        s.add("composable", 1, ready=0)
        s.add("hypha", 2, states=[("n0", [("/a", 3)]), ("n1", [("/b", 0)])])
        self.assertEqual(self.check(s.dir, "hypha-1", "hypha"), (3, ["empty_output"]))
        self.assertEqual(self.check(s.dir, "composable-1", "composable"), (3, ["not_ready"]))
        self.assertEqual(self.check(s.dir, "hypha-2", "hypha"), (3, ["dropped_input"]))

    def test_the_count_is_not_one_of_them(self):
        # a count 20 % off the others is the report's `count` reason, which needs all runs: the run alone is clean
        s = Series(self)
        s.add("hypha", 1)
        s.add("hypha", 2, tracking=288)
        s.add("hypha", 3)
        self.assertEqual(self.check(s.dir, "hypha-2", "hypha"), (0, []))
        self.assertEqual(reasons(s.analyse(), "hypha-2"), ["count"])

    def test_a_gone_node_and_a_missing_file(self):
        s = Series(self)
        s.add("hypha", 1, dead_at_tail=["n1"])
        run = s.add("hypha", 2)
        (run / "unlisted.txt").unlink()
        self.assertEqual(self.check(s.dir, "hypha-1", "hypha"), (3, ["gone"]))
        self.assertEqual(self.check(s.dir, "hypha-2", "hypha"), (3, ["missing"]))

    def test_usage(self):
        import contextlib
        import io
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(report.main(["--check-run", "x", "y", "nonsense"]), 2)

    def test_a_crash_is_exit_2_with_a_traceback_not_reasons_and_not_a_clean_run(self):
        import contextlib
        import io
        s = Series(self)
        run = s.add("hypha", 1)
        # a snapshots.jsonl whose start and tail have no `container`: load_run raises KeyError
        edit_snapshots(run, lambda snap: snap.pop("container") if snap["label"] in ("start", "tail") else None)
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = report.main(["--check-run", str(s.dir), "hypha-1", "hypha"])
        self.assertEqual(code, 2)
        self.assertEqual(out.getvalue(), "")
        self.assertIn("KeyError", err.getvalue())

    def test_the_script_function_makes_a_crash_a_reason_of_its_own(self):
        import subprocess
        s = Series(self)
        run = s.add("hypha", 1)
        edit_snapshots(run, lambda snap: snap.pop("container") if snap["label"] in ("start", "tail") else None)
        s.add("hypha", 2)
        script = HERE.parent.parent / "scripts" / "compare-autoware.sh"
        harness = ('set -euo pipefail; src="$1"; root="$2"; series="$3"; log() { echo "log: $*" >&2; }\n'
                   'eval "$(sed -n \'/^check_run() {/,/^}/p\' "$src")"\n'
                   'echo "crash:$(check_run hypha hypha-1)"; echo "good:$(check_run hypha hypha-2)"\n'
                   'echo "missing_dir:$(check_run hypha hypha-9 2>/dev/null)"\n')
        (s.dir / "hypha-9").mkdir()
        done = subprocess.run(["bash", "-c", harness, "harness", str(script), str(HERE.parent.parent), str(s.dir)], capture_output=True, text=True)
        self.assertEqual(done.returncode, 0, done.stderr)
        # an empty run directory is not a crash: several `missing` reasons and `outputs`
        self.assertEqual(done.stdout.split()[:3], ["crash:check_failed", "good:", "missing_dir:missing"])
        self.assertNotIn("check_failed", done.stdout.split()[2:])
        self.assertIn("check_failed", done.stderr)
        self.assertIn("KeyError", (s.dir / "hypha-1" / "check_run.err").read_text())

    def test_the_script_function_prints_the_codes_and_keeps_the_texts(self):
        import subprocess
        s = Series(self)
        s.add("hypha", 1, tracking=0)
        s.add("hypha", 2)
        script = HERE.parent.parent / "scripts" / "compare-autoware.sh"
        harness = ('set -euo pipefail; src="$1"; root="$2"; series="$3"; log() { echo "log: $*" >&2; }\n'
                   'eval "$(sed -n \'/^check_run() {/,/^}/p\' "$src")"\n'
                   'echo "bad:$(check_run hypha hypha-1)"; echo "good:$(check_run hypha hypha-2)"\n')
        done = subprocess.run(["bash", "-c", harness, "harness", str(script), str(HERE.parent.parent), str(s.dir)], capture_output=True, text=True)
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertEqual(done.stdout.split(), ["bad:empty_output", "good:"])
        self.assertIn("has 0 messages", (s.dir / "hypha-1" / "check_run.txt").read_text())


class OrderPermutationTests(unittest.TestCase):
    def rounds(self, orders):
        s = Series(self)
        for n, order in enumerate(orders, 1):
            for position, layout in enumerate(order, 1):
                s.add(layout, n, position=position)
        return "\n".join(report.order_lines(s.analyse()["layouts"]))

    def test_twelve_rounds_of_each_permutation_twice_are_balanced(self):
        P = [("hypha", "composable", "multiprocess"), ("hypha", "multiprocess", "composable"), ("composable", "hypha", "multiprocess"),
             ("composable", "multiprocess", "hypha"), ("multiprocess", "hypha", "composable"), ("multiprocess", "composable", "hypha")]
        text = self.rounds(P * 2)
        self.assertIn("ran the six permutations of the three layouts 2 time(s) each, so every layout stood in every position 4 time(s)", text)

    def test_six_rounds_with_balanced_positions_but_not_the_six_permutations_are_not_balanced(self):
        # three cyclic shifts, twice: every layout is in every position twice, but only 3 of the 6 permutations ran, and always the same predecessors
        shifts = [("hypha", "composable", "multiprocess"), ("composable", "multiprocess", "hypha"), ("multiprocess", "hypha", "composable")]
        text = self.rounds(shifts * 2)
        self.assertNotIn("ran the six permutations", text)
        self.assertIn("a multiple of 6, but its orders are not each of the six permutations", text)

    def test_six_rounds_with_one_permutation_twice_and_one_missing_are_not_balanced(self):
        P = [("hypha", "composable", "multiprocess"), ("hypha", "multiprocess", "composable"), ("composable", "hypha", "multiprocess"),
             ("composable", "multiprocess", "hypha"), ("multiprocess", "hypha", "composable"), ("multiprocess", "hypha", "composable")]
        self.assertNotIn("ran the six permutations", self.rounds(P))


class PerPointTests(unittest.TestCase):
    def setUp(self):
        self.s = Series(self)
        self.run = self.s.add("composable", 1)
        self.points, self.start = None, None

    def window(self):
        points = report.window_points(report.read_jsonl(self.run / "snapshots.jsonl"), report.read_jsonl(self.run / "samples.jsonl"))[0]
        return points, next(p for p in points if p.get("label") == "start")

    def test_a_dead_stack_node_is_counted_and_named_not_dropped_silently(self):
        points, start = self.window()
        points[len(points) // 2]["processes"]["n1"] = proc_entry("node", 101, alive=False)
        m = report.scope_metrics(["n0", "n1"], points, start, 40.0)
        self.assertEqual(m["points_n_a"], 1)
        self.assertEqual(m["dead"], ["n1"])
        # the player may end inside the window: that is no dead process and no n/a point
        m = report.scope_metrics(["n0", "n1", "player"], points, start, 40.0, late_ok=("player",))
        self.assertEqual(m["dead"], ["n1"])
        self.assertEqual(report.scope_metrics(["n0", "n1", "player"], self.window()[0], start, 40.0, late_ok=("player",))["dead"], [])
        self.assertEqual(report.scope_metrics(["n0", "n1", "player"], self.window()[0], start, 40.0, late_ok=("player",))["points_n_a"], 0)

    def test_a_node_that_is_not_alive_at_a_sample_makes_the_run_invalid_gone_even_if_back_at_the_tail(self):
        samples = [json.loads(line) for line in (self.run / "samples.jsonl").read_text().splitlines()]
        samples[10]["processes"]["n1"] = proc_entry("node", 101, alive=False)
        (self.run / "samples.jsonl").write_text("".join(json.dumps(x) + "\n" for x in samples))
        results = self.s.analyse()
        self.assertEqual(reasons(results, "composable-1"), ["gone"])
        self.assertIn("n1", results["invalid"][0]["reasons"][0]["text"])
        self.assertEqual(self.s.run(results, "composable-1")["metrics"]["stack"]["points_n_a"], 1)

    def test_the_player_ending_inside_the_window_is_not_gone(self):
        self.assertEqual(self.s.analyse()["invalid"], [])

    def test_a_launcher_missing_from_the_start_snapshot_has_no_baseline_and_is_not_counted_from_zero(self):
        points, start = self.window()
        del start["processes"]["launcher"]
        self.assertIsNone(report.scope_metrics(["launcher"], points, start, 40.0)["cpu_s"])
        self.assertIsNotNone(report.scope_metrics(["launcher"], points, start, 40.0, late_ok=("launcher",))["cpu_s"])  # only an explicit allowance counts from 0


class HoldReportTests(unittest.TestCase):
    def test_meta_carries_the_hold_and_the_report_says_which_condition(self):
        s = Series(self)
        s.add("hypha", 1)
        with open(s.dir / "meta.env", "a") as f:
            f.write("hold_fast_cores=1\nhold_cpus=0,1\ncontainer_cpuset=2-9\n")
        (s.dir / "hypha-1" / "host_load.txt").write_text((s.dir / "hypha-1" / "host_load.txt").read_text() + "hold=on\n")
        results = s.analyse()
        self.assertEqual(results["meta"]["hold_fast_cores"], "1")
        self.assertEqual(results["meta"]["hold_cpus"], "0,1")
        self.assertEqual(s.run(results, "hypha-1")["host"]["hold"], "on")
        text = report.render(results)
        self.assertIn("Performance cores held: during every run (`hold=on` in its host_load.txt) busy loops ran on vCPU(s) 0,1 of the container VM, outside the stack's cpuset (2-9)", text)

    def test_not_held_and_not_recorded(self):
        s = Series(self)
        s.add("hypha", 1)
        self.assertIn("Performance cores held or not: not recorded", report.render(s.analyse()))
        with open(s.dir / "meta.env", "a") as f:
            f.write("hold_fast_cores=0\nhold_cpus=\n")
        results = s.analyse()
        self.assertEqual(results["meta"]["hold_fast_cores"], "0")
        self.assertIn("Performance cores not held:", report.render(results))


class NoiseWordingTests(unittest.TestCase):
    base = {"nodes": ["a"], "composable_cpu_s": 20.0, "multiprocess_cpu_s": 10.0, "difference_pct": 100.0, "threshold_pct": 25, "warning": True, "stack_difference_pct": 80.0}

    def text(self, **change):
        return "\n".join(report.noise_lines(dict(self.base, **change)))

    def test_exceeds_only_when_the_noise_is_larger_than_the_stack_difference(self):
        self.assertIn("the noise exceeds the layout difference", self.text())
        self.assertNotIn("exceeds the layout difference", self.text(stack_difference_pct=100.0))
        self.assertIn("as large as it", self.text(stack_difference_pct=100.0))
        self.assertNotIn("exceeds the layout difference", self.text(stack_difference_pct=250.0))
        self.assertIn("larger than it", self.text(stack_difference_pct=250.0))
        self.assertNotIn("exceeds the layout difference", self.text(stack_difference_pct=None))
        self.assertIn("is not known", self.text(stack_difference_pct=None))

    def test_below_the_threshold_nothing_is_claimed(self):
        text = self.text(difference_pct=10.0, warning=False, stack_difference_pct=5.0)
        self.assertNotIn("exceeds", text)
        self.assertNotIn("WARNING", text)

    def test_a_layout_effect_on_the_shared_nodes_is_named_whenever_the_threshold_is_passed(self):
        for stack in (80.0, 100.0, 250.0, None):
            self.assertIn("an effect of the layout itself on those nodes", self.text(stack_difference_pct=stack))


class HoldScriptTests(unittest.TestCase):
    SCRIPT = HERE.parent.parent / "scripts" / "compare-autoware.sh"

    def bash(self, body, **env):
        import os
        import subprocess
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            e = dict(os.environ, **env)
            done = subprocess.run(["bash", "-c", body, "harness", str(self.SCRIPT), tmp], capture_output=True, text=True, env=e)
        self.assertEqual(done.returncode, 0, done.stderr)
        return done.stdout

    def test_the_hold_cpus_are_the_vm_cpus_outside_the_cpuset(self):
        body = ('set -euo pipefail; src="$1"\neval "$(sed -n \'/^cpu_list() {/,/^}/p;/^hold_cpus_of() {/,/^}/p\' "$src")"\n'
                'for case in "10 2-9" "10 2-7,8,9" "12 2-7,10,11" "8 2-9" "4 0-3" "2 2-9" "3 0,2"; do set -- $case; echo "[$case] [$(hold_cpus_of "$1" "$2")]"; done\n')
        self.assertEqual(self.bash(body).splitlines(), ["[10 2-9] [0,1]", "[10 2-7,8,9] [0,1]", "[12 2-7,10,11] [0,1,8,9]", "[8 2-9] [0,1]", "[4 0-3] []", "[2 2-9] [0,1]", "[3 0,2] [1]"])

    FAKE = r"""
set -euo pipefail
src="$1"; tmp="$2"; LOG="$tmp/log"; : > "$LOG"
series="$tmp/series-x"; mkdir -p "$series"; root=/r; builder=bld; commit=c; mcap=m.mcap; xyzirc=x; ros_image=ros; cpuset=2-9; memory=6g; shm=2g
stack_cpus=2-7; player_cpus=8,9; tail_s=3; alpine=alpine@sha256:pinned; hold_cpus=0,1; hold_fast_cores=${HOLD:-1}
log() { :; }
eval "$(sed -n '/^cpu_list() {/,/^}/p;/^hold_stop() {/,/^}/p;/^hold_start() {/,/^}/p;/^run_one() {/,/^}/p' "$src")"
hold_name=""
host_load() { echo 0.1; }
gate_on_load() { echo gate >> "$LOG"; echo gate=ok > "$1"; }
vm_gate_on_load() { echo vm_gate >> "$LOG"; }
drop_caches() { echo drop >> "$LOG"; }
sockstat_baseline() { echo sockstat >> "$LOG"; }
docker() {
  case "$*" in
    "run -d "*) echo "hold_up $*" >> "$LOG" ;;
    "rm -f "*) echo "hold_down $*" >> "$LOG" ;;
    *) echo "stack_run" >> "$LOG"; return "${STACK_RC:-0}" ;;
  esac
}
run_one "${LAYOUT:-hypha}" "${LAYOUT:-hypha}-1"
echo "after run_one: rc=$rc hold_name=[$hold_name]" >> "$LOG"
cat "$LOG"; echo ---; cat "$series/${LAYOUT:-hypha}-1/host_load.txt"; echo ---; cat "$series/${LAYOUT:-hypha}-1/exit_code"
"""

    def test_the_hold_starts_after_the_gates_the_cache_drop_and_the_baseline_and_stops_right_after_the_run(self):
        out = self.bash(self.FAKE)
        log, host, code = out.split("---\n")
        lines = log.splitlines()
        self.assertEqual([l.split()[0] for l in lines], ["gate", "vm_gate", "drop", "sockstat", "hold_up", "stack_run", "hold_down", "after"])
        up = lines[4]
        self.assertIn("--name pgcmp-series-x-hypha-1-hold", up)
        self.assertIn("--cpuset-cpus 0,1", up)
        self.assertIn("alpine@sha256:pinned", up)
        self.assertIn("sh -c", up)
        self.assertTrue(up.rstrip().endswith("sh 2"), up)  # two busy loops, one per hold vCPU
        self.assertIn("rm -f pgcmp-series-x-hypha-1-hold", lines[6])
        self.assertIn("hold_name=[]", lines[7])
        self.assertIn("hold=on", host)
        self.assertEqual(code.strip(), "0")

    def test_the_hold_is_removed_when_the_run_fails_too(self):
        out = self.bash(self.FAKE, STACK_RC="3")
        self.assertIn("rc=3", out)
        self.assertEqual(sum(1 for l in out.splitlines() if l.startswith("hold_down")), 1)
        self.assertEqual(out.split("---\n")[2].strip(), "3")

    def test_with_the_hold_off_no_container_starts_and_the_run_says_hold_off(self):
        out = self.bash(self.FAKE, HOLD="0")
        log, host, _ = out.split("---\n")
        self.assertNotIn("hold_up", log)
        self.assertNotIn("hold_down", log)
        self.assertIn("hold=off", host)

    def test_the_trap_removes_the_hold_when_the_script_ends(self):
        body = ('set -euo pipefail; src="$1"; tmp="$2"\n'
                'docker() { echo "docker $*" >> "$tmp/log"; }\n'
                'eval "$(sed -n \'/^hold_stop() {/,/^}/p\' "$src")"\n'
                'trap hold_stop EXIT\nhold_name=pgcmp-x-hold\nexit 0\n')
        import os
        import subprocess
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            done = subprocess.run(["bash", "-c", body, "harness", str(self.SCRIPT), tmp], capture_output=True, text=True)
            self.assertEqual(done.returncode, 0, done.stderr)
            self.assertEqual((Path(tmp) / "log").read_text().strip(), "docker rm -f pgcmp-x-hold")
        text = self.SCRIPT.read_text()
        for line in ("trap hold_stop EXIT", "trap 'hold_stop; exit 130' INT", "trap 'hold_stop; exit 143' TERM"):
            self.assertIn(line, text)

    def test_the_default_is_on_for_darwin_only_and_the_meta_has_the_two_keys(self):
        text = self.SCRIPT.read_text()
        self.assertIn('if [ "$(uname -s)" = Darwin ]; then hold_default=1; else hold_default=0; fi', text)
        self.assertIn('echo "hold_fast_cores=$hold_fast_cores"', text)
        self.assertIn('echo "hold_cpus=$hold_cpus"', text)


if __name__ == "__main__":
    unittest.main()
