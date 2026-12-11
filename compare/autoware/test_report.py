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


def write_mcap(path, tracking, kinematic, compress=True):
    """tracking: [(stamp_ns, n)], kinematic: [(stamp_ns, x, y)]"""
    out = b"\x89MCAP0\r\n" + record(1, mstring("") + mstring(""))
    out += record(3, struct.pack("<H", 1) + mstring("nav_msgs/Odometry") + mstring("ros1msg") + struct.pack("<I", 0))
    out += record(3, struct.pack("<H", 2) + mstring("autoware_perception_msgs/TrackedObjects") + mstring("ros1msg") + struct.pack("<I", 0))
    out += record(4, struct.pack("<HH", 1, 1) + mstring(bags.KINEMATIC) + mstring("ros1") + struct.pack("<I", 0))
    out += record(4, struct.pack("<HH", 2, 2) + mstring(bags.TRACKING) + mstring("ros1") + struct.pack("<I", 0))
    inner = b""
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


def container(t, usage_usec, anon=100 * 2**20, shmem=0, throttled=0, ctxt=0, load=1.0):
    return {"cpu_pressure": None, "cpu_usage_usec": usage_usec, "cpu_user_usec": usage_usec, "cpu_system_usec": 0, "nr_periods": 0, "nr_throttled": throttled,
            "throttled_usec": 0, "memory_current": 200 * 2**20, "memory_peak": 300 * 2**20, "mem_anon": anon, "mem_file": 50 * 2**20, "mem_shmem": shmem,
            "loadavg": [load, load, load], "ctxt": ctxt, "shm": {"/dev/shm": {"total_kb": 2097152, "used_kb": 1024}}}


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
            tracks=100, vol=500, invol=50, name=None, shmem=0):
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
                                           load=1.0 + frac)}

        snaps = [snap("ready", -0.2, False), snap("start", 0.0, False), snap("end", 0.925, True), snap("tail", 1.0, True)]
        # the player is gone at `end` and at `tail`
        for s in snaps[2:]:
            s["processes"]["player"] = proc_entry("player", 60, alive=False)
        (run / "snapshots.jsonl").write_text("".join(json.dumps(s) + "\n" for s in snaps))
        samples = [snap(None, i / window, True) for i in range(0, 38)]
        for s in samples:
            s.pop("label")
        (run / "samples.jsonl").write_text("".join(json.dumps(s) + "\n" for s in samples))
        (run / "events.env").write_text("layout=%s\nt_play_start=%f\nt_play_end=%f\nplayer_rc=0\nwindow_s=37.0\nstatus=0\n" % (layout, T0, T0 + 37) + ("daemon_at_end=1\n" if daemon else ""))
        (run / "exit_code").write_text(f"{exit_code}\n")
        (run / "host_load.txt").write_text(f"load1={load1}\nwaited_s=0\nlimit=3.0\ngate={gate}\ntime=2026-12-11T00:00:00Z\nload1_after={load1_after}\n")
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
            write_mcap(run / "outputs.mcap", trk, kin)
        else:
            write_db3(run / "outputs", trk, kin)
        self.rows.append("\t".join([layout, str(number), str(attempt), name, str(exit_code), str(throttled), gate, cache, "yes"]))
        (self.dir / "runs.tsv").write_text("layout\tround\tattempt\tdir\texit_code\tnr_throttled\tload_gate\tcache_dropped\tvalid\n" + "\n".join(self.rows) + "\n")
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
        self.assertEqual(bags.read_hypha_outputs(self.dir / "o.mcap"), {"tracking": self.tracking, "kinematic": self.kinematic})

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
        self.assertIn("the host noise exceeds the layout difference", text)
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


if __name__ == "__main__":
    unittest.main()
