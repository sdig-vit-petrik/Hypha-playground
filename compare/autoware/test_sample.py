"""Tests of sample.py against a fake /proc and cgroup tree in a temporary directory.

    python3 -m unittest compare/autoware/test_sample.py
"""
import json
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import sample  # noqa: E402

SMAPS = """00400000-ffffffff ---p 00000000 00:00 0                      [rollup]
Rss:                 100 kB
Pss:                  60 kB
Pss_Anon:             20 kB
Pss_File:             10 kB
Pss_Shmem:            30 kB
Shared_Clean:         40 kB
Shared_Dirty:          0 kB
Private_Clean:        10 kB
Private_Dirty:        50 kB
Referenced:          100 kB
"""


def stat_line(pid, utime, stime, comm="a (b) c"):
    # the comm may hold spaces and parentheses; utime and stime are fields 14 and 15
    return f"{pid} ({comm}) S 1 1 1 0 -1 4194560 0 0 0 0 {utime} {stime} 0 0 20 0 3 0 1 0 0 0\n"


def status(voluntary, nonvoluntary, rss=None, threads=None):
    text = "Name:\tx\n"
    if threads is not None:
        text += f"Threads:\t{threads}\n"
    if rss is not None:
        text += f"VmRSS:\t{rss} kB\n"
    return text + f"voluntary_ctxt_switches:\t{voluntary}\nnonvoluntary_ctxt_switches:\t{nonvoluntary}\n"


class Fake(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.tmp, ignore_errors=True)
        self.proc = self.tmp / "proc"
        self.cgroup = self.tmp / "cgroup"
        self.proc.mkdir()
        self.cgroup.mkdir()
        (self.proc / "loadavg").write_text("1.50 2.50 3.50 2/300 999\n")
        (self.proc / "stat").write_text("cpu  1 2 3 4\nctxt 12345\nbtime 1\n")
        (self.cgroup / "cpu.stat").write_text(
            "usage_usec 5000000\nuser_usec 3000000\nsystem_usec 2000000\nnr_periods 0\nnr_throttled 0\nthrottled_usec 0\n")
        (self.cgroup / "memory.current").write_text("1048576\n")
        (self.cgroup / "memory.peak").write_text("2097152\n")
        (self.cgroup / "memory.stat").write_text("anon 1000\nfile 2000\nkernel_stack 7\nshmem 3000\nfile_mapped 5\n")
        self.shm = self.tmp / "shm"
        self.shm.mkdir()

    def process(self, pid, threads, utime=10, stime=5, rss=100, smaps=True):
        """threads: {tid: (voluntary, nonvoluntary)}"""
        directory = self.proc / str(pid)
        (directory / "task").mkdir(parents=True)
        (directory / "stat").write_text(stat_line(pid, utime, stime))
        (directory / "status").write_text(status(0, 0, rss=rss, threads=len(threads)))
        if smaps:
            (directory / "smaps_rollup").write_text(SMAPS)
        for tid, (voluntary, nonvoluntary) in threads.items():
            task = directory / "task" / str(tid)
            task.mkdir()
            (task / "status").write_text(status(voluntary, nonvoluntary))
            (task / "stat").write_text(stat_line(tid, 1, 1))

    def take(self, pids):
        return sample.sample(pids, self.cgroup, proc=self.proc, shm_dirs=[self.shm])


class TestProcess(Fake):
    def test_sums_threads(self):
        self.process(100, {100: (10, 1), 101: (5, 2)})
        p = self.take({"n": 100})["processes"]["n"]
        self.assertEqual(p["voluntary_ctxt_switches"], 15)
        self.assertEqual(p["nonvoluntary_ctxt_switches"], 3)
        self.assertEqual(p["threads"], 2)

    def test_cpu_ticks_and_rss(self):
        self.process(100, {100: (1, 1)}, utime=12, stime=7, rss=2048)
        p = self.take({"n": 100})["processes"]["n"]
        self.assertEqual((p["utime"], p["stime"], p["rss_kb"]), (12, 7, 2048))
        self.assertTrue(p["alive"])

    def test_vanished_thread_skipped(self):
        self.process(100, {100: (10, 1), 101: (5, 2)})
        real = Path.read_text
        gone = self.proc / "100" / "task" / "101"

        def read_text(path, *args, **kwargs):
            # the thread is listed, then exits before its status is read
            if Path(path).parent == gone:
                shutil.rmtree(gone, ignore_errors=True)
            return real(path, *args, **kwargs)

        Path.read_text = read_text
        try:
            p = self.take({"n": 100})["processes"]["n"]
        finally:
            Path.read_text = real
        self.assertEqual(p["voluntary_ctxt_switches"], 10)
        self.assertEqual(p["nonvoluntary_ctxt_switches"], 1)
        self.assertEqual(p["threads"], 1)

    def test_pss_and_uss_from_smaps_rollup(self):
        self.process(100, {100: (1, 1)})
        p = self.take({"n": 100})["processes"]["n"]
        self.assertEqual(p["pss_kb"], 60)
        self.assertEqual(p["uss_kb"], 60)  # Private_Clean + Private_Dirty
        self.assertEqual(p["pss_shmem_kb"], 30)

    def test_pss_unreadable_is_null(self):
        self.process(100, {100: (1, 1)}, smaps=False)
        p = self.take({"n": 100})["processes"]["n"]
        self.assertIsNone(p["pss_kb"])
        self.assertIsNone(p["uss_kb"])
        self.assertEqual(p["rss_kb"], 100)

    def test_gone_process(self):
        p = self.take({"n": 4242})["processes"]["n"]
        self.assertFalse(p["alive"])
        self.assertIsNone(p["rss_kb"])


class TestContainer(Fake):
    def test_throttled_read(self):
        (self.cgroup / "cpu.stat").write_text(
            "usage_usec 5000000\nuser_usec 3000000\nsystem_usec 2000000\nnr_periods 10\nnr_throttled 2\nthrottled_usec 77\n")
        c = self.take({})["container"]
        self.assertEqual(c["nr_throttled"], 2)
        self.assertEqual((c["cpu_usage_usec"], c["cpu_user_usec"], c["cpu_system_usec"]), (5000000, 3000000, 2000000))

    def test_memory_and_system(self):
        c = self.take({})["container"]
        self.assertEqual((c["memory_current"], c["memory_peak"]), (1048576, 2097152))
        self.assertEqual((c["mem_anon"], c["mem_file"], c["mem_shmem"]), (1000, 2000, 3000))
        self.assertEqual(c["loadavg"], [1.5, 2.5, 3.5])
        self.assertEqual(c["ctxt"], 12345)

    def test_cpu_pressure(self):
        (self.cgroup / "cpu.pressure").write_text(
            "some avg10=1.50 avg60=0.50 avg300=0.10 total=12345\nfull avg10=0.00 avg60=0.00 avg300=0.00 total=7\n")
        p = self.take({})["container"]["cpu_pressure"]
        self.assertEqual(p["some"]["total_usec"], 12345)
        self.assertEqual(p["some"]["avg10"], 1.5)
        self.assertEqual(p["full"]["total_usec"], 7)

    def test_missing_cpu_pressure_is_null(self):
        self.assertIsNone(self.take({})["container"]["cpu_pressure"])

    def test_missing_memory_peak_is_null(self):
        (self.cgroup / "memory.peak").unlink()
        self.assertIsNone(self.take({})["container"]["memory_peak"])

    def test_shm_usage(self):
        (self.shm / "f").write_bytes(b"x" * 8192)
        shm = self.take({})["container"]["shm"]
        self.assertIn(str(self.shm), shm)
        self.assertGreater(shm[str(self.shm)]["total_kb"], 0)

    def test_missing_shm_dir_skipped(self):
        got = sample.sample({}, self.cgroup, proc=self.proc, shm_dirs=[self.tmp / "nope"])
        self.assertEqual(got["container"]["shm"], {})


class TestCli(Fake):
    def run_cli(self, *args):
        return subprocess.run([sys.executable, str(HERE / "sample.py"), *args], capture_output=True, text=True, timeout=30)

    def test_pids_file(self):
        self.process(100, {100: (3, 4)})
        pids = self.tmp / "pids.txt"
        pids.write_text("# name pid role hosts\nn 100 node -\nbad line\nx 100 launcher a,b\n")
        self.assertEqual(sample.read_pids(pids), ({"n": 100, "x": 100}, {"n": "node", "x": "launcher"}))

    def test_once_and_until(self):
        self.process(100, {100: (3, 4)})
        pids = self.tmp / "pids.txt"
        pids.write_text("n 100 node -\n")
        out = self.tmp / "once.json"
        result = self.run_cli("--pids", str(pids), "--cgroup", str(self.cgroup), "--proc", str(self.proc), "--shm", str(self.shm),
                              "--once", "--label", "ready", "--out", str(out))
        self.assertEqual(result.returncode, 0, result.stderr)
        record = json.loads(out.read_text().splitlines()[0])
        self.assertEqual(record["label"], "ready")
        self.assertEqual(record["processes"]["n"]["role"], "node")
        self.assertEqual(record["processes"]["n"]["voluntary_ctxt_switches"], 3)

    def test_loop_stops_at_until_file(self):
        self.process(100, {100: (3, 4)})
        pids = self.tmp / "pids.txt"
        pids.write_text("n 100 node -\n")
        until = self.tmp / "until"
        until.write_text("")
        out = self.tmp / "samples.jsonl"
        result = self.run_cli("--pids", str(pids), "--cgroup", str(self.cgroup), "--proc", str(self.proc), "--shm", str(self.shm),
                              "--period", "0.1", "--out", str(out), "--until", str(until))
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertGreaterEqual(len(out.read_text().splitlines()), 1)


if __name__ == "__main__":
    unittest.main()
