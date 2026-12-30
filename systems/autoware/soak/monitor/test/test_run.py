"""Tests of soak.py: its parts on any system, and whole runs with the processes of fake_node.py on Linux, where /proc is.

    python3 -m unittest discover -s systems/autoware/soak/monitor/test

The clock of a whole run is the test's (Hub): it goes on by a period when every fake process has done its work, so a run of hours takes seconds,
and no result depends on the speed of the machine. The memory, the CPU ticks, the pids and the exit codes are the real ones of the kernel.
"""
import json
import os
import re
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

from synthetic import C, LIMITS, Soak, judge

import soak

HERE = Path(__file__).resolve().parent
LINUX = os.path.exists("/proc/self/smaps_rollup")
OWN_LIMITS = dict(json.loads(LIMITS.read_text()), processes={})      # for runs with processes of the test: those of single nodes name nodes it has not


class Temporary(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.tmp, ignore_errors=True)


class Parts(Temporary):
    def test_duration(self):
        for text, seconds in (("90", 90), ("90s", 90), ("10m", 600), ("1.5h", 5400), ("7d", 604800)):
            self.assertEqual(soak.duration(text), seconds)
        for text in ("", "0", "-1h", "1w", "h", "1h30m"):
            with self.assertRaises(soak.argparse.ArgumentTypeError):
                soak.duration(text)

    def test_the_node_list(self):
        path = self.tmp / "nodes.txt"
        path.write_text("# a comment\n\na exe_a x/a.toml\nb exe_b x/b.toml ONE=1 TWO_=a=b  # why\n")
        self.assertEqual(soak.read_nodes(path), [("a", "exe_a", "x/a.toml", {}), ("b", "exe_b", "x/b.toml", {"ONE": "1", "TWO_": "a=b"})])
        for text, reason in (("a exe\n", "not `<name>"), ("a b c d\n", "not `<name>"), ("a b c =d\n", "not `<name>"), ("a/b x y\n", "not `<name>"), ("a x y\na x y\n", "is taken"), ("soak.py x y\n", "is taken"), ("# none\n", "no process")):
            path.write_text(text)
            with self.assertRaisesRegex(soak.Refused, reason):
                soak.read_nodes(path)

    def test_the_shipped_files_fit_each_other(self):
        """An output that has limits and is not in the probe's config, or the other way round, would only show at the end of a run"""
        nodes = soak.read_nodes(HERE.parents[1] / "nodes.txt")
        for _, _, config, _ in nodes:
            self.assertTrue((soak.ROOT / config).is_file(), config)
        self.assertEqual(nodes[-1][0], "soak_probe")                 # last: it is the first to be stopped
        limits = judge.read_limits(LIMITS)
        judge.check_limits(limits, [n[0] for n in nodes])
        probe = (HERE.parent / "config" / "soak_probe.toml").read_text()
        self.assertEqual(sorted(limits["outputs"]), sorted(re.findall(r'^\[\[outputs\]\]\ntopic = "(.+)"$', probe, re.M)))

    def test_the_log_is_bounded_and_keeps_the_first_and_the_last(self):
        errors = []
        log = soak.BoundedLog(self.tmp, "a", errors.append)
        line = b"[2026-10-06T12:00:05.123Z] [INFO] [a] line %07d\n"
        count = 60000
        for i in range(count):
            log.write(line % i)
        log.write(b"[t] [\x1b[33mWARN\x1b[0m] [a] coloured\n[t] [ERR")
        log.write(b"OR] [a] in two pieces\nno newline [FATAL] at the end")
        log.close()
        files = {p.name: p.stat().st_size for p in self.tmp.iterdir()}
        self.assertEqual(sorted(files), ["a.head.log", "a.log", "a.log.1"])
        self.assertEqual(files["a.head.log"], soak.HEAD_BYTES)
        self.assertLessEqual(max(files["a.log"], files["a.log.1"]), soak.TAIL_BYTES)
        self.assertTrue((self.tmp / "a.head.log").read_bytes().startswith(line % 0))
        tail = (self.tmp / "a.log.1").read_bytes() + (self.tmp / "a.log").read_bytes()
        self.assertGreaterEqual(len(tail), soak.TAIL_BYTES)
        self.assertTrue(tail.endswith(b"at the end"))
        self.assertIn(line % (count - 1), tail)
        self.assertEqual((log.warnings, log.errors), (1, 2))
        self.assertEqual(errors[0], b"[t] [ERROR] [a] in two pieces")

    def test_a_flood_without_a_newline_does_not_grow(self):
        log = soak.BoundedLog(self.tmp, "a", lambda _: None)
        for _ in range(100):
            log.write(b"x" * 65536)
        self.assertLessEqual(len(log.partial), soak.MAX_LINE)
        log.close()
        self.assertLessEqual(sum(p.stat().st_size for p in self.tmp.iterdir()), soak.HEAD_BYTES + 2 * soak.TAIL_BYTES)

    def test_a_run_is_refused_before_a_process_starts(self):
        limits = OWN_LIMITS
        (self.tmp / "a.toml").write_text("")
        full = [1] * len(judge.PROCESS_FIELDS)
        no_anon = [None if f == "anon_kb" else 1 for f in judge.PROCESS_FIELDS]

        def prepare(nodes=(("a", "sh", "a.toml", {}),), out="out", values=full, own_limits=limits):
            soak.Run(list(nodes), own_limits, self.tmp / out, 60, 1, self.tmp, self.tmp, read_process=lambda _: values).prepare()
        prepare()
        (self.tmp / "used").mkdir()
        (self.tmp / "used" / "x").write_text("")
        for reason, arguments in (("no executable none", {"nodes": [("a", "none", "a.toml", {})]}), ("no config", {"nodes": [("a", "sh", "b.toml", {})]}), ("not empty", {"out": "used"}), ("does not give anon_kb", {"values": no_anon})):
            with self.assertRaisesRegex(soak.Refused, reason):
                prepare(**arguments)
        with self.assertRaises(judge.BadLimits):
            prepare(own_limits={})

    def test_shared_memory_in_the_swap_is_not_private_memory(self):
        """Read from a process with 25 MiB of its own that maps 150 MiB of shared memory, in a container that had to swap: `Swap` counts both"""
        base = self.tmp / "proc" / "7"
        (base / "fd").mkdir(parents=True)
        (base / "task").mkdir()
        (base / "stat").write_text("7 (node) S " + "1 " * 49 + "\n")
        (base / "smaps_rollup").write_text("Rss: 3072 kB\nAnonymous: 256 kB\nSwap: 78848 kB\n")
        for status, expected in (("VmRSS: 3072 kB\nVmSwap: 24576 kB\n", 24832), ("VmRSS: 3072 kB\n", None)):
            (base / "status").write_text(status)
            values = dict(zip(judge.PROCESS_FIELDS, soak.read_sample_process(7, self.tmp / "proc")))
            self.assertEqual(values["anon_kb"], expected)

    def test_the_host_from_a_proc_of_the_test(self):
        proc, system = self.tmp / "proc", self.tmp / "sys"
        for path, text in {
                proc / "loadavg": "1.5 2 3 1/2 3\n", proc / "stat": "cpu  10 0 5 80 5 0 0 1 0 0\nctxt 5\n", proc / "meminfo": "MemTotal: 100 kB\nMemAvailable: 60 kB\nSUnreclaim: 7 kB\n",
                proc / "vmstat": "nr 1\noom_kill 3\n", proc / "pressure" / "cpu": "some avg10=0.00 avg60=0.00 avg300=0.00 total=12345\n",
                system / "class/thermal/thermal_zone0/temp": "51000\n", system / "class/thermal/thermal_zone1/temp": "62500\n",
                system / "devices/system/cpu/cpufreq/policy0/scaling_cur_freq": "2000000\n"}.items():
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text)
        host = soak.read_host(proc, system, self.tmp)
        self.assertEqual({k: host[k] for k in ("load", "cpu_total", "cpu_idle", "wait_us", "mem_avail_kb", "temp_c", "mhz", "oom")}, {
            "load": [1.5, 2.0, 3.0], "cpu_total": 101, "cpu_idle": 85, "wait_us": 12345, "mem_avail_kb": 60, "temp_c": 62.5, "mhz": [2000, 2000], "oom": 3})
        self.assertIsNotNone(host["shm_kb"])
        empty = soak.read_host(self.tmp / "none", self.tmp / "none", self.tmp / "none")
        self.assertEqual({v for v in empty.values()}, {None})


class Hub:
    """The clock of a run and the master of its fake processes. Time goes on in wait(), and by no more than soak.py asked for."""

    def __init__(self, path, period, wall_jump=None):
        self.now, self.period, self.next_tick = 1000.0, period, 1000.0 + period
        self.wall_jump = wall_jump or (lambda now: 0.0)
        self.server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.server.bind(str(path))
        self.server.listen(16)
        self.server.settimeout(60)                                   # against a hang of the test; no result depends on it
        self.processes = []
        self.run, self.deaf, self.stop_at = None, (), None

    def mono(self):
        return self.now

    def wall(self):
        return 1.8e9 + self.now + self.wall_jump(self.now)

    def accept(self, count):
        for _ in range(count):
            connection, _ = self.server.accept()
            connection.settimeout(60)
            lines = connection.makefile("r")
            hello = json.loads(lines.readline())
            self.processes.append((hello["pid"], connection, lines, hello["name"]))

    def await_exits(self):
        """soak.py is stopping: its seconds are not real ones, so wait for the kernel to end each process that will end now"""
        self.stop_at = self.now if self.stop_at is None else self.stop_at
        killed = self.now >= self.stop_at + self.run.stop_timeout_s
        for pid, _, _, name in self.processes:
            if killed or name not in self.deaf:
                self.dead(pid)

    @staticmethod
    def dead(pid):
        try:
            os.waitid(os.P_PID, pid, os.WEXITED | os.WNOWAIT)        # and leave the code to soak.py
        except ChildProcessError:                                    # soak.py has it already
            pass

    def wait(self, selector, timeout):
        if self.run.stopping:
            self.await_exits()
        self.now += timeout
        if self.now >= self.next_tick:
            tick = json.dumps({"m": self.now, "w": self.wall(), "dt": self.period}).encode() + b"\n"
            self.next_tick += self.period
            for process in list(self.processes):
                pid, connection, lines, _ = process
                try:
                    connection.sendall(tick)
                    alive = bool(lines.readline())
                except OSError:
                    alive = False
                if not alive:
                    self.dead(pid)
                    lines.close()
                    connection.close()
                    self.processes.remove(process)
        return selector.select(0)

    def close(self):
        for _, connection, lines, _ in self.processes:
            lines.close()
            connection.close()
        self.server.close()


@unittest.skipUnless(LINUX, "needs /proc")
class WholeRun(Temporary):
    PERIOD = 60.0

    def start(self, modes, hours, wall_jump=None, stop_after_h=None):
        """-> (the result of the report, the Run)"""
        template = Soak(3600)
        nodes = []
        for name, mode in dict(modes, probe={"mode": "probe", "line": template.probe[30]}).items():
            (self.tmp / (name + ".json")).write_text(json.dumps(dict(mode, name=name)))
            nodes.append((name, str(HERE / "fake_node.py"), name + ".json", mode.get("env", {})))
        limits = dict(template.limits, processes={})
        limits["process"].update(max_error_lines=None)
        hub = Hub(self.tmp / "hub", self.PERIOD, wall_jump)
        self.addCleanup(hub.close)
        run = soak.Run(nodes, limits, self.tmp / "out", hours * 3600.0, self.PERIOD, self.tmp, self.tmp, clock=hub, env=dict(os.environ, FAKE_HUB=str(self.tmp / "hub")))
        hub.run, hub.deaf = run, [n for n, m in modes.items() if m["mode"] == "deaf"]
        begin = run.start

        def start_and_accept(commands):
            begin(commands)
            hub.accept(len(commands))
            if stop_after_h:
                advance = hub.wait

                def wait(selector, timeout):
                    if hub.now > 1000 + stop_after_h * 3600:
                        run.stop_signal = signal.SIGINT
                    return advance(selector, timeout)
                hub.wait = wait
        run.start = start_and_accept
        run()
        return judge.report(run.out), run

    def reasons(self, result):
        return [(f["kind"], f["check"], f["subject"]) for f in result["failures"]]

    def test_healthy_processes_pass(self):
        result, run = self.start({"a": {"mode": "healthy", "env": {"FAKE_WORD": "alone"}}, "b": {"mode": "healthy"}}, 3)
        self.assertEqual((result["verdict"], result["failures"]), ("PASS", []))
        self.assertEqual(result["data"]["samples"], 181)
        self.assertEqual({n: r["status"] for n, r in result["processes"].items()}, dict.fromkeys(("a", "b", "probe", "soak.py"), "ran to the end"))
        self.assertGreater(result["processes"]["a"]["memory"]["start"], 1.0)
        for name, words in (("a", "started alone"), ("b", "started")):         # the variable of a line reaches its process, and no other
            self.assertEqual((run.out / "logs" / (name + ".head.log")).read_text(), "[INFO] [%s] %s\n" % (name, words))
        self.assertEqual([n["env"] for n in json.loads((run.out / "meta.json").read_text())["nodes"]], [{"FAKE_WORD": "alone"}, {}, {}])

    def test_a_leak_and_an_early_exit_are_found_and_the_others_run_on(self):
        result, run = self.start({"leaks": {"mode": "leak", "kb": 64}, "exits": {"mode": "exit", "at": 47, "code": 3}, "crashes": {"mode": "exit", "at": 100, "code": -11}, "healthy": {"mode": "healthy"}}, 3)
        self.assertEqual(result["verdict"], "FAIL")
        found = self.reasons(result)
        for expected in (("fault", "leak", "leaks"), ("fault", "exit", "exits"), ("fault", "exit", "crashes")):
            self.assertIn(expected, found)
        self.assertEqual({s for _, _, s in found}, {"leaks", "exits", "crashes"}, result["failures"])
        rows = result["processes"]
        self.assertEqual(rows["exits"]["status"], "exited at 0.78 h: exit code 3")
        self.assertIn("killed by signal 11", rows["crashes"]["status"])
        self.assertAlmostEqual(rows["leaks"]["memory"]["per_day"], 64 / 1024 * 1440, delta=9)      # 64 KiB a minute
        self.assertEqual(rows["healthy"]["status"], "ran to the end")
        self.assertTrue((run.out / "logs" / "exits.head.log").read_text().endswith("the last words"))
        logged = [e for e in judge.read_lines(run.out / "events.jsonl")[0] if e["e"] == "log"]
        self.assertEqual([e["name"] for e in logged], ["exits", "crashes"])

    def test_a_signal_ends_the_run_cleanly_with_a_report_that_says_incomplete(self):
        result, run = self.start({"a": {"mode": "healthy"}}, 48, stop_after_h=2)
        self.assertEqual(self.reasons(result), [("incomplete", "complete", "run")])
        self.assertIn("ended by signal 2 after 2.0 h of 2.0 d", result["failures"][0]["reason"])
        self.assertTrue(all(c.process.returncode == 0 for c in run.children))

    def test_a_process_that_does_not_stop_is_killed_and_named(self):
        result, run = self.start({"deaf": {"mode": "deaf"}, "a": {"mode": "healthy"}}, 1)
        self.assertEqual(self.reasons(result), [("fault", "exit", "deaf")])
        self.assertTrue(all(not c.running for c in run.children))

    def test_a_step_of_the_wall_clock_is_told_from_a_fault(self):
        result, _ = self.start({"a": {"mode": "healthy"}}, 2, wall_jump=lambda now: 100.0 if now > 1000 + 3600 else 0.0)
        self.assertEqual(self.reasons(result), [("host", "clock", "host")])


@unittest.skipUnless(LINUX, "needs /proc")
class CommandLine(Temporary):
    """The program itself, on the real clock: what it writes and returns, never how long it took"""

    def command(self, *modes, duration="1h", period="0.2s"):
        lines = []
        for name, script in modes:
            (self.tmp / (name + ".sh")).write_text(script)
            lines.append("%s sh %s.sh\n" % (name, name))
        (self.tmp / "nodes.txt").write_text("".join(lines))
        (self.tmp / "limits.json").write_text(json.dumps(OWN_LIMITS))
        return [sys.executable, str(HERE.parent / "soak.py"), "run", "--nodes", str(self.tmp / "nodes.txt"), "--limits", str(self.tmp / "limits.json"), "--out", str(self.tmp / "out"), "--duration", duration,
                "--period", period, "--root", str(self.tmp), "--cwd", str(self.tmp)]

    def until(self, condition):
        for _ in range(6000):                                        # against a hang of the test
            if condition():
                return
            time.sleep(0.01)
        self.fail("it did not happen")

    def samples(self):
        return len(judge.read_lines(self.tmp / "out" / "samples.jsonl")[0])

    def children(self):
        return [e["pid"] for e in judge.read_lines(self.tmp / "out" / "events.jsonl")[0] if e["e"] == "start"]

    def test_sigterm_stops_the_children_and_writes_the_report(self):
        run = subprocess.Popen(self.command(("a", "echo $SOAK_NODES $SOAK_PERIOD_S; exec sleep 1000"), ("b", "exec sleep 1000")), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
        self.until(lambda: self.samples() >= 3)
        run.send_signal(signal.SIGTERM)
        output, _ = run.communicate(timeout=60)
        self.assertEqual(run.returncode, 1, output)
        self.assertIn("RESULT soak: FAIL", output)
        self.assertIn("ended by signal 15", (self.tmp / "out" / "report.md").read_text())
        self.assertEqual((self.tmp / "out" / "logs" / "a.head.log").read_text(), "a,b 0.2\n")
        for pid in self.children():
            self.assertFalse(os.path.exists("/proc/%d" % pid))

    def test_when_soak_py_is_killed_the_children_end_and_the_data_gives_a_report(self):
        run = subprocess.Popen(self.command(("a", "exec sleep 1000"),), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.until(lambda: self.samples() >= 3)
        run.kill()
        run.wait()

        def gone(pid):                                               # in a container nobody may reap it: a zombie is dead too
            stat = judge.Path("/proc/%d/stat" % pid)
            try:
                return stat.read_text().rpartition(")")[2].split()[0] in "ZX"
            except OSError:
                return True
        self.until(lambda: all(gone(pid) for pid in self.children()))
        report = subprocess.run([sys.executable, str(HERE.parent / "soak.py"), "report", str(self.tmp / "out")], stdout=subprocess.PIPE, universal_newlines=True)
        self.assertEqual(report.returncode, 1)
        self.assertIn("the run has no end: soak.py is still running or died", (self.tmp / "out" / "report.md").read_text())

    def test_a_fault_of_the_runner_is_a_failed_run_and_not_a_refused_one(self):
        command = self.command(("a", "exec sleep 1000"))
        broken = "import sys; sys.path.insert(0, %r); import soak\ndef loop(self): raise OSError('boom')\nsoak.Run.loop = loop\nsys.exit(soak.main(sys.argv[1:]))" % str(HERE.parent)
        run = subprocess.run([sys.executable, "-c", broken] + command[2:], stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
        self.assertEqual(run.returncode, 1, run.stderr)
        self.assertIn("ended by a fault of soak.py: OSError('boom')", (self.tmp / "out" / "report.md").read_text())
        for pid in self.children():
            self.assertFalse(os.path.exists("/proc/%d" % pid))

    def test_a_refused_run_returns_2_and_starts_nothing(self):
        command = self.command(("a", "touch started"))
        (self.tmp / "out").mkdir()
        (self.tmp / "out" / "of_another_run").write_text("")
        refused = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
        self.assertEqual(refused.returncode, 2, refused.stderr)
        self.assertIn("is not empty", refused.stderr)
        self.assertFalse((self.tmp / "started").exists())


if __name__ == "__main__":
    unittest.main()
