#!/usr/bin/env python3
"""The runner and the report of the Autoware soak test: starts the nodes, samples them once a minute, and judges the data. Python 3.8, standard library.

    soak.py run --nodes <file> --limits <json> --out <dir> --duration 7d     starts the processes, samples, stops them, writes the report
    soak.py report <dir> [--limits <json>]                                   judges what is in <dir>; also while the run goes on

Exit code of both: 0 for a complete run with every limit met, 1 for any other verdict, 2 when the run was refused before a process started.

<nodes file>: `<name> <executable> <config path from the repository root>` a line, `#` starts a comment (the format of compare/autoware/hypha/nodes.txt).
After them a line may have `NAME=value` columns: variables of the environment of that process alone.
The executables are found on PATH, and run in --cwd (systems/autoware). Each gets SOAK_OUT (the absolute <dir>), SOAK_PERIOD_S (--period) and SOAK_NODES
(the names whose ~/state the probe watches, comma separated) in its environment: config/soak_probe.toml reads them. There is no supervisor and no
restart: a process that exits is recorded with its code and time and fails the run, and the others keep running. On Linux the children die with soak.py.

What <dir> holds (a week is bounded: see BoundedLog and judge.py):
  meta.json       the plan, the nodes, the host (kernel, page size, CPUs, boot id); limits.json: the copy of --limits
  samples.jsonl   one line a period: m (monotonic s), w (wall s), took (s the sample took), p.<name> (the PROCESS_FIELDS), h (the host: read_host)
  events.jsonl    start, exit, the first ERROR lines of each process, stop, end; without an `end` line the run is incomplete
  probe.jsonl     written by soak_probe, one line a period
  logs/<name>.*   stdout and stderr of a process: its first 256 KiB (.head.log) and its last 512 to 1024 KiB (.log.1, then .log)
  report.json, report.md
"""
import argparse
import ctypes
import json
import os
import re
import selectors
import shutil
import signal
import subprocess
import sys
import time
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / "compare" / "autoware"))
import judge  # noqa: E402
import sample  # noqa: E402

RUNNER = judge.RUNNER                                 # the name soak.py itself is sampled under
HEAD_BYTES = 256 * 1024
TAIL_BYTES = 512 * 1024
MAX_LOG_EVENTS = 20                                   # ERROR lines of one process that are copied into events.jsonl
MAX_LINE = 8 * 1024
MIN_FREE_BYTES = 200 * 1024 * 1024
TURN_S = 1.0                                          # the longest wait: an exit and a signal are seen within it
NAME = re.compile(r"[A-Za-z0-9_.-]+\Z")
VARIABLE = re.compile(r"[A-Za-z_][A-Za-z0-9_]*=")
LEVEL = re.compile(rb"\[(?:\x1b\[[0-9;]*m)?(WARN|ERROR|FATAL)\b")      # of a Hypha log line, coloured or not
UNITS = {"s": 1, "m": 60, "h": 3600, "d": 86400}


class Refused(Exception):
    """The run cannot start, or could not give a verdict."""


def warn(text):
    """To standard error, which may be the terminal of a session that ended days ago"""
    try:
        print("soak: " + text, file=sys.stderr, flush=True)
    except (OSError, ValueError):
        pass


def duration(text):
    """`90`, `90s`, `10m`, `1h`, `7d` -> seconds"""
    match = re.match(r"(\d+(?:\.\d+)?)([smhd]?)\Z", text)
    if not match or float(match.group(1)) <= 0:
        raise argparse.ArgumentTypeError("a duration is a positive number with s, m, h or d, not %r" % text)
    return float(match.group(1)) * UNITS[match.group(2) or "s"]


def read_nodes(path):
    """-> [(name, executable, config, variables)]; a line that does not fit is refused: a node that is not started is a hole in the soak"""
    nodes = []
    for number, line in enumerate(Path(path).read_text().splitlines(), 1):
        fields = line.split("#", 1)[0].split()
        if not fields:
            continue
        if len(fields) < 3 or not NAME.match(fields[0]) or not all(VARIABLE.match(f) for f in fields[3:]):
            raise Refused("%s:%d: not `<name> <executable> <config> [NAME=value ...]`: %s" % (path, number, line))
        if fields[0] == RUNNER or fields[0] in [n[0] for n in nodes]:
            raise Refused("%s:%d: the name %s is taken" % (path, number, fields[0]))
        nodes.append((*fields[:3], dict(f.split("=", 1) for f in fields[3:])))
    if not nodes:
        raise Refused("%s lists no process" % path)
    return nodes


# ---- /proc and /sys --------------------------------------------------------------------------------------------------------------------------------

def read_sample_process(pid, proc="/proc"):
    """The PROCESS_FIELDS of judge.py, in their order: sample.py's reading, and what it does not read: the start time (a pid that was used
    again has another one), the peak RSS, the number of open files and the private memory. null where a file is not readable."""
    base = Path(proc) / str(pid)
    values = sample.read_process(pid, proc)
    start = fds = None
    try:
        start = int((sample._read(base / "stat") or "").rpartition(")")[2].split()[19])
    except (IndexError, ValueError):
        pass
    try:
        fds = len(os.listdir(str(base / "fd")))
    except OSError:
        pass
    status = sample._keyvalue(sample._read(base / "status") or "", ":")
    memory = sample._keyvalue(sample._read(base / "smaps_rollup") or "", ":")
    # not `Swap` of smaps_rollup: it also counts the shared memory of the bus that was swapped out, in each process that maps it
    anon = memory["Anonymous"] + status["VmSwap"] if "Anonymous" in memory and "VmSwap" in status else None
    values.update(start=start, fds=fds, hwm_kb=status.get("VmHWM"), anon_kb=anon)
    return [values[field] for field in judge.PROCESS_FIELDS]


def read_host(proc="/proc", sys_dir="/sys", shm="/dev/shm"):
    """What tells a busy or changed host from a fault of a node"""
    container = sample.read_container(Path(sys_dir) / "fs" / "cgroup", proc, (shm,))
    memory = sample._keyvalue(sample._read(Path(proc) / "meminfo") or "", ":")
    cpu = []
    for line in (sample._read(Path(proc) / "stat") or "").splitlines()[:1]:
        cpu = [int(v) for v in line.split()[1:] if v.isdigit()]
    temperatures = [sample._int((sample._read(p) or "").strip()) for p in Path(sys_dir).glob("class/thermal/thermal_zone*/temp")]
    temperatures = [t / 1000.0 for t in temperatures if t is not None]
    frequencies = [sample._int((sample._read(p) or "").strip()) for p in Path(sys_dir).glob("devices/system/cpu/cpufreq/policy*/scaling_cur_freq")]
    frequencies = [f // 1000 for f in frequencies if f is not None]
    pressure = re.search(r"some .*total=(\d+)", sample._read(Path(proc) / "pressure" / "cpu") or "")
    return {
        "load": container["loadavg"],
        "cpu_total": container["cpu_total_ticks"], "cpu_idle": sum(cpu[3:5]) if len(cpu) >= 5 else None, "steal": container["cpu_steal_ticks"],
        "wait_us": int(pressure.group(1)) if pressure else None,       # PSI: the time that some task waited for a CPU
        "mem_avail_kb": memory.get("MemAvailable"), "slab_kb": memory.get("SUnreclaim"),
        "shm_kb": container["shm"].get(str(shm), {}).get("used_kb"),
        "temp_c": max(temperatures) if temperatures else None,
        "mhz": [min(frequencies), max(frequencies)] if frequencies else None,
        "oom": sample._keyvalue(sample._read(Path(proc) / "vmstat") or "").get("oom_kill"),
    }


def host_facts(proc="/proc"):
    uname = os.uname()
    text = sample._read(Path(proc) / "cpuinfo") or ""
    model = re.search(r"^(?:model name|Model|Hardware)\s*:\s*(.+)$", text, re.M)
    part = re.search(r"^CPU part\s*:\s*(\S+)$", text, re.M)          # what arm64 has in place of a model name
    return {
        "node": uname.nodename, "kernel": "%s %s %s" % (uname.sysname, uname.release, uname.version), "machine": uname.machine,
        "cpus": os.cpu_count(), "cpu_model": model.group(1).strip() if model else None, "cpu_part": part.group(1) if part else None,
        "page_size": os.sysconf("SC_PAGE_SIZE"), "clk_tck": os.sysconf("SC_CLK_TCK"),
        "mem_total_kb": sample._keyvalue(sample._read(Path(proc) / "meminfo") or "", ":").get("MemTotal"),
        "boot_id": (sample._read(Path(proc) / "sys" / "kernel" / "random" / "boot_id") or "").strip() or None,
        "python": sys.version.split()[0],
    }


# ---- the run --------------------------------------------------------------------------------------------------------------------------------------

class Clock:
    """The time of a run; a test gives its own, so that a week passes in a second."""

    wall = staticmethod(time.time)
    mono = staticmethod(time.monotonic)

    @staticmethod
    def wait(selector, timeout):
        return selector.select(timeout)


class BoundedLog:
    """The output of one process: the first HEAD_BYTES, and the last TAIL_BYTES to 2 * TAIL_BYTES. Counts the lines at WARN and at ERROR."""

    def __init__(self, directory, name, on_error):
        self.head = open(str(directory / (name + ".head.log")), "wb", buffering=0)
        self.tail_path = directory / (name + ".log")
        self.tail = open(str(self.tail_path), "wb", buffering=0)
        self.head_left, self.tail_size = HEAD_BYTES, 0
        self.partial = b""
        self.warnings = self.errors = 0
        self.on_error = on_error

    def write(self, data):
        self._count(data)
        first, rest = data[:self.head_left], data[self.head_left:]
        if first:
            self.head.write(first)
            self.head_left -= len(first)
        for at in range(0, len(rest), TAIL_BYTES):
            piece = rest[at:at + TAIL_BYTES]
            if self.tail_size + len(piece) > TAIL_BYTES:
                self.tail.close()
                os.replace(str(self.tail_path), str(self.tail_path) + ".1")
                self.tail = open(str(self.tail_path), "wb", buffering=0)
                self.tail_size = 0
            self.tail.write(piece)
            self.tail_size += len(piece)

    def _count(self, data):
        lines = (self.partial + data).split(b"\n")
        self.partial = lines.pop()[-MAX_LINE:]                       # a line without an end must not grow
        for line in lines:
            level = LEVEL.search(line, 0, 200)
            if level and level.group(1) == b"WARN":
                self.warnings += 1
            elif level:
                self.errors += 1
                self.on_error(line)

    def close(self):
        if self.partial:                                             # the last words of a crash may have no newline
            self._count(b"\n")
        self.head.close()
        self.tail.close()


def die_with_parent(parent):
    """In the child, before exec: SIGTERM when soak.py dies, however it dies (Linux). Without it an orphan would keep the bus busy for the next run."""
    if not sys.platform.startswith("linux"):
        return None
    prctl = ctypes.CDLL(None, use_errno=True).prctl

    def setup():
        prctl(1, signal.SIGTERM, 0, 0, 0)                            # PR_SET_PDEATHSIG
        if os.getppid() != parent:
            os._exit(1)
    return setup


class Child:
    def __init__(self, name, command, log_dir, on_error, **popen):
        self.name = name
        self.log = BoundedLog(log_dir, name, on_error)
        self.errors_logged = 0
        self.running = True
        self.process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, bufsize=0,
                                        start_new_session=True, **popen)     # its own session: Ctrl-C reaches soak.py alone, which stops it
        os.set_blocking(self.process.stdout.fileno(), False)


class Run:
    """One run: start, sample, stop. `clock`, `read_process` and `read_host` are parameters for the tests."""

    def __init__(self, nodes, limits, out, planned_s, period_s, cwd, root, clock=Clock, read_process=read_sample_process, read_host_=read_host,
                 stop_timeout_s=30.0, env=None):
        self.nodes, self.limits, self.out = nodes, limits, Path(out).resolve()
        self.planned_s, self.period_s, self.stop_timeout_s = planned_s, period_s, stop_timeout_s
        self.cwd, self.root, self.clock = Path(cwd), Path(root), clock
        self.read_process, self.read_host = read_process, read_host_
        self.env = dict(os.environ if env is None else env)
        self.children = []
        self.selector = selectors.DefaultSelector()
        self.stop_signal = None
        self.stopping = False
        self.write_errors = 0

    # -- what is written --

    def _append(self, name, record):
        """One line, on the disk when this returns: a board that resets keeps what was written. A full disk leaves a hole, which the report finds."""
        try:
            with open(str(self.out / name), "a") as out:
                out.write(json.dumps(record, separators=(",", ":")) + "\n")
                out.flush()
                os.fsync(out.fileno())
        except OSError as error:
            self.write_errors += 1
            warn("%s: %s" % (name, error))

    def _event(self, kind, **fields):
        self._append("events.jsonl", dict(m=round(self.clock.mono(), 3), w=round(self.clock.wall(), 3), e=kind, **fields))

    def _on_error(self, name):
        def record(line):
            child = next((c for c in self.children if c.name == name), None)
            if child is None or child.errors_logged < MAX_LOG_EVENTS:
                if child is not None:
                    child.errors_logged += 1
                self._event("log", name=name, line=line[:300].decode("utf-8", "replace"))
        return record

    # -- the steps of a run --

    def prepare(self):
        """Refuse what would only show after a week"""
        commands = []
        for name, executable, config, variables in self.nodes:
            path = shutil.which(executable, path=self.env.get("PATH"))
            if path is None:
                raise Refused("%s: no executable %s on PATH" % (name, executable))
            if not (self.root / config).is_file():
                raise Refused("%s: no config %s" % (name, self.root / config))
            commands.append((name, [os.path.abspath(path), str(self.root / config)], variables))
        judge.check_limits(self.limits, [n[0] for n in self.nodes])
        own = dict(zip(judge.PROCESS_FIELDS, self.read_process(os.getpid())))
        missing = [f for f in judge.REQUIRED_FIELDS if own.get(f) is None]
        if missing:
            raise Refused("this host does not give %s of a process (/proc/<pid>/smaps_rollup, status, stat, fd): memory could not be judged" % ", ".join(missing))
        if self.out.exists() and any(self.out.iterdir()):
            raise Refused("%s is not empty: one directory holds one run" % self.out)
        (self.out / "logs").mkdir(parents=True, exist_ok=True)
        if shutil.disk_usage(str(self.out)).free < MIN_FREE_BYTES:
            raise Refused("less than %d MiB free in %s" % (MIN_FREE_BYTES // 2**20, self.out))
        return commands

    def start(self, commands):
        watched = [n for n, _, _, _ in self.nodes if judge.process_limits(self.limits, n)["watch_state"]]
        self.env.update(SOAK_OUT=str(self.out), SOAK_NODES=",".join(watched), SOAK_PERIOD_S="%g" % self.period_s)
        self.began = self.clock.mono()
        meta = {
            "format": judge.FORMAT, "began_m": self.began, "began_w": self.clock.wall(), "planned_s": self.planned_s, "period_s": self.period_s,
            "nodes": [{"name": n, "command": c, "env": v} for n, c, v in commands], "watched": watched, "process_fields": judge.PROCESS_FIELDS,
            "host": host_facts(), "env": {k: v for k, v in sorted(self.env.items()) if k.startswith("HYPHA_")},
        }
        (self.out / "limits.json").write_text(json.dumps(self.limits, indent=2) + "\n")
        (self.out / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")
        setup = die_with_parent(os.getpid())
        for name, command, variables in commands:
            if self.stop_signal:
                break
            try:
                child = Child(name, command, self.out / "logs", self._on_error(name), cwd=str(self.cwd), env=dict(self.env, **variables), preexec_fn=setup)
            except OSError as error:                                 # not an executable for this machine, a missing directory
                self._event("exit", name=name, code=None, why=str(error))
                continue
            self.children.append(child)
            self.selector.register(child.process.stdout, selectors.EVENT_READ, child)
            self._event("start", name=name, pid=child.process.pid)

    def _drain(self, child, everything=False):
        """Read what the process wrote; at most 1 MiB in a turn, so that a flood of one does not starve the others"""
        for _ in range(16 if not everything else 1024):
            try:
                data = child.process.stdout.read(65536)
            except OSError:
                data = b""
            if data is None:                                         # nothing now
                return
            if not data:                                             # closed
                self._close(child)
                return
            try:
                child.log.write(data)
            except OSError as error:
                self.write_errors += 1
                warn("log of %s: %s" % (child.name, error))

    def _close(self, child):
        if not child.process.stdout.closed:
            self.selector.unregister(child.process.stdout)
            child.process.stdout.close()
            child.log.close()

    def _reap(self):
        for child in self.children:
            if child.running and child.process.poll() is not None:
                child.running = False
                if not child.process.stdout.closed:
                    self._drain(child, everything=True)
                    self._close(child)
                self._event("exit", name=child.name, code=child.process.returncode, stopping=self.stopping)

    def turn(self, timeout):
        for key, _ in self.clock.wait(self.selector, max(0.0, min(timeout, TURN_S))):
            self._drain(key.data)
        self._reap()

    def take_sample(self):
        began, wall = self.clock.mono(), self.clock.wall()
        record = {"m": round(began, 3), "w": round(wall, 3), "p": {}, "h": {}}
        try:
            for child in self.children:
                if child.running:
                    record["p"][child.name] = self.read_process(child.process.pid) + [child.log.errors, child.log.warnings]
            record["p"][RUNNER] = self.read_process(os.getpid()) + [0, 0]
            record["h"] = self.read_host()
        except Exception as error:                                   # a file of an unknown shape must not end a week: the hole shows in the report
            record["fault"] = repr(error)[:200]
            warn("sample: %r" % (error,))
        record["took"] = round(self.clock.mono() - began, 3)
        self._append("samples.jsonl", record)

    def loop(self):
        due, end = self.began, self.began + self.planned_s
        while not self.stop_signal:
            now = self.clock.mono()
            if now >= due or now >= end:
                self.take_sample()
                due += self.period_s
                if due <= self.clock.mono():                         # fell behind (a stopped machine): the hole shows, and there is no burst
                    due = self.clock.mono() + self.period_s
            if now >= end:
                return "duration"
            self.turn(min(due, end) - self.clock.mono())
        return "signal %d" % self.stop_signal

    def stop(self, why):
        """SIGTERM to all, the last started first (the probe is best last in the list: it then does not take the end of the others for silence)"""
        self.stopping = True
        self._event("stop", why=why)
        for child in reversed(self.children):
            if child.running:
                child.process.terminate()
        deadline = self.clock.mono() + self.stop_timeout_s
        while any(c.running for c in self.children) and self.clock.mono() < deadline:
            self.turn(deadline - self.clock.mono())
        for child in self.children:
            if child.running:
                self._event("hung", name=child.name, timeout_s=self.stop_timeout_s)
                child.process.kill()
        deadline = self.clock.mono() + 10
        while any(c.running for c in self.children) and self.clock.mono() < deadline:
            self.turn(deadline - self.clock.mono())
        self._event("end", why=why, write_errors=self.write_errors)

    def __call__(self):
        commands = self.prepare()
        try:
            self.start(commands)
            why = self.loop()
        except Exception as error:                                   # the children must not outlive a fault of the runner; the report says incomplete
            why = "a fault of soak.py: %r" % (error,)
            warn(traceback.format_exc())
        self.stop(why)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    run = commands.add_parser("run", help="start the nodes, sample them, judge")
    run.add_argument("--nodes", required=True, type=Path)
    run.add_argument("--limits", required=True, type=Path)
    run.add_argument("--out", required=True, type=Path, help="a new or empty directory")
    run.add_argument("--duration", required=True, type=duration, help="such as 1h or 7d")
    run.add_argument("--period", type=duration, default=60.0, help="between two samples, default 1m")
    run.add_argument("--root", type=Path, default=ROOT, help="what the config paths of --nodes start from (default: this repository)")
    run.add_argument("--cwd", type=Path, help="where the nodes run (default: <root>/systems/autoware)")
    report = commands.add_parser("report", help="judge the data of a run")
    report.add_argument("dir", type=Path)
    report.add_argument("--limits", type=Path, help="judge with these limits, not with the run's own")
    args = parser.parse_args(argv)
    try:
        if args.command == "run":
            limits = judge.read_limits(args.limits)
            the_run = Run(read_nodes(args.nodes), limits, args.out, args.duration, args.period, args.cwd or args.root / "systems" / "autoware", args.root)
            for number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                if signal.getsignal(number) != signal.SIG_IGN:       # under nohup the end of the session does not end the run
                    signal.signal(number, lambda signum, _frame: setattr(the_run, "stop_signal", signum))
            the_run()
            result = judge.report(args.out)
        else:
            if not args.dir.is_dir():
                raise Refused("no directory %s" % args.dir)
            result = judge.report(args.dir, judge.read_limits(args.limits) if args.limits else None)
    except (Refused, judge.BadLimits, OSError) as error:
        warn(str(error))
        return 2
    print("RESULT soak: %s (%d reasons, %s)" % (result["verdict"], len(result["failures"]), (args.out if args.command == "run" else args.dir) / "report.md"))
    return 0 if result["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
