"""Soak data made up for the tests: a healthy, noisy run, in the files that soak.py and soak_probe write, to be spoilt by a test in one way."""
import json
import math
import random
import sys
from pathlib import Path

MONITOR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(MONITOR))
import judge  # noqa: E402

LIMITS = MONITOR / "config" / "limits.json"
DAY = 86400.0
HOUR = 3600.0
NODES = {"crop_box_filter": (40.0, 9.0), "ground_filter": (155.0, 7.0), "multi_object_tracker": (62.0, 6.0), "ekf_localizer": (24.0, 4.0), "soak_probe": (18.0, 1.5)}   # PSS MiB, CPU %
C = judge.COLUMN


class Soak:
    """`samples`, `probe` and `events` are the lines, as objects: change them, then write()"""

    def __init__(self, length_s, period_s=60.0, seed=1):
        rng = random.Random(seed)
        self.limits = json.loads(LIMITS.read_text())
        self.began, self.wall, self.length = 5000.0, 1.8e9, float(length_s)
        self.meta = {
            "format": judge.FORMAT, "began_m": self.began, "began_w": self.wall, "planned_s": self.length, "period_s": period_s,
            "nodes": [{"name": n, "command": [n]} for n in NODES], "watched": list(NODES), "process_fields": judge.PROCESS_FIELDS,
            "host": {"kernel": "Linux 6.6", "cpus": 16, "page_size": 4096, "clk_tck": 100}, "env": {},
        }
        self.samples, self.probe = [], []
        self.end = self.began + self.length
        count = int(length_s / period_s) + 1
        ticks = {n: 0.0 for n in list(NODES) + [judge.RUNNER]}
        walk = {n: 0.0 for n in ticks}
        for i in range(count):
            m = self.began + i * period_s + (0.02 if i else 0.0)
            day = math.sin(2 * math.pi * i * period_s / DAY)                       # the room is warmer in the afternoon
            row = {}
            for k, name in enumerate(ticks):
                pss, cpu = NODES.get(name, (14.0, 0.3))
                walk[name] = 0.98 * walk[name] + rng.gauss(0, 0.02)
                settled = 1.0 - math.exp(-i * period_s / 120.0)                    # the start: pools are filled, pages are touched
                kb = int((pss * (0.8 + 0.2 * settled) + walk[name] + 0.1 * day + rng.gauss(0, 0.05)) * 1024)
                ticks[name] += max(0.0, cpu * (1 + 0.03 * day) + rng.gauss(0, 0.15 * cpu)) * period_s
                row[name] = [100 + k, 777 + k, int(ticks[name] * 0.8), int(ticks[name] * 0.2), 4, 20 + rng.choice((0, 0, 0, 1)), kb + 9000, kb, kb - 3000, 2000, kb + 12000, kb - 5000, 0, 0]
            total = int(16 * 100 * i * period_s)
            host = {"load": [2.0 + rng.random(), 2.0, 2.0], "cpu_total": total, "cpu_idle": int(total * 0.85), "steal": 0, "wait_us": 1000 * i, "mem_avail_kb": 12_000_000,
                    "slab_kb": 50_000, "shm_kb": 90_000 + rng.randrange(0, 64), "temp_c": 55.0 + 5 * day, "mhz": [2000, 2000], "oom": 0}
            self.samples.append({"m": round(m, 3), "w": round(m - self.began + self.wall + 2e-5 * i, 3), "took": 0.05, "p": row, "h": host})
        for i in range(1, count):
            m, dt = self.began + 1.0 + i * period_s, period_s
            if m > self.end:
                m, dt = self.end + 0.1, period_s - 0.9
            fast, slow = int(dt * 50), int(dt * 10)
            jitter = 1 + 0.1 * rng.random()
            outputs = {}
            for topic, own in self.limits["outputs"].items():
                rate = fast if own["min_rate_hz"] > 40 else slow
                delay, p50 = (170.0, 11.0) if rate == slow else (0.0, 0.4)          # the simulator sends a cloud 170 ms after its stamp
                if own["min_rate_hz"] == 90.0:
                    rate = 2 * fast
                outputs[topic] = [rate + rng.choice((0, 0, 1, -1)), round(dt / rate * (1.2 + rng.random()), 3), 0] + [delay + p50 * k * jitter for k in (1.0, 1.2, 1.6, 3.0)] + [0]
            self.probe.append({
                "m": round(m, 3), "w": round(m - self.began + self.wall, 3), "dt": dt, "late": 0.2, "o": outputs, "s": {n: [int(dt), 0, 0, 3, 0, 0, 0, 0] for n in NODES},
                "pose": {"n": fast, "un": 0, "bad": 0, "xy": [0.03, 0.08, 0.12 + 0.05 * rng.random()], "yaw": [0.1, 0.3, 0.5], "z": 0.1},
                "tracks": {"f": slow, "un": 0, "bad": 0, "vehicle": [4 * slow, rng.randrange(0, slow // 6)], "bicycle": [slow, 0],
                           "pedestrian": [2 * slow, rng.randrange(0, slow // 8)], "extra": rng.randrange(0, slow), "switch": rng.randrange(0, slow // 10), "e": [1.1, 2.3 + 0.2 * rng.random(), 3.0]}})
        self.events = [dict(m=self.began + 0.01 * k, w=self.wall, e="start", name=n, pid=100 + k) for k, n in enumerate(NODES)]
        self.events += [dict(m=self.end + 0.05, w=self.wall, e="stop", why="duration")]
        self.events += [dict(m=self.end + 0.2, w=self.wall, e="exit", name=n, code=0, stopping=True) for n in NODES]
        self.events += [dict(m=self.end + 0.3, w=self.wall, e="end", why="duration", write_errors=0)]

    def hours(self, line):
        return (line["m"] - self.began) / HOUR

    def add(self, name, field, amount):
        """Adds amount(hours) to a field of a process in every sample"""
        for s in self.samples:
            if name in s["p"]:
                s["p"][name][C[field]] += int(amount(self.hours(s)))

    def cut(self, after_h):
        """The power went after that time: no line of any file from then on"""
        for lines in (self.samples, self.probe, self.events):
            lines[:] = [line for line in lines if self.hours(line) <= after_h]

    def write(self, directory):
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        (directory / "meta.json").write_text(json.dumps(self.meta))
        (directory / "limits.json").write_text(json.dumps(self.limits))
        for name, lines in (("samples", self.samples), ("probe", self.probe), ("events", self.events)):
            (directory / (name + ".jsonl")).write_text("".join(json.dumps(line, separators=(",", ":")) + "\n" for line in lines))
        return directory
