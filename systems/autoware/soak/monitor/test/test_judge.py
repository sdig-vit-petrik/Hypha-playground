"""Tests of judge.py on made-up data: each fault must fail the run for its own reason, and a healthy week must pass.

    python3 -m unittest discover -s systems/autoware/soak/monitor/test
"""
import json
import math
import random
import shutil
import tempfile
import unittest
from pathlib import Path

from synthetic import C, LIMITS, NODES, Soak, judge

TRACKER = "multi_object_tracker"
EKF = "ekf_localizer"
GROUND_FILTER = "ground_filter"
TRACKS = "/perception/object_recognition/tracking/objects"
POSE = "/localization/kinematic_state"
STATE = {name: at for at, name in enumerate(judge.STATE_FIELDS)}
OUTPUT = {name: at for at, name in enumerate(judge.OUTPUT_FIELDS)}


class Base(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.tmp, ignore_errors=True)

    def judge(self, soak, tamper=None):
        directory = soak.write(self.tmp / "run")
        if tamper:
            tamper(directory)
        result = judge.report(directory)
        self.assertEqual(json.loads((directory / "report.json").read_text())["verdict"], result["verdict"])
        text = (directory / "report.md").read_text()
        self.assertTrue(text.startswith("# Soak: " + result["verdict"]), text[:80])
        for failure in result["failures"]:
            self.assertIn(" ".join(failure["reason"].split()), text)
        return result

    def assert_fails(self, result, *expected):
        """Exactly the reasons (kind, check, subject, part of the text), in any order: a fault must not hide behind another one"""
        self.assertEqual(result["verdict"], "FAIL")
        found = [(f["kind"], f["check"], f["subject"]) for f in result["failures"]]
        self.assertEqual(sorted(found), sorted(e[:3] for e in expected), result["failures"])
        for kind, check, subject, text in expected:
            self.assertTrue(any(text in f["reason"] for f in result["failures"] if (f["kind"], f["check"], f["subject"]) == (kind, check, subject)),
                            "%r is not in %s" % (text, result["failures"]))


class Healthy(Base):
    def test_a_noisy_week_and_short_runs_pass(self):
        for length, period, seed in ((7 * 86400, 60, 1), (7 * 86400, 600, 2), (86400, 60, 3), (3600, 60, 4), (3600, 60, 5), (3600, 60, 6), (7200, 60, 7)):
            with self.subTest(length=length, period=period, seed=seed):
                result = self.judge(Soak(length, period, seed))
                self.assertEqual((result["verdict"], result["failures"]), ("PASS", []))
                self.assertTrue(result["complete"])
                self.assertFalse(result["calibrated"])

    def test_the_report_says_what_leak_a_short_run_cannot_see(self):
        seen = {length: self.judge(Soak(length, period))["processes"][TRACKER]["memory"]["visible_mib_per_day"] for length, period in ((3600, 60), (86400, 60), (7 * 86400, 600))}
        self.assertGreater(seen[3600], 20.0)
        self.assertGreater(seen[86400], 0.9)
        self.assertEqual(seen[7 * 86400], 0.25)

    def test_the_text_warns_of_uncalibrated_limits_and_lists_what_is_switched_off(self):
        soak = Soak(3600)
        soak.limits["outputs"][POSE]["max_p99_ms"] = None
        soak.limits["processes"]["soak_probe"] = {"watch_state": False}
        soak.limits["tracks"] = None
        result = self.judge(soak)
        self.assertEqual(result["verdict"], "PASS")
        self.assertEqual(result["switched_off"], ["soak_probe.watch_state", POSE + " max_p99_ms", "tracks"])
        text = (self.tmp / "run" / "report.md").read_text()
        self.assertIn("NOT calibrated", text)
        self.assertIn("switch off: soak_probe.watch_state", text)


class Memory(Base):
    def test_a_slow_leak(self):
        for per_day in (0.4, 2.0, 30.0):
            with self.subTest(per_day=per_day):
                soak = Soak(7 * 86400, 600)
                soak.add(TRACKER, "anon_kb", lambda h, r=per_day: r * h / 24 * 1024)
                result = self.judge(soak)
                self.assert_fails(result, ("fault", "leak", TRACKER, "MiB a day (limit 0.25)"))
                self.assertAlmostEqual(result["processes"][TRACKER]["memory"]["per_day"], per_day, delta=0.1)

    def test_a_leak_in_lumps_and_one_that_begins_late(self):
        cases = {"lumps": lambda h: 1024 * (h // 24), "late": lambda h: max(0.0, h - 5 * 24) / 24 * 1.6 * 1024}
        for name, amount in cases.items():
            with self.subTest(name):
                soak = Soak(7 * 86400, 600)
                soak.add(TRACKER, "anon_kb", amount)
                self.assert_fails(self.judge(soak), ("fault", "leak", TRACKER, "in the last third" if name == "late" else "grows by"))

    def test_the_grid_of_the_ground_filter_may_fill_and_a_leak_beside_it_is_found(self):
        def fills(hours):                                            # as measured: 0.9 MiB more each time the running time doubles
            return 0.9 * 1024 * math.log2(1 + 60 * hours)
        for length, period in ((3600, 60), (36000, 60), (7 * 86400, 600)):
            with self.subTest(length=length):
                soak = Soak(length, period)
                soak.add(GROUND_FILTER, "anon_kb", fills)
                self.assertEqual(self.judge(soak)["failures"], [])
        soak = Soak(7 * 86400, 600)
        soak.add(GROUND_FILTER, "anon_kb", lambda h: fills(h) + 2 * 1024 * h / 24)
        self.assert_fails(self.judge(soak), ("fault", "leak", GROUND_FILTER, "MiB a day"))

    def test_a_fast_leak_in_an_hour(self):
        soak = Soak(3600)
        soak.add(TRACKER, "anon_kb", lambda h: 3 * 1024 * h)
        self.assert_fails(self.judge(soak), ("fault", "leak", TRACKER, "MiB a day"))

    def test_a_step_that_stays_is_a_step_and_not_a_leak(self):
        for at_h in (30, 84, 160):
            with self.subTest(at_h=at_h):
                soak = Soak(7 * 86400, 600)
                soak.add(TRACKER, "anon_kb", lambda h, a=at_h: 6 * 1024 if h > a else 0)
                result = self.judge(soak)
                self.assert_fails(result, ("fault", "memory step", TRACKER, "stepped up by"))
                self.assertIn("and stayed", result["failures"][0]["reason"])
                self.assertAlmostEqual(result["failures"][0]["at_h"], at_h, delta=2.0)

    def test_a_rise_that_goes_back(self):
        soak = Soak(7 * 86400, 600)
        soak.add(TRACKER, "anon_kb", lambda h: 200 * 1024 if 50 < h < 56 else 0)
        self.assert_fails(self.judge(soak), ("fault", "memory step", TRACKER, "and fell back"))

    def test_memory_that_follows_the_round_of_the_city_is_no_leak(self):
        by_minute = (16, 16, 12, 12, 14, 16, 16, 12, 12, 14)          # MiB, as measured: the clustering, in each minute of a round
        for length, period in ((3600, 60), (8 * 3600, 60), (86400, 60), (7 * 86400, 600)):
            for shift in range(0, 10, 3):
                with self.subTest(length=length, shift=shift):
                    soak = Soak(length, period)
                    soak.add(TRACKER, "anon_kb", lambda h, s=shift: 1024 * by_minute[int(h * 60 + s) % 10])
                    self.assertEqual([f for f in self.judge(soak)["failures"] if f["check"] == "leak"], [])
        soak = Soak(8 * 3600)
        soak.add(TRACKER, "anon_kb", lambda h: 1024 * (by_minute[int(h * 60) % 10] + 8 * h / 24))
        self.assertIn(("fault", "leak", TRACKER), [(f["kind"], f["check"], f["subject"]) for f in self.judge(soak)["failures"]])

    def test_a_small_step_passes(self):
        soak = Soak(7 * 86400, 600)
        soak.add(TRACKER, "anon_kb", lambda h: 2 * 1024 if h > 80 else 0)
        self.assertEqual(self.judge(soak)["failures"], [])

    def test_another_process_that_maps_the_same_library_moves_nothing(self):
        soak = Soak(3600)
        soak.add(judge.RUNNER, "pss_kb", lambda h: 6 * 1024 if h > 0.5 else 0)     # a python elsewhere ended: its share of the pages is ours now
        self.assertEqual(self.judge(soak)["failures"], [])

    def test_the_shared_memory_of_nobody(self):
        soak = Soak(7 * 86400, 600)
        for s in soak.samples:
            s["h"]["shm_kb"] += int(soak.hours(s) * 100)
        self.assert_fails(self.judge(soak), ("fault", "leak", "/dev/shm", "MiB a day"))

    def test_threads_and_open_files(self):
        soak = Soak(86400)
        soak.add(EKF, "threads", lambda h: h / 4)
        soak.add(EKF, "fds", lambda h: h)
        self.assert_fails(self.judge(soak), ("fault", "threads", EKF, "threads grew from"), ("fault", "open files", EKF, "open files grew from"))


class Process(Base):
    def leave(self, soak, name, after_h, code, warm=False):
        for s in soak.samples:
            if soak.hours(s) > after_h:
                s["p"].pop(name)
        soak.events = [e for e in soak.events if not (e["e"] == "exit" and e["name"] == name)]
        soak.events.append(dict(m=soak.began + after_h * 3600 + 1, w=0, e="exit", name=name, code=code, stopping=False))
        for p in soak.probe:
            if soak.hours(p) > after_h + 0.05:
                p["s"][name][0] = 0

    def test_a_crash_and_an_exit_with_its_code_and_time(self):
        for code, text in ((-11, "killed by signal 11"), (-9, "SIGKILL, which soak.py did not send"), (0, "exit code 0"), (78, "exit code 78")):
            with self.subTest(code=code):
                soak = Soak(86400)
                self.leave(soak, TRACKER, 9.5, code)
                result = self.judge(soak)
                self.assert_fails(result, ("fault", "exit", TRACKER, text), ("fault", "state", TRACKER, "no ~/state"))
                self.assertIn("exited at 9.50 h", result["failures"][0]["reason"])

    def test_a_crash_in_the_warm_up_counts(self):
        soak = Soak(3600)
        self.leave(soak, TRACKER, 0.05, 70)
        self.assertIn(("fault", "exit", TRACKER), [(f["kind"], f["check"], f["subject"]) for f in self.judge(soak)["failures"]])

    def test_an_exit_before_the_first_sample(self):
        soak = Soak(3600)
        soak.limits["processes"][TRACKER] = {"watch_state": False}
        self.leave(soak, TRACKER, -0.0002, 78)
        self.assert_fails(self.judge(soak), ("fault", "exit", TRACKER, "exited at 0.00 h: exit code 78"))

    def test_a_process_that_never_started(self):
        soak = Soak(3600)
        for s in soak.samples:
            s["p"].pop(TRACKER)
        soak.events = [e for e in soak.events if e.get("name") != TRACKER]
        soak.events.append(dict(m=soak.began, w=0, e="exit", name=TRACKER, code=None, why="Exec format error"))
        self.assertIn("could not be started (Exec format error)", " ".join(f["reason"] for f in self.judge(soak)["failures"]))
        soak.events.pop()
        self.assertIn("was never started", " ".join(f["reason"] for f in self.judge(soak)["failures"]))

    def test_a_failure_at_the_stop(self):
        soak = Soak(3600)
        for e in soak.events:
            if e["e"] == "exit" and e["name"] == EKF:
                e["code"] = -6
        self.assert_fails(self.judge(soak), ("fault", "exit", EKF, "failed while it was stopped: killed by signal 6"))
        soak.events.insert(-2, dict(m=soak.end + 0.1, w=0, e="hung", name=TRACKER))
        self.assert_fails(self.judge(soak), ("fault", "exit", EKF, "killed by signal 6"), ("fault", "exit", TRACKER, "did not stop at SIGTERM"))

    def test_the_restart_of_a_pid(self):
        for field in ("pid", "start"):                               # a new pid; the same pid, used again
            with self.subTest(field):
                soak = Soak(86400)
                soak.add(TRACKER, field, lambda h: 500 if h > 12 else 0)
                self.assert_fails(self.judge(soak), ("fault", "restart", TRACKER, "restarted at 12.0"))

    def test_a_restart_shows_in_the_counters_of_the_state_too(self):
        soak = Soak(86400)
        for p in soak.probe:
            if soak.hours(p) > 12:
                p["s"][EKF][STATE["dropped"]] = 0
        self.assert_fails(self.judge(soak), ("fault", "restart", EKF, "the counter of dropped inputs fell at 12.0"))

    def test_cpu_drift(self):
        soak = Soak(7 * 86400, 600)
        soak.add(TRACKER, "utime", lambda h: 7200 * h * h / 168)      # + 0 to 4 % of a core more in the first and the last hour, 6 % to begin with
        self.assert_fails(self.judge(soak), ("fault", "cpu drift", TRACKER, "CPU went from"))

    def test_an_error_line(self):
        soak = Soak(86400)
        soak.add(EKF, "errors", lambda h: 2 if h > 10 else 0)
        soak.events.append(dict(m=soak.began + 36000, w=0, e="log", name=EKF, line="[ERROR] [ekf] the covariance is not positive"))
        self.assert_fails(self.judge(soak), ("fault", "log", EKF, "2 log lines at ERROR after the warm-up, the first: [ERROR] [ekf] the covariance"))
        soak.add(EKF, "errors", lambda h: -2 if h > 10 else 0)
        soak.add(EKF, "errors", lambda h: 2 if h > 0.05 else 0)       # in the warm-up: a node that waits for its inputs
        self.assertEqual(self.judge(soak)["failures"], [])


class Bus(Base):
    def test_an_output_that_is_silent(self):
        soak = Soak(86400)
        soak.probe[700]["o"][TRACKS][OUTPUT["gap_s"]] = 7.5
        self.assert_fails(self.judge(soak), ("fault", "silent output", TRACKS, "silent for 7.50 s at 11.68 h"))

    def test_an_output_that_stops_for_good(self):
        soak = Soak(86400)
        for i, p in enumerate(p for p in soak.probe if soak.hours(p) > 20):
            p["o"][TRACKS] = [0, 60.0 * (i + 1), 0, None, None, None, None, 0]
        self.assert_fails(self.judge(soak), ("fault", "silent output", TRACKS, "too long a gap in 241 of 1430 minutes, the first at 20.00 h"), ("fault", "rate", TRACKS, "0.00 messages a second"))

    def test_an_output_that_never_came_and_one_the_probe_does_not_know(self):
        soak = Soak(3600)
        for i, p in enumerate(soak.probe):
            p["o"][TRACKS] = [0, 60.0 * i, 0, None, None, None, None, 0]
            p["o"].pop(POSE)
        self.assert_fails(self.judge(soak), ("fault", "silent output", TRACKS, "no message in the whole run"), ("data", "output", POSE, "is it in the probe's config?"))

    def test_an_output_that_slows_down(self):
        soak = Soak(86400)
        for p in soak.probe[600:620]:
            p["o"][TRACKS][OUTPUT["n"]] //= 2
        self.assert_fails(self.judge(soak), ("fault", "rate", TRACKS, "(limit 9.0)"))

    def test_latency_drift(self):
        soak = Soak(7 * 86400, 600)
        for p in soak.probe:
            for key in ("p50", "p90", "p99", "max"):
                p["o"][TRACKS][OUTPUT[key]] *= 1 + 0.6 * soak.hours(p) / 168
        self.assert_fails(self.judge(soak), *[("fault", "latency drift", TRACKS, "latency %s went from" % k) for k in ("p50", "p99")])

    def test_latency_drift_behind_the_delay_of_the_simulator(self):
        soak = Soak(7 * 86400, 600)
        for p in soak.probe:                                         # 11 ms of work become 31, behind 170 ms of delay: 11 % of the whole
            for key in ("p50", "p90", "p99", "max"):
                p["o"][TRACKS][OUTPUT[key]] += 20 * soak.hours(p) / 168
        self.assert_fails(self.judge(soak), *[("fault", "latency drift", TRACKS, "latency %s went from" % k) for k in ("p50", "p99")])

    def test_a_stamp_from_the_future(self):
        soak = Soak(86400)
        soak.probe[600]["o"][TRACKS][OUTPUT["future"]] = 3
        self.assert_fails(self.judge(soak), ("fault", "latency", TRACKS, "3 messages are stamped later than they were sent"))

    def test_latency_over_its_limit_for_a_while(self):
        soak = Soak(86400)
        for p in soak.probe[600:640]:
            p["o"][TRACKS][OUTPUT["p99"]] = 450.0
        self.assert_fails(self.judge(soak), ("fault", "latency", TRACKS, "latency p99 was 450.0 ms at 10."))

    def test_a_dropped_input(self):
        soak = Soak(86400)
        for i, p in enumerate(soak.probe):
            p["s"][EKF][STATE["dropped"]] += 1 if i >= 900 else 0
        soak.probe[900]["why"] = {EKF: ["/sensing/gnss/pose since the start: dropped 4, rejected 0, undecodable 0"]}
        self.assert_fails(self.judge(soak), ("fault", "drops", EKF, "lost 1 messages of its inputs after the warm-up (limit 0), the first at 15.02 h: /sensing/gnss/pose"))

    def test_a_drop_in_the_first_judged_minute_and_in_the_last_seconds(self):
        for first, last in ((True, False), (False, True)):
            with self.subTest(first=first):
                soak = Soak(3600)
                judged = [p for p in soak.probe if p["m"] - p["dt"] >= soak.began + 600 - 1]
                soak.probe.append(dict(judged[-1], m=soak.end + 0.4, dt=0.3, s={n: [0] + v[1:] for n, v in judged[-1]["s"].items()}, pose={"n": 0, "un": 0}, tracks={"f": 0, "un": 0}))
                for p in judged + soak.probe[-1:] if first else soak.probe[-1:]:
                    p["s"][EKF][STATE["dropped"]] += 5
                self.assert_fails(self.judge(soak), ("fault", "drops", EKF, "lost 5 messages"))

    def test_a_node_that_is_not_usable_and_one_that_hangs(self):
        soak = Soak(86400)
        soak.probe[800]["s"][EKF][STATE["degraded"]] = 12
        soak.probe[800]["why"] = {EKF: ["check gnss/fix: lost"]}
        for p in soak.probe[1000:]:
            p["s"][TRACKER][STATE["n"]] = 0
        self.assert_fails(self.judge(soak), ("fault", "state", EKF, "DEGRADED: check gnss/fix: lost"), ("fault", "state", TRACKER, "it hangs"))

    def test_a_node_whose_state_is_not_watched(self):
        soak = Soak(3600)
        for p in soak.probe:
            p["s"].pop(EKF)
        self.assert_fails(self.judge(soak), ("data", "state", EKF, "no ~/state in 50 of 50 minutes"))

    def test_the_probe_lost_messages(self):
        soak = Soak(3600)
        for p in soak.probe[30:]:
            p["o"][TRACKS][OUTPUT["lost"]] = 3
        self.assert_fails(self.judge(soak), ("data", "output", TRACKS, "the probe lost 3 messages"))

    def test_pose_and_tracks(self):
        soak = Soak(86400)
        soak.probe[500]["pose"]["xy"][2] = 0.8
        soak.probe[501]["pose"]["yaw"][2] = 9.0
        soak.probe[502]["pose"]["z"] = 3.0
        for p in soak.probe[700:720]:
            p["tracks"].update(vehicle=[1000, 500], pedestrian=[100, 30], switch=300, extra=7 * p["tracks"]["f"], e=[2.0, 4.5, 5.0])
        result = self.judge(soak)
        self.assert_fails(
            result, ("fault", "pose", "pose", "horizontal error of 0.8 m at 8.35 h"), ("fault", "pose", "pose", "heading error of 9 degrees"), ("fault", "pose", "pose", "height error of 3 m"),
            ("fault", "tracks", "tracks", "objects of class vehicle without a track of 0.5"),
            ("fault", "tracks", "tracks", "objects of class pedestrian without a track of 0.3"), ("fault", "tracks", "tracks", "objects that changed their track of"), ("fault", "tracks", "tracks", "tracks without an object of 7"),
            ("fault", "tracks", "tracks", "position error p95 of 4.5 m"))

    def test_an_estimate_that_is_not_finite_or_has_no_truth(self):
        soak = Soak(86400)
        for p in soak.probe[600:]:
            p["pose"].update(n=0, bad=0, un=3000, xy=None, yaw=None)
            p["tracks"].update(vehicle=[0, 0], bicycle=[0, 0], pedestrian=[0, 0])
        soak.probe[599]["pose"]["bad"] = 40
        self.assert_fails(self.judge(soak), ("fault", "pose", "pose", "40 values are not finite"), ("data", "pose", "pose", "nothing was compared with the truth in"))
        for p in soak.probe:
            p["tracks"].update(vehicle=[0, 0], bicycle=[0, 0], pedestrian=[0, 0])
        self.assertIn("the truth held no object", " ".join(f["reason"] for f in self.judge(soak)["failures"]))


class Data(Base):
    def test_missing_samples(self):
        soak = Soak(86400)
        del soak.samples[500:520]
        self.assert_fails(self.judge(soak), ("data", "data", "samples.jsonl", "1 holes, 21.0 min without data"))

    def test_missing_lines_of_the_probe(self):
        soak = Soak(86400)
        del soak.probe[500]
        self.assert_fails(self.judge(soak), ("data", "data", "probe.jsonl", "1 holes, 60.0 s without data"))
        soak.probe = [p for p in soak.probe if soak.hours(p) < 12]
        self.assertIn("12.0 h without data", " ".join(f["reason"] for f in self.judge(soak)["failures"]))
        soak.probe = []
        self.assertIn("nothing from soak_probe after the warm-up", " ".join(f["reason"] for f in self.judge(soak)["failures"]))

    def test_values_that_are_missing_or_no_numbers(self):
        soak = Soak(86400)
        for s in soak.samples[700:]:
            s["p"][EKF][C["anon_kb"]] = None
        self.assert_fails(self.judge(soak), ("data", "data", EKF, "not measured in 741 of 1441 samples"), ("data", "memory", EKF, "memory is missing in"))
        soak = Soak(86400)
        soak.probe[500]["o"][POSE][OUTPUT["gap_s"]] = math.nan
        soak.probe[501]["pose"]["xy"][2] = math.nan
        self.assert_fails(self.judge(soak), ("data", "output", POSE, "not in 1 of"), ("fault", "pose", "pose", "horizontal error of inf"))

    def test_a_sampler_that_failed(self):
        soak = Soak(86400)
        soak.samples[500].update(p={}, h={}, fault="ValueError('x')")
        subjects = {f["subject"] for f in self.judge(soak)["failures"]}
        self.assertTrue({"samples.jsonl", EKF, "/dev/shm"} <= subjects, subjects)

    def test_the_runner_died(self):
        soak = Soak(7 * 86400, 600)
        soak.cut(50)

        def half_a_line(directory):
            with open(str(directory / "samples.jsonl"), "a") as out:
                out.write('{"m":123')
        result = self.judge(soak, half_a_line)
        self.assert_fails(result, ("incomplete", "complete", "run", "the data covers 2.1 d of 7.0 d"), ("data", "data", "samples.jsonl", "1 unreadable lines"))
        self.assertFalse(result["complete"])
        self.assertIsNotNone(result["processes"][TRACKER]["memory"])   # what is there is still judged

    def test_a_run_that_was_stopped(self):
        soak = Soak(7200)
        soak.meta["planned_s"] = 7 * 86400
        for e in soak.events:
            if "why" in e:
                e["why"] = "signal 2"
        self.assert_fails(self.judge(soak), ("incomplete", "complete", "run", "ended by signal 2 after 2.0 h of 7.0 d"))

    def test_a_run_that_is_too_short(self):
        result = self.judge(Soak(700))
        self.assertIn("samples after the warm-up of 10.0 min: at least 10 are needed", " ".join(f["reason"] for f in result["failures"]))
        result = self.judge(Soak(300))
        self.assertEqual(result["verdict"], "FAIL")

    def test_a_directory_with_nothing_usable(self):
        for name, text in (("meta.json", None), ("meta.json", "{"), ("meta.json", "[]"), ("limits.json", None), ("limits.json", "{}")):
            with self.subTest(name=name, text=text):
                def spoil(directory, n=name, t=text):
                    (directory / n).unlink() if t is None else (directory / n).write_text(t)
                self.assertIn("not usable", self.judge(Soak(3600), spoil)["failures"][0]["reason"])

    def test_data_of_an_unknown_shape_is_a_failure_and_not_a_crash(self):
        soak = Soak(3600)
        soak.samples[30]["p"] = [1, 2]
        self.assertIn("could not be judged", self.judge(soak)["failures"][0]["reason"])

    def test_no_random_damage_passes(self):
        """Lines cut out, cut short or emptied at random: never a PASS"""
        rng = random.Random(5)
        for _ in range(40):
            soak = Soak(3600)

            def damage(directory):
                path = directory / rng.choice(("samples.jsonl", "probe.jsonl", "events.jsonl"))
                lines = path.read_text().splitlines(True)
                at = rng.randrange(20, len(lines)) if path.name != "events.jsonl" else rng.randrange(len(lines))
                how = rng.choice(("cut", "empty", "drop"))
                keep = {"cut": [lines[at][:rng.randrange(1, len(lines[at]) - 1)]], "empty": ["\n"], "drop": []}[how]
                path.write_text("".join(lines[:at] + keep + lines[at + 1:]))
                self.what = (path.name, at, how)
            result = self.judge(soak, damage)
            self.assertEqual(result["verdict"], "FAIL", self.what)


class Host(Base):
    def test_a_jump_of_the_wall_clock_is_a_fault_of_the_host(self):
        for step in (3600.0, -0.5):
            with self.subTest(step=step):
                soak = Soak(86400)
                for s in soak.samples[800:]:
                    s["w"] += step
                self.assert_fails(self.judge(soak), ("host", "clock", "host", "stepped 1 times, by up to %+.3f s" % step))

    def test_a_jump_in_the_warm_up_and_a_slow_correction_pass(self):
        soak = Soak(86400)
        for i, s in enumerate(soak.samples):
            s["w"] += (5e7 if i >= 3 else 0.0) + 0.03 * i             # the first NTP fix of a board without a battery; then 500 ppm
        self.assertEqual(self.judge(soak)["failures"], [])

    def test_a_reason_says_what_the_host_did_at_that_time(self):
        soak = Soak(86400)
        soak.probe[699]["o"][TRACKS][OUTPUT["gap_s"]] = 7.5
        for s in soak.samples[700:]:
            s["h"]["cpu_idle"] -= int(16 * 100 * 60 * 0.8)             # one minute in which somebody else used the machine
        soak.samples[700]["h"]["load"][0] = 40.0
        result = self.judge(soak)
        self.assert_fails(result, ("fault", "silent output", TRACKS, "(the host at that time: load 40.0 on 16 CPUs; other processes used"))
        self.assertEqual(result["host"]["busy_samples"], 1)

    def test_the_kernel_ran_out_of_memory(self):
        soak = Soak(86400)
        for s in soak.samples[700:]:
            s["h"]["oom"] = 1
        self.assert_fails(self.judge(soak), ("host", "oom", "host", "the kernel killed 1 processes"))


class Limits(Base):
    def test_a_limits_file_that_would_lose_a_check_is_refused(self):
        def change(path, value, delete=False):
            limits = json.loads(LIMITS.read_text())
            place = limits
            for key in path[:-1]:
                place = place[key]
            if delete:
                del place[path[-1]]
            else:
                place[path[-1]] = value
            return limits
        cases = [
            (change(["process", "max_dropped"], 0, delete=True), "process: missing max_dropped"),
            (change(["process", "max_droped"], 0), "unknown limit max_droped"),
            (change(["process", "max_dropped"], "0"), "a number of 0 or more"),
            (change(["pose", "max_xy_m"], math.nan), "a number of 0 or more"),
            (change(["pose", "max_xy_m"], -1), "a number of 0 or more"),
            (change(["pose"], 0, delete=True), "missing pose"),
            (change(["outputs"], {}), "no output is listed"),
            (change(["outputs", POSE, "min_rate_hz"], 0, delete=True), "outputs.%s: missing min_rate_hz" % POSE),
            (change(["processes", "ekf"], {}), "processes.ekf: not in the node list"),
            (change(["warmup_s"], None), "must be numbers"),
            (change(["calibrated"], "no"), "calibrated: true or false"),
            (change(["warm_up"], 1), "unknown limit warm_up"),
            ([], "a table is expected"),
        ]
        for limits, text in cases:
            with self.subTest(text):
                with self.assertRaises(judge.BadLimits) as caught:
                    judge.check_limits(limits, list(NODES))
                self.assertIn(text, str(caught.exception))
        judge.check_limits(json.loads(LIMITS.read_text()), list(NODES))

    def test_other_limits_judge_the_same_data(self):
        soak = Soak(3600)
        directory = soak.write(self.tmp / "run")
        limits = json.loads(LIMITS.read_text())
        limits["pose"]["max_xy_m"] = 0.01
        self.assertEqual(judge.report(directory)["verdict"], "PASS")
        self.assertEqual(judge.report(directory, limits)["verdict"], "FAIL")


if __name__ == "__main__":
    unittest.main()
