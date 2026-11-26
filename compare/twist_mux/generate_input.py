#!/usr/bin/env python3
"""usage: generate_input.py <seed> <rate_hz> <seconds>  >  input.csv

A deterministic script of events for the inputs of twist_mux (their names and topics are the
`topics` and `locks` of params.toml): rate_hz is the rate of the fastest velocity input, the
others send at a fraction of it. In the first column of a row, the time of the event is
START_NS plus its offset from the start of the replay. The same seed gives the same file.

- Velocity inputs send in windows of a few seconds. The navigation input (lowest priority)
  sends all the time but for two gaps; the others take over in their windows and let it come
  back when they stop. Every gap is longer than the timeout of the inputs.
- `pause` (a lock that times out) sends false at 5 Hz, then goes silent for longer than its
  timeout (an expired lock counts as locked), then sends true for a while.
- `loop_closure` and `joystick_lock` (locks that never time out) are set and cleared.
- A burst is two velocity messages of two inputs less than 1 ms apart, in either order. One
  comes at the start of each window of the velocity inputs, and some at random.

A velocity row's `value` is its sequence number (the probes send it as linear.x, and its
`index` in the list of velocity inputs as linear.y: the output that carries it is the one
this row caused). A lock row's `value` is 0 or 1.
"""
import random
import sys
import tomllib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ros_args import ros_values  # noqa: E402

START_NS = 1_700_000_000 * 1_000_000_000
RATE_FRACTION = {"navigation": 0.5, "joystick": 1.0, "keyboard": 0.25, "tablet": 0.25}
JITTER = 0.1  # of the period, either way
LOCK_HZ = 5.0
WINDOWS = {"joystick": 3, "keyboard": 2, "tablet": 2}  # windows per input
WINDOW_S = (2.0, 4.0)
NAVIGATION_GAPS = 2
GAP_S = (0.8, 1.4)
PAUSE_SILENT_S = 1.5
PAUSE_TRUE_S = 1.0
LOCK_SET_S = (1.5, 2.5)
RANDOM_BURSTS = 4
BURST_APART_MS = (0.1, 0.9)


def periodic(rng, start, end, rate_hz):
    """Event times in [start, end) at rate_hz, each moved by up to JITTER of a period."""
    period = 1.0 / rate_hz
    count = int((end - start) * rate_hz)
    return [max(start, start + i * period + rng.uniform(-JITTER, JITTER) * period) for i in range(count)]


def windows(rng, seconds, count):
    """count windows, one in each equal part of the run, which stay inside the part."""
    part = seconds / count
    result = []
    for i in range(count):
        length = rng.uniform(*WINDOW_S)
        start = i * part + rng.uniform(0.5, part - length - 0.5)
        result.append((start, start + length))
    return result


def navigation_times(rng, seconds, rate_hz):
    times = periodic(rng, 0.3, seconds, rate_hz)
    for i in range(NAVIGATION_GAPS):
        length = rng.uniform(*GAP_S)
        start = rng.uniform((i + 0.2) * seconds / NAVIGATION_GAPS, (i + 0.8) * seconds / NAVIGATION_GAPS - length)
        times = [t for t in times if not start <= t < start + length]
    return times


def pause_rows(rng, seconds):
    """False at LOCK_HZ, silent for PAUSE_SILENT_S, then true for PAUSE_TRUE_S, then false."""
    silent = rng.uniform(0.3 * seconds, 0.45 * seconds)
    true = rng.uniform(0.6 * seconds, 0.8 * seconds)
    return [(t, int(true <= t < true + PAUSE_TRUE_S))
            for t in periodic(rng, 0.0, seconds, LOCK_HZ) if not silent <= t < silent + PAUSE_SILENT_S]


def set_and_cleared(rng, seconds, lower, upper):
    start = rng.uniform(lower * seconds, upper * seconds)
    return [(start, 1), (start + rng.uniform(*LOCK_SET_S), 0)]


def burst(rng, velocity, first, at):
    """Two messages at `at`, the second 0.1 to 0.9 ms later; `first` sends one of them."""
    other = rng.choice([name for name in velocity if name != first])
    pair = [first, other]
    rng.shuffle(pair)
    return [(pair[0], at), (pair[1], at + rng.uniform(*BURST_APART_MS) / 1000.0)]


def main(seed, rate_hz, seconds):
    with open(Path(__file__).with_name("params.toml"), "rb") as f:
        ros = ros_values(tomllib.load(f)["param"])
    velocity = {i["name"]: (index, i["topic"]) for index, i in enumerate(ros["topics"])}
    locks = {i["name"]: i["topic"] for i in ros["locks"]}
    rng = random.Random(seed)

    times = {"navigation": navigation_times(rng, seconds, rate_hz * RATE_FRACTION["navigation"])}
    starts = []
    for name, count in WINDOWS.items():
        times[name] = []
        for start, end in windows(rng, seconds, count):
            times[name] += periodic(rng, start, end, rate_hz * RATE_FRACTION[name])
            starts.append((name, start))
    events = [(t, "velocity", name) for name, ts in times.items() for t in ts]
    bursts = [burst(rng, velocity, name, start) for name, start in starts]
    bursts += [burst(rng, velocity, rng.choice(list(velocity)), rng.uniform(1.0, seconds - 1.0))
               for _ in range(RANDOM_BURSTS)]
    events += [(t, "velocity", name) for pair in bursts for name, t in pair]

    lock_values = {"pause": pause_rows(rng, seconds),
                   "loop_closure": set_and_cleared(rng, seconds, 0.15, 0.35)
                   + set_and_cleared(rng, seconds, 0.55, 0.75),
                   "joystick_lock": set_and_cleared(rng, seconds, 0.4, 0.5)}
    events += [(t, "lock", name, value) for name, rows in lock_values.items() for t, value in rows]

    rows = []
    taken = set()
    for t, kind, name, *value in sorted(events, key=lambda e: e[0]):
        offset_ns = round(t * 1e9)
        while offset_ns in taken:
            offset_ns += 1000
        taken.add(offset_ns)
        rows.append((offset_ns, kind, name, value[0] if value else None))

    print("stamp_ns,kind,input,index,topic,value")
    sequence = 0
    for offset_ns, kind, name, value in sorted(rows):
        if kind == "velocity":
            sequence += 1
            index, topic = velocity[name]
            value = sequence
        else:
            index, topic = -1, locks[name]
        print(f"{START_NS + offset_ns},{kind},{name},{index},{topic},{value}")


if __name__ == "__main__":
    main(int(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]))
