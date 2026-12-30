"""What a recorded flight was like, from the truth in it.

    hypha record -o flight.mcap --topics /truth/formation /truth/least_tension /truth/uav{1..4}/odometry /uav{1..4}/rotor_speeds \\
        /uav1/trajectory /maneuver /formation_mpc/step_ms
    python -m slung_load.flight flight.mcap [loop]

Every flight of the plan in the recording is judged, and one that is cut short or has a hole is not good. Whether it ran at the
speed of the wall clock is not in a recording, whose times are those of /clock: the logs of the nodes have both.
"""
import sys
from collections import defaultdict
from dataclasses import dataclass, field

import numpy as np

from .params import load_params
from .plan import DATA, Plan

HOVER_AFTER = 3.0  # s of the hover after the plan that count too
HOLE = 0.02  # s without a message of the truth or the rotors, from which on it is a hole
MPC_STEP = 0.05  # s


def seconds(stamp):
    return stamp.secs + 1e-9 * stamp.nsecs


def xyz(v):
    return [v.x, v.y, v.z]


def read(file):
    """The messages of a recording by topic, each list in the order of its stamps."""
    from mcap.reader import make_reader
    from mcap_ros1.decoder import DecoderFactory
    topics = defaultdict(list)
    with open(file, "rb") as stream:
        for _, channel, record, message in make_reader(stream, decoder_factories=[DecoderFactory()]).iter_decoded_messages():
            topics[channel.topic].append((record.log_time * 1e-9, message))
    return topics


@dataclass
class Score:
    values: dict = field(default_factory=dict)
    reasons: list = field(default_factory=list)

    def add(self, name, value, limit="", good=True):
        self.values[name] = (value, limit)
        if not good:
            self.reasons.append(f"{name}: {value:.4g}, and it has to be {limit}")


def starts_of(topics, name):
    return sorted({seconds(m.start) for _, m in topics["/maneuver"] if m.plan == name})


def score(topics, name="loop", start=None, params=None):
    """One flight of a plan, from its start to the end of the hover after it, against the limits that a good one has."""
    p = params or load_params()
    plan = Plan.load(DATA / f"{name}_plan.csv")
    result = Score()
    if start is None:
        start = next(iter(starts_of(topics, name)), None)
    if start is None:
        result.reasons.append(f"the plan '{name}' was not flown")
        return result
    duration = plan.t[-1]
    end = start + duration + HOVER_AFTER
    span = lambda t: (t >= start) & (t <= end)

    for topic in ["/truth/formation", *(f"/truth/uav{i}/odometry" for i in range(1, 5)), *(f"/uav{i}/rotor_speeds" for i in range(1, 5))]:
        at = np.array([seconds(m.header.stamp) for _, m in topics[topic]])
        hole = np.diff(np.concatenate([[start], np.sort(at[span(at)]) if len(at) else [], [end]])).max()
        if hole > HOLE:
            result.reasons.append(f"{topic} has a hole of {hole:.2f} s")
    # it has no stamp: the time of the recording, which is that of /clock
    least = [(at, m.data) for at, m in topics["/truth/least_tension"] if start <= at <= end]
    hole = np.diff([start, *sorted(at for at, _ in least), end]).max()
    if hole > HOLE:
        result.reasons.append(f"/truth/least_tension has a hole of {hole:.2f} s")
    if result.reasons:
        return result
    least = min(value for _, value in least)

    formation = [m for _, m in topics["/truth/formation"]]
    t = np.array([seconds(m.header.stamp) for m in formation])
    during = span(t)
    load = np.array([xyz(m.pose.position) for m in formation])[during]
    tension = np.array([m.tension for m in formation])[during]
    t = t[during]
    wanted = np.stack([np.interp(np.minimum(t - start, duration), plan.t, plan.x[:, k]) for k in range(3)], 1)
    error = np.linalg.norm(load - wanted, axis=1)

    uavs = []
    for i in range(1, 5):
        odometry = [m for _, m in topics[f"/truth/uav{i}/odometry"]]
        at = np.array([seconds(m.header.stamp) for m in odometry])
        where = np.array([xyz(m.pose.pose.position) for m in odometry])
        uavs.append(np.stack([np.interp(t, at, where[:, k]) for k in range(3)], 1))
    apart = min(np.linalg.norm(uavs[i] - uavs[j], axis=1).min() for i in range(4) for j in range(i))
    down = load - np.mean(uavs, axis=0)
    turn = np.degrees(np.ptp(np.unwrap(np.arctan2(down[:, 0], -down[:, 2]))[[0, -1]]))

    at_limit = 0.0
    speed_max = p.rotor_speed_max
    for i in range(1, 5):
        speeds = [m for _, m in topics[f"/uav{i}/rotor_speeds"]]
        at = np.array([seconds(m.header.stamp) for m in speeds])
        edge = np.array([m.speed for m in speeds])
        edge = (edge <= 1e-3) | (edge >= speed_max * (1 - 1e-6))
        for r in range(4):
            began = None
            for now, held in zip(at[span(at)], edge[span(at), r]):
                began = (now if began is None else began) if held else None
                at_limit = max(at_limit, now - began if held else 0.0)

    rms = float(np.sqrt(np.mean(error**2)))
    result.add("turn, deg", turn, "360 +- 5" if name == "loop" else "", name != "loop" or abs(turn - 360) < 5)
    result.add("least tension, N", least, "over 0", least > 0)
    result.add("most tension, N", tension.max())
    result.add("load error, m RMS", rms, "at most 0.2", rms <= 0.2)
    result.add("load error, m at worst", error.max(), "at most 0.5", error.max() <= 0.5)
    result.add("least distance between aircraft, m", apart, "at least 0.8", apart >= 0.8)
    result.add("a rotor at its limit, s", at_limit, "at most 0.05", at_limit <= 0.05)
    # a failed solve sends no path
    paths = np.array([seconds(m.header.stamp) for _, m in topics["/uav1/trajectory"]])
    share = np.count_nonzero(span(paths)) / ((end - start) / MPC_STEP) if len(paths) else 0.0
    result.add("paths sent, of one each 50 ms", share, "at least 0.95", share >= 0.95)
    steps = np.array([m.data for at, m in topics["/formation_mpc/step_ms"] if start <= at <= end])
    if len(steps):
        result.add("MPC step, ms, 50 %", np.percentile(steps, 50))
        result.add("MPC step, ms, 99 %", np.percentile(steps, 99), "under 50", np.percentile(steps, 99) < 50)
        result.add("MPC step, ms, most", steps.max())
    return result


def main(file, name="loop"):
    topics, bad = read(file), 0
    for start in starts_of(topics, name) or [None]:
        result = score(topics, name, start)
        for key, (value, limit) in result.values.items():
            print(f"{key:36} {value:9.3f}  {limit}")
        print("good" if not result.reasons else "NOT good: " + "; ".join(result.reasons))
        bad += bool(result.reasons)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:]))
