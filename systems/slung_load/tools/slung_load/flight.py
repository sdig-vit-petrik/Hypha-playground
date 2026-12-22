"""What a recorded flight was like, from the truth in it.

    hypha record -o flight.mcap --topics /truth/formation /truth/uav{1..4}/odometry /uav{1..4}/rotor_speeds \\
        /maneuver /formation_mpc/step_ms
    python -m slung_load.flight flight.mcap [loop]
"""
import sys
from collections import defaultdict
from dataclasses import dataclass, field

import numpy as np

from .params import load_params
from .plan import DATA, Plan

HOVER_AFTER = 3.0  # s of the hover after the plan that count too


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


def score(topics, name="loop", params=None):
    """One plan, from its start to the end of the hover after it, against the limits that a good flight has."""
    p = params or load_params()
    plan = Plan.load(DATA / f"{name}_plan.csv")
    starts = sorted({seconds(m.start) for _, m in topics["/maneuver"] if m.plan == name})
    result = Score()
    if not starts:
        result.reasons.append(f"the plan '{name}' was not flown")
        return result
    start, duration = starts[0], plan.t[-1]
    span = lambda t: (t >= start) & (t <= start + duration + HOVER_AFTER)

    formation = [m for _, m in topics["/truth/formation"]]
    t = np.array([seconds(m.header.stamp) for m in formation])
    during = span(t)
    if not during.any() or t[during][-1] < start + duration + HOVER_AFTER - 0.1:
        result.reasons.append("the recording ends before the flight does")
        return result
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
    result.add("least tension, N", tension.min(), "over 0", tension.min() > 0)
    result.add("most tension, N", tension.max())
    result.add("load error, m RMS", rms, "at most 0.2", rms <= 0.2)
    result.add("load error, m at worst", error.max(), "at most 0.5", error.max() <= 0.5)
    result.add("least distance between aircraft, m", apart, "at least 0.8", apart >= 0.8)
    result.add("a rotor at its limit, s", at_limit, "at most 0.05", at_limit <= 0.05)
    steps = np.array([m.data for _, m in topics["/formation_mpc/step_ms"]])
    if len(steps):
        for q in (50, 99, 100):
            result.add(f"MPC step, ms, {'most' if q == 100 else f'{q} %'}", np.percentile(steps, q))
        result.add("MPC steps over 50 ms", int((steps > 50).sum()))
    return result


def main(file, name="loop"):
    result = score(read(file), name)
    for key, (value, limit) in result.values.items():
        print(f"{key:36} {value:9.3f}  {limit}")
    print("good" if not result.reasons else "NOT good: " + "; ".join(result.reasons))
    return 1 if result.reasons else 0


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:]))
