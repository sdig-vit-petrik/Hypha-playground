"""The judge of a recorded flight, on recordings made from the plan itself: a good one, and one spoilt in each way."""
from types import SimpleNamespace as Message

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from slung_load.flight import HOVER_AFTER, score
from slung_load.model import Q, S, T
from slung_load.params import load_params
from slung_load.plan import DATA, Plan

START = 5.0


def stamp(t):
    return Message(secs=int(t), nsecs=int(round((t % 1) * 1e9)))


def vector(v):
    return Message(x=v[0], y=v[1], z=v[2])


def recording(until=None, load=lambda t, p: p, tension=lambda t, f: f, speed=lambda t: 400.0, uav=lambda t, i, p: p):
    p, plan = load_params(), Plan.load(DATA / "loop_plan.csv")
    topics = {"/maneuver": [(0, Message(plan="loop", start=stamp(START)))], "/formation_mpc/step_ms": [(0, Message(data=12.0))],
              "/truth/formation": []}
    for i in range(1, 5):
        topics[f"/truth/uav{i}/odometry"], topics[f"/uav{i}/rotor_speeds"] = [], []
    for t in np.arange(0, START + plan.t[-1] + HOVER_AFTER + 0.5, 0.02):
        if until is not None and t > until:
            break
        x = plan.x[int(np.clip(round((t - START) / 0.05), 0, len(plan.t) - 1))]
        where = np.array([np.interp(t - START, plan.t, plan.x[:, k]) for k in range(3)])
        turned = Rotation.from_quat(x[Q], scalar_first=True)
        header = Message(stamp=stamp(t))
        topics["/truth/formation"].append((t, Message(header=header, pose=Message(position=vector(load(t, where))),
                                                      tension=[tension(t, float(x[T(i)].item())) for i in range(4)])))
        for i in range(4):
            at = uav(t, i, where + turned.apply(p.load_hooks[i]) - p.cable_length * x[S(i)])
            topics[f"/truth/uav{i + 1}/odometry"].append((t, Message(header=header, pose=Message(pose=Message(position=vector(at))))))
            topics[f"/uav{i + 1}/rotor_speeds"].append((t, Message(header=header, speed=[speed(t), 400.0, 400.0, 400.0])))
    return topics


def test_the_plan_itself_is_a_good_flight():
    result = score(recording())
    assert result.reasons == []
    assert result.values["turn, deg"][0] == pytest.approx(360, abs=5)
    assert result.values["load error, m at worst"][0] < 0.01


@pytest.mark.parametrize("reason, spoilt", [
    ("tension", dict(tension=lambda t, f: 0.0 if 11.0 < t < 11.05 else f)),
    ("at worst", dict(load=lambda t, p: p + [0, 0.6, 0] if 9.0 < t < 9.1 else p)),
    ("RMS", dict(load=lambda t, p: p + [0, 0.25, 0])),
    ("distance", dict(uav=lambda t, i, p: np.array([0.0, 0.1 * i, 30.0]) if 10.0 < t < 10.1 else p)),
    ("rotor", dict(speed=lambda t: load_params().rotor_speed_max if 10.0 < t < 10.2 else 400.0)),
    ("ends before", dict(until=12.0)),
])
def test_a_spoilt_flight_is_not_good(reason, spoilt):
    assert any(reason in r for r in score(recording(**spoilt)).reasons)


def test_a_flight_of_another_plan_does_not_count():
    topics = recording()
    topics["/maneuver"] = [(0, Message(plan="back", start=stamp(START)))]
    assert score(topics).reasons == ["the plan 'loop' was not flown"]
