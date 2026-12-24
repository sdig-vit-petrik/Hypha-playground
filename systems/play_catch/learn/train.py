#!/usr/bin/env python3
"""Trains the network that holds the net (../inc/play_catch/flow_planner.h): it first imitates the teacher, then improves by trial (PPO).

The games are played in C++ (learn.cpp); here is only the learning. See README.md.
"""
import argparse
import ctypes
import json
import math
import pathlib
import struct
import time

import numpy as np
import torch

SOURCE = pathlib.Path(__file__).resolve().parent.parent
TRAIN, VALIDATE = 1_000_000, 900_000  # first seeds. 1 to 1000 are for the final measurement, 1000 to 100000 for search_motion
CAUGHT, BACK, MISS, IN_NET, TOUCHED, KID = range(6)


class Games:
    def __init__(self, library, threads):
        self.library, self.threads = ctypes.CDLL(str(library)), threads
        self.library.pc_open.restype = ctypes.c_void_p
        self.files = ctypes.c_void_p(self.library.pc_open(str(SOURCE).encode()))
        if not self.files:
            raise SystemExit("the configuration of play_catch cannot be read")
        sizes = (ctypes.c_int * 5)()
        self.library.pc_sizes(sizes)
        self.seen, self.truth, self.actions, self.steps, self.outcome = sizes

    def play(self, policy, deviation, taught, rates, games, throws, first_seed):
        n = games * throws
        out = {name: np.zeros((n, self.steps, width), np.float32) for name, width in
               (("seen", self.seen), ("truth", self.truth), ("action", self.actions), ("teacher", self.actions))}
        out["reward"], out["outcome"] = np.zeros((n, self.steps), np.float32), np.zeros((n, self.outcome), np.float32)
        out["steps"] = np.zeros(n, np.int32)
        sizes, weights = flat(policy)
        pointer = lambda a: np.ascontiguousarray(a).ctypes.data_as(ctypes.c_void_p)
        sizes, weights = np.array(sizes, np.int32), weights.astype(np.float32)
        deviation, rates = np.broadcast_to(np.float32(deviation), self.actions).copy(), np.array(rates, np.float32)
        self.library.pc_play(self.files, pointer(sizes), len(sizes), pointer(weights), pointer(deviation), ctypes.c_float(taught), pointer(rates),
                             games, throws, ctypes.c_uint(first_seed), self.threads,
                             *(pointer(out[k]) for k in ("seen", "truth", "action", "teacher", "reward", "outcome", "steps")))
        out["mask"] = np.arange(self.steps)[None] < out["steps"][:, None]
        return out


def layers(*sizes, last=1.0):
    net = []
    for k, (a, b) in enumerate(zip(sizes, sizes[1:])):
        linear = torch.nn.Linear(a, b)
        torch.nn.init.orthogonal_(linear.weight, last if k == len(sizes) - 2 else math.sqrt(2))
        torch.nn.init.zeros_(linear.bias)
        net += [linear, torch.nn.Tanh()]
    return torch.nn.Sequential(*net[:-1])


def flat(policy):
    linear = [m for m in policy if isinstance(m, torch.nn.Linear)]
    weights = [w.detach().numpy().ravel() for m in linear for w in (m.weight, m.bias)]
    return [linear[0].in_features] + [m.out_features for m in linear], np.concatenate(weights)


def save(policy, path):
    """The format of ../src/network.cpp."""
    sizes, weights = flat(policy)
    path.write_bytes(struct.pack(f"<{2 + len(sizes)}I", 0x4E574350, len(sizes), *sizes) + weights.astype("<f4").tobytes())


def tell(outcome):
    o = outcome[outcome[:, KID] < 9]  # that were thrown
    back = o[:, BACK] > 0
    return (f"{100 * back.mean():5.1f} % back, {100 * (o[:, CAUGHT] > 0).mean():5.1f} % in the net, {100 * o[:, TOUCHED].mean():4.1f} % touched, "
            f"{np.median(o[back, IN_NET]) if back.any() else 0:.2f} s in the net, miss {np.median(o[:, MISS]):.2f} m, kid {o[:, KID].min():.2f} m")


def score(outcome, rates):
    """What a set of weights is kept for."""
    o = outcome[outcome[:, KID] < 9]
    return float((o[:, BACK] - 0.1 * rates[0] * np.minimum(o[:, IN_NET], 2) - 0.5 * o[:, TOUCHED] - 2 * np.maximum(0, 2.5 - o[:, KID])).mean())


def imitate(games, policy, arguments, say):
    seen, right = [], []
    optimizer = torch.optim.Adam(policy.parameters(), 1e-3)
    for k in range(arguments.imitations):
        taught = max(0.0, 1.0 - 0.35 * k)
        played = games.play(policy, 0.06, taught, arguments.rates, 80, 3, TRAIN + 10_000_000 + k * 10_000)
        seen.append(torch.from_numpy(played["seen"][played["mask"]]))
        right.append(torch.from_numpy(played["teacher"][played["mask"]]))
        x, y = torch.cat(seen), torch.cat(right)
        batches = arguments.imitation_batches
        for g in optimizer.param_groups:
            g["lr"] = 1e-3 if k + 1 < arguments.imitations else 5e-4
        for _ in range(batches):
            i = torch.randint(len(x), (1024,))
            loss = (policy(x[i]) - y[i]).square().mean()
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
        say(f"imitation {k}: {len(x)} steps, off by {loss.item() ** 0.5:.3f}; the teacher flew {100 * taught:.0f} %: {tell(played['outcome'])}")


def improve(games, policy, critic, deviation, arguments, say, state):
    optimizer = torch.optim.Adam([{"params": policy.parameters()}, {"params": [deviation]}, {"params": critic.parameters()}], 3e-4, eps=1e-5)
    if "optimizer" in state:
        optimizer.load_state_dict(state["optimizer"])
    best, begun, last = state.get("best", -1e9), time.time(), state.get("iteration", -1)
    k, rate = last, state.get("rate", arguments.rate)
    while time.time() - begun < arguments.hours * 3600:
        k += 1
        played = games.play(policy, deviation.detach().exp().numpy(), 0.0, arguments.rates, arguments.throws // 3, 3, TRAIN + k * 1000)
        mask = torch.from_numpy(played["mask"])
        seen, action, reward = (torch.from_numpy(played[name]) for name in ("seen", "action", "reward"))
        all_seen = torch.cat([seen, torch.from_numpy(played["truth"])], 2)
        with torch.no_grad():
            value = critic(all_seen)[..., 0] * mask
            gain, ahead = torch.zeros_like(value), torch.zeros(len(value))
            for t in reversed(range(games.steps)):
                later = value[:, t + 1] if t + 1 < games.steps else torch.zeros(len(value))
                ahead = (reward[:, t] + 0.995 * later - value[:, t] + 0.995 * 0.97 * ahead) * mask[:, t]
                gain[:, t] = ahead
            said = torch.distributions.Normal(policy(seen), deviation.exp()).log_prob(action).sum(2)
        x, xx, a, old, g, target = seen[mask], all_seen[mask], action[mask], said[mask], gain[mask], (gain + value)[mask]
        g = (g - g.mean()) / (g.std() + 1e-6)
        warm = k < arguments.warm_up  # the critic alone, until it knows the policy
        for group, its in zip(optimizer.param_groups, (0.0 if warm else rate, 0.0 if warm else rate, 5e-4)):
            group["lr"] = its
        changes = []
        for _ in range(arguments.epochs):
            for i in torch.randperm(len(x)).split(4096):
                now = torch.distributions.Normal(policy(x[i]), deviation.exp())
                log = now.log_prob(a[i]).sum(1)
                ratio = (log - old[i]).exp()
                gained = torch.min(ratio * g[i], ratio.clamp(0.8, 1.2) * g[i]).mean()
                off = (critic(xx[i])[:, 0] - target[i]).square().mean()
                loss = -gained + 0.25 * off - arguments.curious * now.entropy().sum(1).mean()
                optimizer.zero_grad()
                loss.backward()
                torch.nn.utils.clip_grad_norm_([*policy.parameters(), deviation], 1.0)
                torch.nn.utils.clip_grad_norm_(critic.parameters(), 1.0)
                optimizer.step()
                changes.append(((ratio - 1) - (log - old[i])).mean().item())
        change = np.mean(changes[len(changes) * 3 // 4:])
        if not warm:  # so large steps that the policy changes by about as much as is wanted
            rate = min(max(rate * (1.5 if change < arguments.change / 1.5 else 1 / 1.5 if change > 1.5 * arguments.change else 1.0), 1e-6), 1e-3)
        with torch.no_grad():
            deviation.clamp_(math.log(0.02), math.log(0.3))
        explained = 1 - ((gain[mask]).var() / ((gain + value)[mask]).var()).item()
        if k % 5 == 0:
            say(f"{k:4d} {(time.time() - begun) / 60:5.0f} min: worth {reward.sum(1).mean():6.2f}, {tell(played['outcome'])} | "
                f"critic {explained:.2f}, change {change:.4f} at {rate:.0e}, deviation {deviation.exp().mean():.3f}")
        if k % arguments.every == 0:
            tried = games.play(policy, 0.0, 0.0, arguments.rates, 96, 3, VALIDATE)["outcome"]
            now = score(tried, arguments.rates)
            say(f"     validation: {now:.3f} (best {best:.3f}): {tell(tried)}")
            if now > best:
                best = now
                save(policy, arguments.out / "best.weights")
            save(policy, arguments.out / "last.weights")
            torch.save({"policy": policy.state_dict(), "critic": critic.state_dict(), "deviation": deviation, "optimizer": optimizer.state_dict(),
                        "iteration": k, "best": best, "rate": rate}, arguments.out / "last.pt")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--library", type=pathlib.Path, required=True, help="libplay_catch_learn of the build")
    parser.add_argument("--out", type=pathlib.Path, required=True)
    parser.add_argument("--hours", type=float, default=8.0, help="of the second part")
    parser.add_argument("--resume", action="store_true", help="go on from last.pt")
    parser.add_argument("--imitated", type=pathlib.Path, help="an imitation.pt to begin with, instead of imitating")
    parser.add_argument("--threads", type=int, default=8)
    parser.add_argument("--throws", type=int, default=480, help="for each step of the learning")
    parser.add_argument("--imitations", type=int, default=7)
    parser.add_argument("--imitation-batches", type=int, default=3000)
    parser.add_argument("--epochs", type=int, default=5)
    parser.add_argument("--warm-up", type=int, default=6)
    parser.add_argument("--every", type=int, default=10)
    parser.add_argument("--rate", type=float, default=5e-5)
    parser.add_argument("--change", type=float, default=0.008, help="of the policy in one step of the learning (KL)")
    parser.add_argument("--deviation", type=float, default=0.08)
    parser.add_argument("--curious", type=float, default=0.0)
    parser.add_argument("--rates", type=float, nargs=3, default=[2.0, 3.0, 0.02], help="the cost of a second in the net, a touch, a changed action")
    arguments = parser.parse_args()
    arguments.out.mkdir(parents=True, exist_ok=True)
    torch.manual_seed(1)

    games = Games(arguments.library, arguments.threads)
    policy = layers(games.seen, 128, 128, games.actions, last=0.01)
    critic = layers(games.seen + games.truth, 256, 256, 1)
    deviation = torch.nn.Parameter(torch.full((games.actions,), math.log(arguments.deviation)))
    log = open(arguments.out / "log.txt", "a", buffering=1)

    def say(text):
        print(text, flush=True)
        log.write(text + "\n")

    say(json.dumps(vars(arguments), default=str))
    state = {}
    if arguments.resume:
        state = torch.load(arguments.out / "last.pt", weights_only=False)
        policy.load_state_dict(state["policy"])
        critic.load_state_dict(state["critic"])
        deviation.data = state["deviation"].data
    elif arguments.imitated:
        policy.load_state_dict(torch.load(arguments.imitated, weights_only=True)["policy"])
    else:
        imitate(games, policy, arguments, say)
        save(policy, arguments.out / "imitation.weights")
        torch.save({"policy": policy.state_dict()}, arguments.out / "imitation.pt")
    improve(games, policy, critic, deviation, arguments, say, state)


if __name__ == "__main__":
    main()
