#!/usr/bin/env python3
"""Trains the network that holds the net (../inc/play_catch/flow_planner.h): it first imitates the teacher, then improves by trial (PPO).

It learns from whole games of a few throws, so that its memory learns what to keep from one throw to the next. The games are played in C++ (learn.cpp); here is only the learning. See README.md.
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
CAUGHT, BACK, MISS, IN_NET, TOUCHED, KID, RISE = range(7)
MAGIC = 0x32574350
LAST_MISS = 3  # the last inputs say how the last throw went: a network without a memory is not told


class Games:
    def __init__(self, library, threads):
        self.library, self.threads = ctypes.CDLL(str(library)), threads
        self.library.pc_open.restype = ctypes.c_void_p
        self.files = ctypes.c_void_p(self.library.pc_open(str(SOURCE).encode()))
        if not self.files:
            raise SystemExit("the configuration of play_catch cannot be read")
        sizes = (ctypes.c_int * 6)()
        self.library.pc_sizes(sizes)
        self.seen, self.truth, self.actions, self.steps, self.outcome, self.world = sizes

    def play(self, policy, deviation, taught, arguments, games, first_seed):
        """What was played, game by game: [game, step, value], `mask` where there is a step and `ends` at the last step of a throw."""
        throws = arguments.each
        n = games * throws
        out = {name: np.zeros((n, self.steps, width), np.float32) for name, width in
               (("seen", self.seen), ("truth", self.truth), ("action", self.actions), ("teacher", self.actions), ("reward", 1))}
        outcome, steps = np.zeros((n, self.outcome), np.float32), np.zeros(n, np.int32)
        sizes, weights = policy.flat()
        pointer = lambda a: a.ctypes.data_as(ctypes.c_void_p)
        sizes, weights = np.array(sizes, np.int32), np.ascontiguousarray(weights, np.float32)
        deviation, rates = np.broadcast_to(np.float32(deviation), self.actions).copy(), np.array(arguments.rates, np.float32)
        self.library.pc_play(self.files, pointer(sizes), len(sizes), policy.memory, pointer(weights), pointer(deviation), ctypes.c_float(taught),
                             pointer(rates), ctypes.c_float(arguments.strength), games, throws, ctypes.c_uint(first_seed), self.threads,
                             *(pointer(out[k]) for k in ("seen", "truth", "action", "teacher", "reward")), pointer(outcome), pointer(steps))
        mask = np.arange(self.steps)[None] < steps[:, None]
        out["ends"] = (np.arange(self.steps)[None] == steps[:, None] - 1)[..., None]
        mask = mask.reshape(games, -1)
        order = np.argsort(~mask, axis=1, kind="stable")[:, :mask.sum(1).max()]  # the steps of a game one after the other
        played = {k: torch.from_numpy(np.take_along_axis(v.reshape(games, mask.shape[1], -1), order[..., None], 1)) for k, v in out.items()}
        played["mask"] = torch.from_numpy(np.take_along_axis(mask, order, 1))
        played["reward"], played["ends"] = played["reward"][..., 0], played["ends"][..., 0]
        return played, outcome


def layers(*sizes, last=1.0):
    net = []
    for k, (a, b) in enumerate(zip(sizes, sizes[1:])):
        linear = torch.nn.Linear(a, b)
        torch.nn.init.orthogonal_(linear.weight, last if k == len(sizes) - 2 else math.sqrt(2))
        torch.nn.init.zeros_(linear.bias)
        net += [linear, torch.nn.Tanh()]
    return torch.nn.Sequential(*net[:-1])


class Policy(torch.nn.Module):
    """../src/network.cpp. `guess` reads the world's values from the memory; it only helps to learn what is worth remembering."""

    def __init__(self, seen, actions, memory, world):
        super().__init__()
        self.seen, self.memory = seen, memory
        self.net = layers(seen + memory, 128, 128, actions, last=0.01)
        with torch.no_grad():
            self.net[0].weight[:, seen if memory else seen - LAST_MISS:] = 0
        if memory:
            self.gru, self.guess = torch.nn.GRU(seen, memory, batch_first=True), torch.nn.Linear(memory, world)

    def forward(self, seen):
        """Of whole games: the actions, and what the memory held."""
        if not self.memory:
            told = torch.ones(self.seen)
            told[-LAST_MISS:] = 0
            return self.net(seen * told), None
        held = self.gru(seen)[0]
        return self.net(torch.cat([seen, held], -1)), held

    def linear(self):
        return [m for m in self.net if isinstance(m, torch.nn.Linear)]

    def parts(self):
        """The weights in the order of the file."""
        parts = [w for m in self.linear() for w in (m.weight, m.bias)]
        if self.memory:
            parts += [self.gru.weight_ih_l0, self.gru.weight_hh_l0, self.gru.bias_ih_l0, self.gru.bias_hh_l0]
        return parts

    def flat(self):
        linear = self.linear()
        return [self.seen] + [m.out_features for m in linear], np.concatenate([w.detach().numpy().ravel() for w in self.parts()])

    def save(self, path):
        sizes, weights = self.flat()
        path.write_bytes(struct.pack(f"<{3 + len(sizes)}I", MAGIC, self.memory, len(sizes), *sizes) + weights.astype("<f4").tobytes())

    def begin_with(self, path):
        """Does what the network of that file does. If that one has no memory and this one has, this one does not listen to it yet."""
        raw = path.read_bytes()
        magic, memory, count = struct.unpack_from("<3I", raw)
        sizes = list(struct.unpack_from(f"<{count}I", raw, 12))
        if magic != MAGIC or sizes != self.flat()[0] or memory not in (0, self.memory):
            raise SystemExit(f"{path} is not a network of this shape")
        weights = torch.from_numpy(np.frombuffer(raw, "<f4", offset=12 + 4 * count).copy())
        with torch.no_grad():
            for part in self.parts() if memory else self.parts()[:2 * len(self.linear())]:
                shape = list(part.shape)
                if part is self.net[0].weight:
                    shape[1] = self.seen + memory
                    part.zero_()
                size = math.prod(shape)
                part[..., :shape[-1]] = weights[:size].reshape(shape)
                weights = weights[size:]


def tell(outcome):
    o = outcome[outcome[:, KID] < 9]  # that were thrown
    back = o[:, BACK] > 0
    return (f"{100 * back.mean():5.1f} % back, {100 * (o[:, CAUGHT] > 0).mean():5.1f} % in the net, {100 * o[:, TOUCHED].mean():4.1f} % touched, "
            f"{np.median(o[back, IN_NET]) if back.any() else 0:.2f} s in the net, "
            f"climbs {np.median(o[back, RISE]) if back.any() else 0:.2f} m, miss {np.median(o[:, MISS]):.2f} m, kid {o[:, KID].min():.2f} m")


def score(outcome, rates):
    """What a set of weights is kept for."""
    o = outcome[outcome[:, KID] < 9]
    return float((o[:, BACK] - 0.1 * rates[0] * np.minimum(o[:, IN_NET], 2) + 0.1 * rates[3] * np.minimum(o[:, RISE], 1) - 0.5 * o[:, TOUCHED] - 2 * np.maximum(0, 2.5 - o[:, KID])).mean())


def world_of(games, played):
    return played["truth"][..., -games.world:]


def imitate(games, policy, arguments, say):
    all_played = []
    optimizer = torch.optim.Adam(policy.parameters(), 1e-3)
    for k in range(arguments.imitations):
        taught = max(0.0, 1.0 - 0.35 * k)
        played, outcome = games.play(policy, 0.06, taught, arguments, 80, TRAIN + 10_000_000 + k * 10_000)
        all_played.append(played)
        for g in optimizer.param_groups:
            g["lr"] = 1e-3 if k + 1 < arguments.imitations else 5e-4
        for _ in range(arguments.imitation_batches):
            part = all_played[np.random.randint(len(all_played))]
            i = torch.randint(len(part["seen"]), (8,))
            mask = part["mask"][i]
            said, held = policy(part["seen"][i])
            off = (said - part["teacher"][i])[mask].square().mean()
            loss = off
            if policy.memory:
                loss = loss + 0.1 * (policy.guess(held) - world_of(games, part)[i])[mask].square().mean()
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
        say(f"imitation {k}: off by {off.item() ** 0.5:.3f}; the teacher flew {100 * taught:.0f} %: {tell(outcome)}")


def remember(games, policy, arguments, say):
    """Teaches the memory to tell the world's values. It needs many worlds: from the few of one step of improve() it would learn those by heart."""
    size = 100
    parts = [games.play(policy, arguments.deviation, 0.0, arguments, size, TRAIN + 20_000_000 + 1000 * k)[0]
             for k in range(math.ceil(arguments.worlds / size))]
    longest = max(part["seen"].shape[1] for part in parts)
    longer = lambda a: torch.nn.functional.pad(a, (0, 0) * (a.dim() - 2) + (0, longest - a.shape[1]))
    seen, truth, mask, ends = (torch.cat([longer(part[k]) for part in parts]) for k in ("seen", "truth", "mask", "ends"))
    world = truth[..., -games.world:]
    held_out = len(seen) // 10
    memory = [*policy.gru.parameters(), *policy.guess.parameters()]
    optimizer = torch.optim.Adam(memory, 2e-3)
    slower = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, arguments.memory_batches)
    for _ in range(arguments.memory_batches):
        i = held_out + torch.randint(len(seen) - held_out, (32,))
        loss = (policy.guess(policy.gru(seen[i])[0]) - world[i])[mask[i]].square().mean()
        optimizer.zero_grad()
        loss.backward()
        torch.nn.utils.clip_grad_norm_(memory, 1.0)
        optimizer.step()
        slower.step()
    with torch.no_grad():
        i = slice(held_out)
        wrong = (policy.guess(policy.gru(seen[i])[0]) - world[i]).square()
        number = ends[i].cumsum(1)
        for n in range(1, arguments.each + 1):
            known = 1 - wrong[ends[i] & (number == n)].mean(0) / world[i][:, 0].square().mean(0)
            say(f"after {n} throws it knows of worlds that it has not seen " + " ".join(f"{100 * max(0.0, one):.0f}" for one in known.tolist()) + " %")


def improve(games, policy, critic, deviation, arguments, say, state):
    memory = [*policy.gru.parameters(), *policy.guess.parameters()] if policy.memory else []
    optimizer = torch.optim.Adam([{"params": policy.net.parameters()}, {"params": [deviation]}, {"params": critic.parameters()}, {"params": memory}],
                                 3e-4, eps=1e-5)
    if "optimizer" in state:
        optimizer.load_state_dict(state["optimizer"])
    best, begun, last = state.get("best", -1e9), time.time(), state.get("iteration", -1)
    k, rate = last, state.get("rate", arguments.rate)
    while time.time() - begun < arguments.hours * 3600:
        k += 1
        played, outcome = games.play(policy, deviation.detach().exp().numpy(), 0.0, arguments, arguments.throws // arguments.each, TRAIN + k * 1000)
        seen, action, reward, mask, ends = (played[name] for name in ("seen", "action", "reward", "mask", "ends"))
        all_seen, world = torch.cat([seen, played["truth"]], 2), world_of(games, played)
        with torch.no_grad():
            value = critic(all_seen)[..., 0] * mask
            gain, ahead = torch.zeros_like(value), torch.zeros(len(value))
            for t in reversed(range(value.shape[1])):
                goes_on = ~ends[:, t]  # each throw is judged by itself
                later = value[:, t + 1] * goes_on if t + 1 < value.shape[1] else torch.zeros(len(value))
                ahead = (reward[:, t] + 0.995 * later - value[:, t] + 0.995 * 0.97 * ahead * goes_on) * mask[:, t]
                gain[:, t] = ahead
            old = torch.distributions.Normal(policy(seen)[0], deviation.exp()).log_prob(action).sum(2)
        target = gain + value
        g = (gain - gain[mask].mean()) / (gain[mask].std() + 1e-6)
        warm = k < arguments.warm_up  # the critic alone, until it knows the policy
        for group, its in zip(optimizer.param_groups, (0.0 if warm else rate, 0.0 if warm else rate, 5e-4, 0.0 if warm else rate)):
            group["lr"] = its
        changes = []
        for _ in range(arguments.epochs):
            for i in torch.randperm(len(seen)).split(max(1, len(seen) // 8)):
                m = mask[i]
                said, held = policy(seen[i])
                now = torch.distributions.Normal(said[m], deviation.exp())
                log = now.log_prob(action[i][m]).sum(1)
                ratio = (log - old[i][m]).exp()
                gained = torch.min(ratio * g[i][m], ratio.clamp(0.8, 1.2) * g[i][m]).mean()
                off = (critic(all_seen[i][m])[:, 0] - target[i][m]).square().mean()
                loss = -gained + 0.25 * off
                if policy.memory:
                    loss = loss + arguments.guess * (policy.guess(held[m]) - world[i][m]).square().mean()
                optimizer.zero_grad()
                loss.backward()
                torch.nn.utils.clip_grad_norm_([*policy.net.parameters(), deviation], 1.0)
                torch.nn.utils.clip_grad_norm_(critic.parameters(), 1.0)
                if memory:
                    torch.nn.utils.clip_grad_norm_(memory, 1.0)
                optimizer.step()
                changes.append(((ratio - 1) - (log - old[i][m])).mean().item())
        change = np.mean(changes[len(changes) * 3 // 4:])
        if not warm:  # so large steps that the policy changes by about as much as is wanted
            rate = min(max(rate * (1.5 if change < arguments.change / 1.5 else 1 / 1.5 if change > 1.5 * arguments.change else 1.0), 1e-6), 1e-3)
        with torch.no_grad():
            deviation.clamp_(math.log(0.02), math.log(0.3))
        explained = 1 - (gain[mask].var() / target[mask].var()).item()
        if k % 5 == 0:
            say(f"{k:4d} {(time.time() - begun) / 60:5.0f} min: worth {reward.sum() / ends.sum():6.2f}, {tell(outcome)} | "
                f"critic {explained:.2f}, change {change:.4f} at {rate:.0e}, deviation {deviation.exp().mean():.3f}")
        if k % arguments.every == 0:
            tried = games.play(policy, 0.0, 0.0, arguments, 96, VALIDATE)[1]
            now = score(tried, arguments.rates)
            say(f"     validation: {now:.3f} (best {best:.3f}): {tell(tried)}")
            if now > best:
                best = now
                policy.save(arguments.out / "best.weights")
            policy.save(arguments.out / "last.weights")
            torch.save({"policy": policy.state_dict(), "critic": critic.state_dict(), "deviation": deviation, "optimizer": optimizer.state_dict(),
                        "iteration": k, "best": best, "rate": rate}, arguments.out / "last.pt")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--library", type=pathlib.Path, required=True, help="libplay_catch_learn of the build")
    parser.add_argument("--out", type=pathlib.Path, required=True)
    parser.add_argument("--hours", type=float, default=8.0, help="of the second part")
    parser.add_argument("--resume", action="store_true", help="go on from last.pt")
    parser.add_argument("--begin", type=pathlib.Path, help="a file of weights to begin with, instead of imitating")
    parser.add_argument("--memory", type=int, default=32, help="values that it remembers; 0: none")
    parser.add_argument("--strength", type=float, default=1.0, help="how far off the worlds are (worlds.h); 0: always that of the file")
    parser.add_argument("--each", type=int, default=4, help="throws in a game")
    parser.add_argument("--worlds", type=int, default=1200, help="from which the memory learns first, if it begins with a file")
    parser.add_argument("--memory-batches", type=int, default=2000)
    parser.add_argument("--guess", type=float, default=0.05, help="the weight of telling the world's values from the memory")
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
    parser.add_argument("--rates", type=float, nargs=4, default=[2.0, 4.0, 0.02, 3.0],
                        help="the cost of a second in the net, a touch, a changed action; the worth of a metre that the ball climbs from the net")
    arguments = parser.parse_args()
    arguments.out.mkdir(parents=True, exist_ok=True)
    torch.manual_seed(1)
    np.random.seed(1)

    games = Games(arguments.library, arguments.threads)
    policy = Policy(games.seen, games.actions, arguments.memory, games.world)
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
    elif arguments.begin:
        policy.begin_with(arguments.begin)
        if policy.memory:
            remember(games, policy, arguments, say)
    else:
        imitate(games, policy, arguments, say)
        policy.save(arguments.out / "imitation.weights")
    improve(games, policy, critic, deviation, arguments, say, state)


if __name__ == "__main__":
    main()
