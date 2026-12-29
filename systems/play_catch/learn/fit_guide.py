#!/usr/bin/env python3
"""Fits the guide (../inc/play_catch/guide.h) to throws that explore_throws has pushed at random, and writes it into the file of the stroke.

From the last step to the first: where a throw goes is linear in what is seen at a step and in the push that is given there. What later pushes did is
taken off by what is already known of them, so that each step says where the ball would go if nobody pushed any more.
"""
import argparse
import pathlib

import numpy as np

AT = [0.02, 0.15, 0.30, 0.45, 0.60, 0.72]  # s, as in explore_throws.cpp
RIDGES = [20, 50, 100, 200, 400, 800, 1600]
WILD = 1.3        # m: farther astray it was no throw
TOO_FAR = 0.07    # m: so much too far it is aimed, as more throws fall short than fly over
PARTS = 10


def load(path):
    raw = path.read_bytes()
    seeds, throws, steps, seen = np.frombuffer(raw, np.int32, 4)
    rows = np.frombuffer(raw, np.float32, offset=16).reshape(seeds * throws, -1).astype(float)
    return rows[:, :-4].reshape(len(rows), steps, seen + 2), rows[:, -4:], np.repeat(np.arange(seeds), throws)


def ridge(x, y, weight, seen):
    middle, spread = x.mean(0), x.std(0)
    spread = np.where(spread < 1e-9, 1e9, spread)
    z, weights = (x - middle) / spread, np.full(x.shape[1], float(weight))
    weights[:2], weights[seen:] = 1.0, 0.01  # the pushes were drawn at random: their effect needs no holding back
    slope = np.linalg.solve(z.T @ z + np.diag(weights), z.T @ (y - y.mean(0))) / spread[:, None]
    return slope, y.mean(0) - middle @ slope


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stroke", type=pathlib.Path)
    parser.add_argument("throws", type=pathlib.Path, nargs="+")
    arguments = parser.parse_args()
    steps, how, rally = (np.concatenate(each) for each in zip(*map(load, arguments.throws)))
    good = (how[:, 3] > 0) & (how[:, 2] == 0) & (np.abs(how[:, :2]) < WILD).all(1)
    steps, goes, part = steps[good], how[good, :2].copy(), rally[good] % PARTS  # a rally is in one part: its throws are alike
    seen, text = steps.shape[2] - 2, []
    for k in reversed(range(len(AT))):
        there = ~np.isnan(steps[:, k]).any(1)
        x, y, p = steps[there, k], goes[there], part[there]
        off = []
        for weight in RIDGES:
            left = np.zeros_like(y)
            for held in range(PARTS):
                slope, offset = ridge(x[p != held], y[p != held], weight, seen)
                left[p == held] = y[p == held] - x[p == held] @ slope - offset
            off.append(left.std(0))
        best = np.argmin(off, 0)
        fits = [ridge(x, y, RIDGES[best[c]], seen) for c in (0, 1)]
        slope = np.stack([fits[c][0][:, c] for c in (0, 1)], 1)
        offset = np.array([fits[c][1][c] for c in (0, 1)]) - [TOO_FAR, 0]
        effect = np.array([slope[seen, 0], slope[seen + 1, 1]])
        print(f"{AT[k]:.2f} s: {len(y)} throws, sd {y.std(0).round(3)} m, not foreseen {np.min(off, 0).round(3)} m, a push of 1 m/s moves it {effect.round(2)} m")
        goes[there] -= x[:, seen:] * effect
        numbers = lambda values: "[" + ", ".join(f"{value:.4g}" for value in values) + "]"
        text.insert(0, f"\n[[aim.steps]]\nat = {AT[k]}\noffset = {numbers(offset)}\npush = {numbers([1 / effect[0], 0, 0, 1 / effect[1]])}\n"
                       f"too_far = {numbers(slope[:seen, 0])}\ntoo_left = {numbers(slope[:seen, 1])}\n")
    begins = arguments.stroke.read_text().split("\n[[aim.steps]]")[0].rstrip("\n")
    arguments.stroke.write_text(begins + "\n" + "".join(text))


if __name__ == "__main__":
    main()
