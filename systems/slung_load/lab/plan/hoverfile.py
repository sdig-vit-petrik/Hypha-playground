"""Writes the hover of a formation as a plan file: forces of the cables on the load -> CSV of plan.py."""
import numpy as np
from robustloop import NU, NX, P, S, T, pl


def write(path, f, load=(0, 0, 5.0), seconds=2.0):
    x = np.zeros(NX)
    x[P], x[3] = load, 1.0
    for i, force in enumerate(np.asarray(f)):
        size = np.linalg.norm(force)
        x[S(i)], x[T(i)] = -force / size, size
    count = round(seconds / pl.STEP)
    pl.Plan(pl.STEP * np.arange(count + 1), np.tile(x, (count + 1, 1)), np.zeros((count, NU))).save(path)
