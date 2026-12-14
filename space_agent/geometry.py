"""Tiny geometry helpers: boxes, segments, distances. Metres, right-handed, all in the sim's own frame."""
from __future__ import annotations

import math
from dataclasses import dataclass

Vec = tuple[float, float, float]
EPS = 1e-9


def sub(a: Vec, b: Vec) -> Vec:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def add(a: Vec, b: Vec) -> Vec:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def scale(a: Vec, k: float) -> Vec:
    return (a[0] * k, a[1] * k, a[2] * k)


def norm(a: Vec) -> float:
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def dist(a: Vec, b: Vec) -> float:
    return norm(sub(a, b))


def as_vec(v) -> Vec:
    x, y, z = v
    return (float(x), float(y), float(z))


@dataclass(frozen=True)
class Box:
    """Axis-aligned box with closed faces (touching a face counts as inside / as a hit)."""
    name: str
    lo: Vec
    hi: Vec

    def contains(self, p: Vec, tol: float = 1e-6) -> bool:
        return all(self.lo[i] - tol <= p[i] <= self.hi[i] + tol for i in range(3))

    def hits_segment(self, a: Vec, b: Vec) -> bool:
        """Slab test: does the closed segment a-b touch this closed box?"""
        t0, t1 = 0.0, 1.0
        d = sub(b, a)
        for i in range(3):
            if abs(d[i]) < EPS:
                if a[i] < self.lo[i] - EPS or a[i] > self.hi[i] + EPS:
                    return False
            else:
                ta, tb = (self.lo[i] - a[i]) / d[i], (self.hi[i] - a[i]) / d[i]
                if ta > tb:
                    ta, tb = tb, ta
                t0, t1 = max(t0, ta), min(t1, tb)
                if t0 > t1 + EPS:
                    return False
        return True


def sample_segment(a: Vec, b: Vec, step: float = 0.05):
    """Points along a-b, at most step apart, both ends included."""
    n = max(1, int(math.ceil(dist(a, b) / step)))
    for i in range(n + 1):
        t = i / n
        yield add(a, scale(sub(b, a), t))
