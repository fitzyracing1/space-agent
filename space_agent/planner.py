"""Path planning, deliberately tiny: try the straight line, then a route along the station's spine (y=0, z=0).
The planner only PROPOSES a path. The safety layer validates every segment of it independently."""
from __future__ import annotations

from .config import World
from .geometry import Vec, sample_segment


def _segment_ok(world: World, a: Vec, b: Vec) -> bool:
    if world.keepout_on_segment(a, b):
        return False
    return all(world.module_at(p) is not None for p in sample_segment(a, b))


def plan_path(world: World, start: Vec, target: Vec) -> list[Vec]:
    direct = [start, target]
    if _segment_ok(world, start, target):
        return direct
    spine_a, spine_b = (start[0], 0.0, 0.0), (target[0], 0.0, 0.0)
    for cand in ([start, spine_a, spine_b, target], [start, spine_a, target], [start, spine_b, target]):
        dedup = [cand[0]] + [p for i, p in enumerate(cand[1:], 1) if p != cand[i - 1]]
        if len(dedup) >= 2 and all(_segment_ok(world, a, b) for a, b in zip(dedup, dedup[1:])):
            return dedup
    return direct  # no safe route found: hand the straight line to the safety layer, which will say why it fails
