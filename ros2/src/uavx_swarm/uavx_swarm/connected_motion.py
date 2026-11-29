"""Admission checks for Gazebo motion commands, using the healthy radio model."""
from __future__ import annotations

import math
from functools import lru_cache

from .radio_model import predict_pdr

Point = tuple[float, float, float]
Span = tuple[Point, Point]


def samples(span: Span, step_m: float):
    a, b = span
    count = max(1, math.ceil(math.dist(a, b) / step_m))
    if a == b:
        return (a,)
    return tuple(tuple(p + (q - p) * i / count for p, q in zip(a, b))
                 for i in range(count + 1))


class MotionGate:
    """Admit a batch only if it has a connected subgraph throughout the moves.

    Aircraft can reach their goals at different times. For an edge to count, the
    endpoints of both legs must fit within the radio range (including tracking
    margin) and sampled positions along the legs must meet the planning PDR.
    Hence the graph does not rely on the relative timing of two aircraft.
    """

    def __init__(self, relay, gcs: Point, separation_m: float = 20.0):
        self.relay = relay
        self.gcs = gcs
        self.separation_m = separation_m
        self.max_link_m = relay.radio.max_range_m - 6.0
        # Per-plan memoization lives on this instance and is cleared at each batch.
        self.link_safe = lru_cache(maxsize=4096)(self._link_safe)
        self.pair_safe = lru_cache(maxsize=4096)(self._pair_safe)

    def _link_safe(self, a: Span, b: Span, gcs_link: bool = False) -> bool:
        if any(math.dist(p, q) > self.max_link_m for p in a for q in b):
            return False
        return all(predict_pdr(self.relay.radio, p, q, gcs_link, self.relay.map)
                   >= self.relay.p.min_planned_pdr
                   for p in samples(a, 8.0) for q in samples(b, 8.0))

    def _pair_safe(self, a: Span, b: Span) -> bool:
        # Include a tracking margin beyond the scored airborne separation.
        limit = self.separation_m + 3.0
        # Quick reject of well separated bounding boxes before comparing samples.
        gap = tuple(max(0.0, min(x, y) - max(s, t), min(s, t) - max(x, y))
                    for x, y, s, t in zip(*a, *b))
        if math.hypot(*gap) >= limit + 2.0:
            return True
        return all(math.dist(p, q) >= limit + 2.0
                   for p in samples(a, 2.0) if p[2] >= 1.0
                   for q in samples(b, 2.0) if q[2] >= 1.0)

    def free(self, span: Span, clearance_m: float) -> bool:
        world = self.relay.map
        if world is None:
            return True
        return all(world.inside_fence(x, y, z) and world.free_at(x, y, z, clearance_m)
                   for x, y, z in samples(span, 2.0))

    def allows(self, spans: dict[str, Span], mover: str) -> bool:
        movement = spans[mover]
        if not all(self.pair_safe(movement, other) for uid, other in spans.items() if uid != mover):
            return False
        root = (self.gcs, self.gcs)
        reached = set()
        frontier = [(root, True)]
        while frontier:
            parent, gcs_link = frontier.pop()
            for uid, span in spans.items():
                if uid not in reached and self.link_safe(parent, span, gcs_link):
                    reached.add(uid)
                    frontier.append((span, False))
        return len(reached) == len(spans)
