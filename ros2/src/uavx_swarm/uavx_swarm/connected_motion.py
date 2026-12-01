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

    def _link_recovers(self, move: Span, peer: Span, gcs_link: bool) -> bool:
        """Let one aircraft restore the planning margin on an existing link."""
        if peer[0] != peer[1]:
            return False
        anchor = peer[0]
        start, end = move
        recovery_limit = (self.max_link_m + self.relay.radio.max_range_m) / 2
        if not (self.max_link_m < math.dist(start, anchor) <= recovery_limit
                and math.dist(end, anchor) <= self.max_link_m):
            return False
        return all(predict_pdr(self.relay.radio, p, anchor, gcs_link, self.relay.map)
                   >= self.relay.p.min_planned_pdr for p in samples(move, 8.0))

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

    def free(self, span: Span, clearance_m: float, departure_pad=None, landing_pad=None) -> bool:
        world = self.relay.map
        if world is None:
            return True
        points = samples(span, 2.0)
        if not all(world.inside_fence(*p) for p in points):
            return False
        if all(world.free_at(*p, clearance_m) for p in points):
            return True
        start, end = span
        if start[:2] != end[:2]:
            return False
        # Position error can put a known home pad inside the inflated margin.
        # Only allow a vertical landing above a validated pad with real clearance.
        home_descent = (landing_pad is not None and end[2] == 0.0 and start[2] > end[2]
                        and math.dist(end[:2], landing_pad[:2]) <= 3.0
                        and world.free_at(*landing_pad[:2], 0.0, clearance_m))
        # A vertical departure near a pad can restore clearance lost to position
        # error. Keep at least the pad's clearance minus 2 m throughout the climb.
        pad_departure = (departure_pad is not None and math.dist(start[:2], departure_pad[:2]) <= 3.0
                         and end[2] > start[2] and world.free_at(*end, clearance_m))
        if not (home_descent or pad_departure):
            return False
        return all(world.free_at(*p, max(0.0, clearance_m - 2.0)) for p in points)

    def allows(self, spans: dict[str, Span], mover: str, protected=()) -> bool:
        movement = spans[mover]
        if not all(self.pair_safe(movement, other) for other in protected):
            return False
        if not all(self.pair_safe(movement, other) for uid, other in spans.items() if uid != mover):
            return False
        root = (self.gcs, self.gcs)
        reached = set()
        frontier = [(None, root)]
        while frontier:
            parent_id, parent = frontier.pop()
            gcs_link = parent_id is None
            for uid, span in spans.items():
                if uid in reached:
                    continue
                if (self.link_safe(parent, span, gcs_link)
                    or (uid == mover and self._link_recovers(span, parent, gcs_link))
                    or (parent_id == mover and self._link_recovers(parent, span, gcs_link))):
                    reached.add(uid)
                    frontier.append((uid, span))
        return len(reached) == len(spans)
