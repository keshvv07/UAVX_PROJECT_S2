"""Admission checks for Gazebo motion commands, using the healthy radio model."""
from __future__ import annotations

import math
from functools import lru_cache

from .radio_model import PLANNING_LINK_FRACTION, predict_pdr
from .world_map import (APRON_OPS_CEILING_M, APRON_OPS_MARGIN_M, APRON_OPS_SEPARATION_M,
                        FENCE_SEGMENT_MARGIN_M)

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
        # 94 m at R_COMM 100 m; scales with R_COMM (radio_model.PLANNING_LINK_FRACTION).
        self.max_link_m = relay.radio.max_range_m * PLANNING_LINK_FRACTION
        # Per-plan memoization lives on this instance and is cleared at each batch.
        self.link_safe = lru_cache(maxsize=4096)(self._link_safe)
        self.pair_safe = lru_cache(maxsize=4096)(self._pair_safe)
        self.link_live = lru_cache(maxsize=4096)(self._link_live)

    def clear_cache(self) -> None:
        self.link_safe.cache_clear()
        self.pair_safe.cache_clear()
        self.link_live.cache_clear()

    @staticmethod
    def apron_climb_alt(goal_alt: float) -> float:
        """Stage below the apron ceiling, leaving room for take-off tracking error."""
        return min(goal_alt, APRON_OPS_CEILING_M - 8.0)

    def apron_exit(self, pos: Point, goal: Point, clearance_m: float, max_leg_m: float) -> Span | None:
        """Find a clear horizontal exit before the aircraft climbs to relay altitude.

        Use a pad-aligned path through a fence opening. An exit is also used as a
        reservation when checking whether another pad can launch alongside it.
        """
        world = self.relay.map
        if not world or not world.in_apron_ops(*pos) or world.in_apron_ops(*goal):
            return None
        x, y, z = pos
        x0, x1, y0, y1 = world.apron_box
        offset = APRON_OPS_MARGIN_M + self.separation_m + 5.0
        ends = [(max(x - max_leg_m, x0 - offset), y, z),
                (min(x + max_leg_m, x1 + offset), y, z),
                (x, max(y - max_leg_m, y0 - offset), z),
                (x, min(y + max_leg_m, y1 + offset), z)]
        # Lane exit first: out through the front edge and away from the other half of the apron.
        lane = 1.0 if y > (y0 + y1) / 2.0 else -1.0
        lane_end = (min(x + max_leg_m, x1 + offset), y + lane * 22.0, z)
        for end in [lane_end] + sorted(ends, key=lambda p: math.dist(p, goal)):
            if not world.in_apron_ops(*end) and self.free((pos, end), clearance_m):
                return pos, end
        return None

    def _link_safe(self, a: Span, b: Span, gcs_link: bool = False) -> bool:
        if any(math.dist(p, q) > self.max_link_m for p in a for q in b):
            return False
        return all(predict_pdr(self.relay.radio, p, q, gcs_link, self.relay.map)
                   >= self.relay.p.min_planned_pdr
                   for p in samples(a, 8.0) for q in samples(b, 8.0))

    def _link_live(self, a: Span, b: Span, gcs_link: bool = False) -> bool:
        """A link the radio itself would hold up (range cutoff, link-up PDR), without the
        planning margin. Used only to protect working radio paths while healing."""
        radio = self.relay.radio
        if any(math.dist(p, q) > radio.max_range_m - 0.5 for p in a for q in b):
            return False
        return all(predict_pdr(radio, p, q, gcs_link, self.relay.map) >= radio.link_up_pdr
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
        world = self.relay.map
        ops = world is not None and getattr(world, "apron_ops", False)
        for p in samples(a, 2.0):
            if p[2] < 1.0:
                continue
            for q in samples(b, 2.0):
                if q[2] < 1.0:
                    continue
                d = math.dist(p, q)
                if d >= limit + 2.0:
                    continue
                # Two pad operations on the organisers' 6 m pad grid (world_map APRON_OPS_*).
                if ops and d >= APRON_OPS_SEPARATION_M and world.in_apron_ops(*p) and world.in_apron_ops(*q):
                    continue
                return False
        return True

    def free(self, span: Span, clearance_m: float, departure_pad=None, landing_pad=None) -> bool:
        world = self.relay.map
        if world is None:
            return True
        points = samples(span, 2.0)
        if not all(world.inside_fence(*p) for p in points):
            return False
        if not world.fence_is_convex:
            # Keep FENCE_SEGMENT_MARGIN_M from a non-convex fence (the apron corner), except
            # within that distance of the leg's start, so an aircraft near an edge can leave it.
            margin = FENCE_SEGMENT_MARGIN_M
            if not all(world.inside_fence(*p, margin=margin) for p in points
                       if math.dist(p[:2], span[0][:2]) > margin):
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

    def reach(self, spans: dict[str, Span], mover: str | None = None, live: bool = False) -> set[str]:
        """Aircraft connected to the GCS over all of their spans: through certified planning
        links, or with `live` through links the radio would keep up."""
        root = (self.gcs, self.gcs)
        reached = set()
        frontier = [(None, root)]
        while frontier:
            parent_id, parent = frontier.pop()
            gcs_link = parent_id is None
            for uid, span in spans.items():
                if uid in reached:
                    continue
                if live:
                    linked = self.link_live(parent, span, gcs_link)
                else:
                    linked = (self.link_safe(parent, span, gcs_link)
                              or (mover is not None and uid == mover
                                  and self._link_recovers(span, parent, gcs_link))
                              or (mover is not None and parent_id == mover
                                  and self._link_recovers(parent, span, gcs_link)))
                if linked:
                    reached.add(uid)
                    frontier.append((uid, span))
        return reached

    def allows(self, spans: dict[str, Span], mover: str, protected=(), heal: bool = False) -> bool:
        """Admit `mover`'s span if separation holds and every aircraft stays connected.

        With `heal`, a formation the planning model already shows split (a position error,
        a relay that left on its own) does not freeze everybody. A move is then admitted
        only if it keeps every aircraft connected through certified links still connected,
        never cuts a radio path that is live now (range cutoff and link-up PDR, without the
        planning margin), and, for a mover that is cut off, closes on the connected part.
        In the seed-42 run the strict rule rejected every home leg from t=936 s because a
        14 m estimate error put UAV4-UAV6 at 100.3 m in the model.
        """
        movement = spans[mover]
        if not all(self.pair_safe(movement, other) for other in protected):
            return False
        if not all(self.pair_safe(movement, other) for uid, other in spans.items() if uid != mover):
            return False
        reached = self.reach(spans, mover)
        if len(reached) == len(spans):
            return True
        if not heal:
            return False
        # Heal only a formation that is split at the aircraft's present positions. Long legs
        # still in progress can make a whole formation look split span by span; that case
        # keeps the strict rule.
        static = {uid: (span[0], span[0]) for uid, span in spans.items()}
        certified_now = self.reach(static, None)
        if len(certified_now) == len(spans):
            return False
        if not (certified_now - {mover}) <= reached:
            return False                     # it would cut off a certified aircraft
        live_now = self.reach(static, live=True)
        live_after = self.reach(spans, live=True)
        if not (live_now - {mover}) <= live_after:
            return False                     # it would cut a radio path that works now
        if mover in live_now:
            return mover in live_after and (mover not in certified_now or mover in reached)
        start = movement[0]
        anchors = [self.gcs] + [spans[uid][0] for uid in live_now]
        gap_now = min(math.dist(start, a) for a in anchors)
        gap_end = min(math.dist(movement[1], a) for a in anchors)
        return gap_end < gap_now - 1.0
