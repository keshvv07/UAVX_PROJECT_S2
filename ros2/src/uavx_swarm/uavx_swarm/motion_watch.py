"""Outcome of one guarded flight leg: reached, still progressing, or stalled.

Before this module the companion stopped every leg after a flat 30 s and reported it with
the same `motion_done` signal as an arrival, so the GCS could not tell a relay that had
stopped 14 m short from one on station and kept re-issuing the identical leg (MOVE:220 to
MOVE:241 for UAV6 at T9). A leg now ends in one of two explicit outcomes:

  reached   within the leg's arrival radius (3-D) and settled
  stalled   settled with no progress towards the goal for `no_progress_s`, or past a hard
            timeout sized from the leg's own length, so a long leg is never cut mid-flight
"""
from __future__ import annotations

import math
from dataclasses import dataclass

REACHED, MOVING, STALLED = "reached", "moving", "stalled"


@dataclass(frozen=True)
class WatchParams:
    speed_mps: float = 10.0          # WP_SPD
    climb_mps: float = 3.0           # WP_SPD_UP
    descent_mps: float = 2.0         # WP_SPD_DN
    overhead_s: float = 6.0          # acceleration, braking and command latency of one leg
    no_progress_s: float = 8.0       # settled this long without getting closer = stalled
    progress_m: float = 0.5          # what counts as getting closer
    min_s: float = 6.0               # never call a leg stalled before this
    min_timeout_s: float = 30.0      # the old flat watchdog, kept as the floor


class MoveWatch:
    def __init__(self, start, target, t0: float, arrival_m: float, params: WatchParams | None = None):
        self.p = params or WatchParams()
        self.target = tuple(float(v) for v in target)
        self.t0 = float(t0)
        self.arrival_m = float(arrival_m)
        start = tuple(float(v) for v in start)
        horizontal = math.dist(start[:2], self.target[:2])
        dz = self.target[2] - start[2]
        self.expected_s = (horizontal / self.p.speed_mps
                           + (dz / self.p.climb_mps if dz > 0 else -dz / self.p.descent_mps)
                           + self.p.overhead_s)
        self.timeout_s = max(self.p.min_timeout_s, 2.0 * self.expected_s + 10.0)
        self.best_m = math.dist(start, self.target)
        self.best_t = self.t0
        self.error_m = self.best_m
        self.reason = ""

    def update(self, t: float, pos, settled: bool) -> str:
        self.error_m = math.dist(tuple(pos), self.target)
        if self.error_m <= self.arrival_m and settled:
            return REACHED
        if self.error_m < self.best_m - self.p.progress_m:
            self.best_m, self.best_t = self.error_m, t
        elapsed = t - self.t0
        if settled and elapsed >= self.p.min_s and t - self.best_t >= self.p.no_progress_s:
            self.reason = "no progress"
            return STALLED
        if elapsed >= self.timeout_s:
            self.reason = "timeout"
            return STALLED
        return MOVING
