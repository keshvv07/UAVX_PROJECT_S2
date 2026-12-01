"""World-frame tracking for ArduPilot's home-relative local pose.

AP_DDS publishes ``/ap/v<N>/pose/filtered`` relative to HOME, and ArduCopter moves HOME
to the vehicle's current location every time it arms. The companion converts that local
pose to the shared world frame with an offset learned against the GPS fix
(``world = local + offset``).

The seed-42 Level 5 practice run showed why that offset must not be frozen at arming:
UAV6 slid 15.6 m across the ground while it waited 575 s on its pad, and the home reset
at arming moved its local frame by the same amount. With the offset frozen, the companion
placed UAV6 14 m from where Gazebo truth and ArduPilot's own EKF put it. UAV6 sat on its
T9 relay station but never "arrived", and the GCS planned the whole return on that wrong
position.

``WorldFrame`` keeps learning the offset whenever the aircraft moves slowly enough for
GPS lag to be negligible. It re-anchors as soon as several consistent samples disagree
with the current offset, so a home reset, an EKF position reset or a re-arm on another
spot after a recharge can no longer leave a standing error. Every re-anchor is recorded.
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class FrameParams:
    alpha: float = 0.1                # EMA weight of one consistent GPS sample
    learn_max_speed_mps: float = 1.0  # above this, GPS lag (~0.1-0.2 s) would bias a sample
    jump_m: float = 1.5               # disagreement that counts as a frame change
    jump_samples: int = 3             # consistent samples needed before re-anchoring
    agree_m: float = 0.75             # those samples must agree with each other this well


class WorldFrame:
    """Offset between ArduPilot's home-relative local pose and the world ENU frame."""

    def __init__(self, params: FrameParams | None = None):
        self.p = params or FrameParams()
        self.offset: tuple[float, float] | None = None
        self.resets: list[dict] = []
        self._pending: list[tuple[float, float]] = []

    def observe(self, t: float, gps_en, local_en, speed_mps: float) -> bool:
        """Fold in one GPS fix and the local pose taken at the same time.

        Returns True when the frame was re-anchored by this sample.
        """
        sample = (float(gps_en[0]) - float(local_en[0]), float(gps_en[1]) - float(local_en[1]))
        if self.offset is None:
            self.offset = sample
            return False
        if speed_mps > self.p.learn_max_speed_mps:
            # A reset happens on the ground at arming or while the EKF holds; samples taken
            # at speed would only add lag error, so they neither update nor confirm a jump.
            self._pending.clear()
            return False
        error = math.dist(sample, self.offset)
        if error <= self.p.jump_m:
            self._pending.clear()
            a = self.p.alpha
            self.offset = ((1.0 - a) * self.offset[0] + a * sample[0],
                           (1.0 - a) * self.offset[1] + a * sample[1])
            return False
        self._pending.append(sample)
        if len(self._pending) > self.p.jump_samples:
            self._pending.pop(0)
        if len(self._pending) < self.p.jump_samples:
            return False
        mean = (sum(s[0] for s in self._pending) / len(self._pending),
                sum(s[1] for s in self._pending) / len(self._pending))
        if max(math.dist(s, mean) for s in self._pending) > self.p.agree_m:
            return False
        shift = (mean[0] - self.offset[0], mean[1] - self.offset[1])
        self.resets.append({"t": round(float(t), 3), "shift_m": [round(shift[0], 2), round(shift[1], 2)],
                            "error_m": round(math.hypot(*shift), 2)})
        self.offset = mean
        self._pending.clear()
        return True

    def world(self, local_xyz) -> tuple[float, float, float]:
        return (float(local_xyz[0]) + self.offset[0], float(local_xyz[1]) + self.offset[1],
                float(local_xyz[2]))
