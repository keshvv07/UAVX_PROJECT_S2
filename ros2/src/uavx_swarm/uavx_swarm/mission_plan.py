"""Plan survey and relay motion that maintains a path to the ground station."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from functools import lru_cache

from .connected_motion import MotionGate, Point
from .coverage import lanes
from .relay_plan import LIVE, Chain

UNAVAILABLE = {"FAILED", "LANDED", "DONE", "RECHARGE"}
ACTIVE_POI = {"PENDING", "ASSIGNED", "DETECTED"}
ARRIVAL_M = 3.0
PRIORITY_AGING_S = 120.0


@dataclass(frozen=True)
class ConnectedParams:
    max_relays: int = 4
    speed_mps: float = 5.0
    survey_alt_m: float = 0.0
    min_battery_pct: float = 30.0
    endurance_min: float = 20.0
    cruise_penalty: float = 0.3
    reserve_pct: float = 8.0
    critical_pct: float = 20.0
    recharge_max_cycles: int = 0
    separation_m: float = 20.0
    clearance_m: float = 8.0
    max_leg_m: float = 50.0
    pad_arrival_m: float = ARRIVAL_M

    @classmethod
    def from_cfg(cls, cfg: dict, battery: dict | None = None, **overrides):
        values = {k: v for k, v in (cfg or {}).items() if k in cls.__dataclass_fields__}
        for key in ("endurance_min", "cruise_penalty", "reserve_pct", "critical_pct"):
            if battery and key in battery:
                values[key] = battery[key]
        return cls(**(values | overrides))


@dataclass
class UavView:
    id: str
    pos: Point
    alt: float
    pad: tuple
    batt: float = 100.0
    state: str = "READY"
    link: str = "OK"
    connected: bool = True
    motion_done: str | None = None
    endurance_min: float | None = None
    recharges: int = 0
    battery_rth: bool = False
    reserve: bool = False

    @property
    def airborne(self) -> bool:
        return self.pos[2] >= 1.0

    @property
    def available(self) -> bool:
        return self.state not in UNAVAILABLE and self.link == "OK" and self.connected


@dataclass
class PoiView:
    id: str
    pos: tuple
    priority: int = 1
    survey_s: float = 20.0
    status: str = "PENDING"
    known_t: float = 0.0

    def effective_priority(self, t: float) -> int:
        age_steps = int(max(0.0, t - self.known_t) // PRIORITY_AGING_S)
        return self.priority + min(age_steps, max(0, 5 - self.priority))


@dataclass
class Work:
    job: PoiView
    surveyor: str
    goals: dict[str, Point]
    chain: Chain
    sector: str | None = None
    surveying: bool = False


@dataclass
class Plan:
    tasks: dict = field(default_factory=dict)
    owners: dict = field(default_factory=dict)
    events: list = field(default_factory=list)


class ConnectedPlanner:
    def __init__(self, relay, gcs_pos, params: ConnectedParams | None = None, sectors=(), spacing_m=30.0):
        self.relay = relay
        self.gcs = tuple(gcs_pos)
        self.p = params or ConnectedParams()
        self.guard = MotionGate(relay, self.gcs, self.p.separation_m)
        self.work: Work | None = None
        self.commands: dict[str, dict] = {}
        self.next_id = 0
        self.recovery: str | None = None
        self.deferred: set[tuple] = set()
        self.sectors = {s.id: lanes(s, spacing_m, inset_m=spacing_m / 2.0, start_near=self.gcs[:2])
                        for s in sectors}
        self.sweep_index = dict.fromkeys(self.sectors, 0)
        self.last_surveyor: str | None = None
        self.station_assignments: dict[str, Point] = {}
        self.blocked_work: str | None = None

    def plan(self, t: float, fleet: list[UavView], pois: list[PoiView], recall: str | None = None) -> Plan:
        out = Plan()
        active = {p.id: p for p in pois if p.status in ACTIVE_POI}
        ready = {u.id: u for u in fleet if u.available}
        loss_present = any(u.link == "LOST" or u.state in {"FAILED", "LANDED"} for u in fleet)
        if not recall:
            for uid, u in list(ready.items()):
                needs_charge = u.batt < self.p.min_battery_pct or u.batt <= self.p.critical_pct
                if (u.state == "READY" and not u.airborne and uid not in self.commands and needs_charge
                        and u.recharges < self.p.recharge_max_cycles and math.dist(u.pos[:2], u.pad[:2]) <= 3.0):
                    out.tasks[uid] = [{"id": f"RECHARGE:{u.recharges + 1}", "kind": "recharge"}]
                    del ready[uid]
        by_id = {u.id: u for u in fleet}
        # Do not replace a movement authorization until the UAV has finished or
        # the watchdog has declared it lost. An ACK alone does not prove arrival.
        for uid, cmd in list(self.commands.items()):
            u = by_id[uid]
            if u.motion_done == cmd["id"] or u.link == "LOST" or u.state in UNAVAILABLE:
                del self.commands[uid]
        new_recovery = recall or ("battery" if self._need_recharge(fleet) else None)
        if new_recovery and new_recovery != self.recovery:
            # Start recovery for idle aircraft while the motion gate protects
            # every flight leg that is already in progress.
            self.recovery = new_recovery
            if new_recovery == "battery":
                out.events.append(("CONNECTED_RECHARGE", {"reason": "reserve needed for connected return"}))
        elif self.recovery == "battery":
            returning = ready.values() if loss_present else (u for u in fleet if u.link != "LOST")
            if not any(u.airborne or u.id in self.commands for u in returning):
                self.recovery = None

        # Keep normal outage holds. Once a loss is declared, the connected fleet
        # may form a replacement route around aircraft still waiting for contact.
        separated = {u.id: u for u in fleet
                     if u.airborne and u.link != "LOST" and u.state not in UNAVAILABLE and u.id not in ready}
        if separated and not loss_present:
            return self._output(out)
        if self.recovery:
            self.work = None
            goals = self._home_goals(u for u in ready.values() if u.airborne)
            self._move_batch(ready, goals, returning=self.recovery, separated=separated)
            if self.recovery != "battery":
                for u in ready.values():
                    if not u.airborne and u.state == "READY" and u.id not in self.commands:
                        self._issue(u.id, "land", reason=self.recovery)
            return self._output(out)

        w = self.work
        if w is not None:
            invalid = not w.goals.keys() <= ready.keys()
            if invalid:
                w.surveying = False
            pending = w.goals.keys() & self.commands.keys()
            if invalid and loss_present:
                # An isolated aircraft's leg stays a keep-out without blocking a new chain.
                pending &= ready.keys()
        if w is not None and not pending:
            finished = w.sector is None and w.job.id not in active
            if invalid or finished:
                retry = active.get(w.job.id) if invalid else None
                self.work = w = self._choose(out, ready, [retry], None) if retry else None
            elif not w.surveying:
                urgent_jobs = [p for p in active.values() if w.sector
                               or p.effective_priority(t) > w.job.effective_priority(t)]
                urgent = self._choose(out, ready, self._prioritized(urgent_jobs, t), None)
                if urgent:
                    out.events.append(("PREEMPTED", {"target": w.job.id, "by": urgent.job.id}))
                    self.work = w = urgent

        if w is None:
            w = self._choose(out, ready, self._prioritized(active.values(), t), None)
            if w is None:
                w = self._choose_sweep(out, ready)
            self.work = w
        if w is None:
            # Park between batches of work through the same guarded return sequence.
            airborne = self._home_goals(u for u in ready.values() if u.airborne)
            self._move_batch(ready, airborne, returning="park", separated=separated)
            return self._output(out)

        if any(uid not in ready for uid in w.goals):
            return self._output(out)
        if not w.surveying:
            self._move_batch(ready, w.goals, work=w, separated=separated)
        # Idle aircraft may still be airborne after a chain change. Retract them
        # only through the same guard so they cannot leave a live dependency.
        spare = self._home_goals(u for u in ready.values() if u.airborne and u.id not in w.goals)
        self._move_batch(ready, spare, returning="park", separated=separated)
        at_goal = all(math.dist(ready[uid].pos, goal) <= ARRIVAL_M for uid, goal in w.goals.items())
        work_in_motion = self._work_in_motion(w)
        if not w.surveying and not work_in_motion and not at_goal and self.blocked_work != w.job.id:
            self.blocked_work = w.job.id
            out.events.append(("WORK_BLOCKED", {"target": w.job.id, "reason": "no guarded flight leg"}))
        if not w.surveying and not work_in_motion and at_goal:
            if w.sector:
                self.sweep_index[w.sector] += 1
                if self.sweep_index[w.sector] == len(self.sectors[w.sector]):
                    out.events.append(("SECTOR_COVERED", {"sector": w.sector, "uav": w.surveyor}))
                self.work = None
            else:
                w.surveying = True
                out.events.append(("SURVEYOR_DISPATCHED", {"poi_id": w.job.id, "uav": w.surveyor,
                                                           "relays": w.chain.relays}))
        return self._output(out)

    @staticmethod
    def _prioritized(pois, t: float):
        return sorted(pois, key=lambda p: (-p.effective_priority(t), p.known_t, p.id))

    def _output(self, out: Plan) -> Plan:
        out.tasks.update({uid: [task] for uid, task in self.commands.items()})
        w = self.work
        if w and w.sector is None:
            out.owners[w.job.id] = w.surveyor
            if w.surveying and w.surveyor not in out.tasks:
                goal = w.goals[w.surveyor]
                out.tasks[w.surveyor] = [{"id": w.job.id, "kind": "survey", "pos": list(goal[:2]),
                                         "alt": goal[2], "survey_s": w.job.survey_s,
                                         "priority": w.job.priority}]
        return out

    def _work_in_motion(self, work: Work) -> bool:
        return any(uid in self.commands for uid in work.goals)

    def _choose_sweep(self, out: Plan, fleet) -> Work | None:
        for sector, points in self.sectors.items():
            index = self.sweep_index[sector]
            if index >= len(points):
                continue
            job = PoiView(f"SWEEP:{sector}:{index}", points[index], priority=0)
            work = self._choose(out, fleet, [job], sector)
            if work is not None:
                return work
        return None

    def _choose(self, out: Plan, fleet, jobs, sector) -> Work | None:
        eligible = [u for u in fleet.values()
                    if u.batt >= self.p.min_battery_pct and (u.airborne or u.state == "READY")
                    and u.state != "LANDING" and self.commands.get(u.id, {}).get("kind") != "land"]
        if not eligible:
            return None
        budget = min(self.p.max_relays, len(eligible) - 1)
        for job in jobs:
            surveyors = sorted(eligible, key=lambda u: (u.reserve, u.id != self.last_surveyor, u.alt,
                                                        math.dist(u.pos[:2], job.pos[:2]), u.id))
            # A fixed survey altitude makes the geometry independent of which UAV flies.
            if self.p.survey_alt_m:
                surveyors = surveyors[:1]
            for surveyor in surveyors:
                alt = self.p.survey_alt_m or surveyor.alt
                target = (*job.pos[:2], alt)
                chain = self.relay.decide(job.id, self.gcs, target, budget)
                if chain.mode != LIVE:
                    continue
                candidates = {u.id: u for u in eligible if u.id != surveyor.id}
                regular = {uid: u for uid, u in candidates.items() if not u.reserve}
                if len(regular) >= chain.relays:
                    candidates = regular
                goals = self._reuse_stations(surveyor, target, candidates)
                if goals is None:
                    goals = self._assign_anchors(chain, candidates)
                else:
                    points = list(goals.values())
                    chain = Chain(chain.target_id, target, points, LIVE, chain.needed, chain.budget,
                                  tip=points[-1])
                goals[surveyor.id] = target
                w = Work(job, surveyor.id, goals, chain, sector)
                self.last_surveyor = surveyor.id
                self.station_assignments = {uid: point for uid, point in goals.items() if uid != surveyor.id}
                out.events.append(("CHAIN_PLANNED", chain.to_dict()))
                for u in eligible:
                    if u.reserve and u.id in goals:
                        out.events.append(("RESERVE_ASSIGNED", {"uav": u.id, "poi_id": job.id}))
                if sector is None:
                    out.events.append(("ASSIGNED", {"poi_id": job.id, "uav": surveyor.id,
                                                     "priority": job.priority, "relays_needed": chain.needed}))
                return w
            key = (job.id, budget, tuple(sorted({u.alt for u in eligible})))
            if key not in self.deferred:
                out.events.append(("WORK_DEFERRED", {"target": job.id, "budget": budget,
                                                     "reason": "no live chain to the target"}))
                self.deferred.add(key)
        return None

    def _reuse_stations(self, surveyor, target, candidates) -> dict[str, Point] | None:
        if not surveyor.airborne or not self.station_assignments:
            return None
        if any(uid not in candidates or not candidates[uid].airborne for uid in self.station_assignments):
            return None
        # Reuse positioned anchors when the next piece of work is within their
        # coverage. The normal flight guard still checks each commanded leg.
        anchors = {uid: candidates[uid].pos for uid in self.station_assignments}
        spans = {uid: (pos, pos) for uid, pos in anchors.items()}
        spans[surveyor.id] = (target, target)
        return anchors if self.guard.allows(spans, surveyor.id) else None

    def _assign_anchors(self, chain, candidates) -> dict[str, Point]:
        """Assign all relay stations together to minimize fleet travel."""
        aircraft = sorted(candidates.values(), key=lambda u: (-u.batt, u.id))
        distances = [[math.dist(u.pos, anchor) for u in aircraft] for anchor in chain.points]

        @lru_cache(maxsize=None)
        def assign(used: int) -> tuple[float, tuple[int, ...]]:
            station = used.bit_count()
            if station == len(distances):
                return 0.0, ()
            best_cost, best_indices = math.inf, ()
            for i, distance in enumerate(distances[station]):
                bit = 1 << i
                if used & bit:
                    continue
                remaining, indices = assign(used | bit)
                if distance + remaining < best_cost:
                    best_cost, best_indices = distance + remaining, (i, *indices)
            return best_cost, best_indices

        _, indices = assign(0)
        return {aircraft[i].id: anchor for i, anchor in zip(indices, chain.points)}

    def _need_recharge(self, fleet) -> bool:
        for u in fleet:
            if not (u.available and u.airborne):
                continue
            # Reserve for staged motion down the chain and a vertical descent.
            home_s = 1.5 * math.dist(u.pos[:2], u.pad[:2]) / self.p.speed_mps + u.pos[2] / 1.5 + 55.0
            home_pct = home_s * 100.0 * (1.0 + self.p.cruise_penalty) / (
                60.0 * (u.endurance_min or self.p.endurance_min))
            if u.battery_rth or u.batt <= max(self.p.critical_pct, home_pct + self.p.reserve_pct):
                return True
        return False

    def _issue(self, uid, kind, **fields):
        self.next_id += 1
        self.commands[uid] = {"id": f"MOVE:{self.next_id}", "kind": kind, **fields}

    @staticmethod
    def _home_goals(airborne):
        return {u.id: (*u.pad[:2], 10.0 if math.dist(u.pos[:2], u.pad[:2]) < 60.0 else min(u.alt, 35.0))
                for u in airborne}

    def _move_batch(self, fleet, goals, work: Work | None = None, returning: str | None = None, separated=None):
        if not goals:
            return
        self.guard.link_safe.cache_clear()
        self.guard.pair_safe.cache_clear()
        spans = {u.id: (u.pos, u.pos) for u in fleet.values() if u.airborne}
        separated = separated or {}
        protected = {uid: (u.pos, u.pos) for uid, u in separated.items()}
        for uid, command in self.commands.items():
            u = fleet.get(uid) or separated.get(uid)
            if u is None:
                # Do not assume a command in progress has cleared its span.
                return
            start = u.pos
            if command["kind"] == "move":
                end = (*command["pos"], command["alt"])
            else:
                end = (start[0], start[1], 0.0)
            (protected if uid in separated else spans)[uid] = (start, end)
        # Launch the farthest station first and keep the aircraft in formation order.
        # On recovery allow the outermost aircraft to move inward first.
        ordered = sorted(goals, key=lambda uid: (
            -math.dist(self.gcs, fleet[uid].pos if returning else goals[uid]), uid))
        next_launch = next((uid for uid in ordered
                            if not fleet[uid].airborne and uid not in self.commands), None)
        for uid in ordered:
            if uid in self.commands:
                continue
            u, goal = fleet[uid], goals[uid]
            if not u.airborne and uid != next_launch:
                continue
            if returning and math.dist(u.pos[:2], u.pad[:2]) <= self.p.pad_arrival_m:
                landing = (u.pos, (u.pos[0], u.pos[1], 0.0))
                spans[uid] = landing
                if (self.guard.free(landing, self.p.clearance_m, landing_pad=u.pad)
                        and self.guard.allows(spans, uid, protected.values())):
                    self._issue(uid, "land", reason=returning)
                else:
                    spans[uid] = (u.pos, u.pos)
                continue
            if not returning and math.dist(u.pos, goal) <= ARRIVAL_M:
                continue
            for dest in self._legs(u, goal, returning, allow_detours=returning or self.blocked_work == (
                    work.job.id if work else None)):
                if math.dist(u.pos, dest) < 0.25:
                    continue
                span = (u.pos, dest)
                spans[uid] = span
                if (self.guard.free(span, self.p.clearance_m, departure_pad=u.pad)
                        and self.guard.allows(spans, uid, protected.values())):
                    station = work is not None and uid != work.surveyor and math.dist(dest, goal) <= ARRIVAL_M
                    arrival_m = min(ARRIVAL_M, self.p.pad_arrival_m) if returning and dest[:2] == u.pad[:2] else ARRIVAL_M
                    self._issue(uid, "move", pos=list(dest[:2]), alt=dest[2], arrival_m=arrival_m,
                                takeoff=not u.airborne,
                                relay=station, serves=work.job.id if work else "",
                                scan=bool(work and work.sector and uid == work.surveyor and u.airborne))
                    break
            else:
                if u.airborne:
                    spans[uid] = (u.pos, u.pos)
                else:
                    spans.pop(uid, None)

    def _legs(self, u, goal, returning, allow_detours):
        """Candidate direct advances and short detours. Every candidate goes through the gate."""
        x, y, z = u.pos
        if not u.airborne:
            yield (x, y, goal[2])
            return
        dx, dy = goal[0] - x, goal[1] - y
        horizontal = math.hypot(dx, dy)
        if horizontal <= ARRIVAL_M:
            yield (x, y, goal[2])
        # Separate height and horizontal transitions so the physics controller
        # can accelerate on either axis without cutting a certified 3-D corner.
        if z < goal[2] - ARRIVAL_M or (returning and goal[2] == 10.0 and z > 12.0):
            yield (x, y, goal[2])
        span = min(horizontal, self.p.max_leg_m)
        direction = math.atan2(dy, dx)
        for length in (span, span * 0.7, span / 2.0, span / 4.0):
            if length == span and horizontal == span:
                yield (goal[0], goal[1], z)
            elif length >= 4.0:
                yield (round(x + length * math.cos(direction), 2),
                       round(y + length * math.sin(direction), 2), z)
        if z > goal[2] + ARRIVAL_M:
            yield (x, y, goal[2])
        if self.relay.map and horizontal > 4.0:
            world = self.relay.map
            if not world.segment_clear((x, y), goal[:2], z, self.p.clearance_m):
                path = world.plan((x, y), goal[:2], z, self.p.clearance_m)
                if path:
                    wp = path[0]
                    d = math.dist((x, y), wp)
                    fraction = min(1.0, self.p.max_leg_m / max(d, 0.1))
                    yield (x + (wp[0] - x) * fraction, y + (wp[1] - y) * fraction, z)
        if not allow_detours:
            return
        transit_alt = min(90.0, self.relay.p.relay_alt_m + self.p.separation_m + 7.0)
        if self.relay.map:
            transit_alt = min(transit_alt, self.relay.map.fence_alt_m - 4.0)
        climb = (x, y, min(z + 20.0, transit_alt))
        at_goal_height = abs(z - goal[2]) <= ARRIVAL_M
        if z + 5.0 < transit_alt and not at_goal_height:
            yield climb
        for angle in (30, -30, 60, -60, 90, -90):
            if span < 4.0:
                break
            turn = direction + math.radians(angle)
            length = min(span, 20.0)
            yield (round(x + length * math.cos(turn), 2),
                   round(y + length * math.sin(turn), 2), z)
        # Try a lateral relay handoff before climbing away from an attained height.
        if z + 5.0 < transit_alt and at_goal_height:
            yield climb
