"""Plan survey and relay motion that maintains a path to the ground station.

Recovery rules added after the seed-42 Level 5 practice run (4/10 PoIs, five aircraft at
0 % battery):

* A leg ends `reached` or `stalled` (companion `motion_outcome`). A stalled leg is not
  issued again unchanged more than MAX_IDENTICAL_RETRIES times. A goal that keeps
  stalling is resolved in order: keep the relay where it holds if the chain certifies
  that spot, try a clearance-checked alternative point, hand the slot to another
  aircraft, or defer the job with a reason and dispatch other reachable work.
* No aircraft is left holding: when no aircraft of a work or return batch has been given
  an admissible leg for BLOCKED_ESCALATE_S, the blocked goal is resolved as above, and a
  blocked return becomes an independent, clearance-planned flight home.
* The return trigger budgets the guarded route home, the wait while the formation folds
  from the outside in, relay handoffs, the descent and LAND, and a touchdown reserve.
  Work is only assigned to aircraft that can finish it and still fold home that way.
* A relay running low is replaced through a staged handoff (the replacement holds beside
  the station first), so the surveyor is never stranded; a recharged aircraft is the
  natural replacement.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from functools import lru_cache

from .connected_motion import MotionGate, Point
from .coverage import lanes
from .relay_plan import LIVE, Chain

UNAVAILABLE = {"FAILED", "LANDED", "DONE", "RECHARGE"}
SELF_MANAGED = {"RETURN", "RECONNECT"}   # flying the companion's own clearance-planned path home
ACTIVE_POI = {"PENDING", "ASSIGNED", "DETECTED"}
ARRIVAL_M = 3.0
PRIORITY_AGING_S = 120.0
MAX_IDENTICAL_RETRIES = 2       # a leg that stalled this often is never issued again unchanged
GOAL_STALL_LIMIT = 3            # consecutive stalls on the way to one goal: resolve the goal
MAX_ALTERNATIVES = 2            # alternative points per aircraft and job before replacing it
ADOPT_STATION_M = 20.0          # a relay stopped this close may keep its spot if the chain allows
DEFER_RETRY_S = 120.0           # an infeasible job is retried after this, or when the fleet changes
BLOCKED_ESCALATE_S = 20.0       # no admissible leg for anyone this long: resolve or escalate
BLOCKED_LONG_S = 90.0           # a return blocked this long flies home independently, charge or not
HANDOFF_OFFSET_M = 28.0         # a replacement waits this far from a station still occupied
ROTATE_EXTRA_PCT = 6.0          # rotate a relay out this far above its fold trigger
IDLE_HOLD_S = 45.0              # an idle aircraft with charge to spare waits this long for new work
LAUNCH_INTERVAL_S = 20.0        # apron take-off spacing assumed until take-offs are measured
LOW_LANE_ALT_M = 8.0            # south-lane take-offs leave the apron this high
LAND_BY_STALL_S = 30.0          # ... and a member has had no admissible leg this long
LAND_BY_REAL_FRACTION = 0.7     # a formation still moving is abandoned when 0.7 x its fold misses
LAND_BY_SLACK_S = 20.0          # the fold estimate is conservative (the measured folds took ~0.5-0.7 of
                                # it): a working formation is abandoned once its fold would end this
                                # long after the land-by time, i.e. at the end of the run
APRON_INBOUND_M = 80.0          # a self-managed return this close to its pad holds apron take-offs
BATTERY_WEIGHT_M = 3.0          # relay roles: metres of travel one % of charge is worth at the far end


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
    # Return energy model (seconds); defaults match the Level 5 ArduPilot parameters.
    # Calibrated on the seed-42 fold (UAV1 covered 121 m in 31 s from t=905 s) and on a
    # closed-loop fold from the T9 formation, where the second-outermost relay landed last.
    route_factor: float = 1.3       # guarded legs, gate-shortened spans and detours vs a straight line
    leg_overhead_s: float = 6.0     # acceleration, settling and command latency per leg
    descent_mps: float = 2.0        # WP_SPD_DN down to the 10 m approach height
    land_s: float = 22.0            # ArduPilot LAND from 10 m at 0.5 m/s, then disarm
    land_queue_s: float = 10.0      # waiting for the apron below to clear
    takeoff_mps: float = 2.4        # measured guided climb rate
    handoff_s: float = 10.0         # per relay: the fold moves one formation step at a time
    trigger_margin_pct: float = 4.0  # start returning this far above the touchdown reserve
    parallel_jobs: int = 1
    mission_time_s: float = math.inf
    finish_near_m: float = 150.0
    recharge_early_pct: float = 50.0  # parallel jobs: an idle aircraft below this recharges now
    idle_hold_s: float = IDLE_HOLD_S  # parallel jobs: an idle aircraft waits this long for new work
    topup_below_pct: float = 0.0      # a READY aircraft on its pad below this charges first
    gather_after_s: float = math.inf  # a job needing most of the fleet waited this long: gather for it
    caterpillar_relays: int = 99      # chains this long leave the apron farthest station first
    end_s: float = math.inf           # parallel jobs: everybody should be down by this mission time
    low_battery_pct: float = 0.0      # below this an aircraft only takes a relay station near the GCS
    gather_slack_s: float = -math.inf  # a job this close to its latest start gathers the fleet
    takeoff_lanes: bool = False       # north pads climb high, south pads leave low: two exits at once
    chain_hold_s: float = 0.0         # an idle relay on station waits this long for a waiting job
    poi_window_s: float = 0.0         # mission time the last PoI appears
    final_reserve: int = 0            # charged aircraft kept on the pads for the last PoI ...
    final_reserve_lead_s: float = 300.0  # ... from this long before it appears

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
    motion_outcome: str | None = None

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
    chain_ready: bool = False


@dataclass
class Plan:
    tasks: dict = field(default_factory=dict)
    owners: dict = field(default_factory=dict)
    events: list = field(default_factory=list)


def _r(p) -> list:
    return [round(float(v), 1) for v in p]


class ConnectedPlanner:
    def __init__(self, relay, gcs_pos, params: ConnectedParams | None = None, sectors=(), spacing_m=30.0):
        self.relay = relay
        self.gcs = tuple(gcs_pos)
        self.p = params or ConnectedParams()
        self.guard = MotionGate(relay, self.gcs, self.p.separation_m)
        self.work: Work | None = None
        self.works: dict[str, Work] = {}
        self.idle_since: dict[str, float] = {}
        self.going_home: set[str] = set()      # parallel jobs: low aircraft sent home
        self.launch_times: list[float] = []
        self.was_airborne: dict[str, bool] = {}
        self.fleet_now: list[UavView] = []
        self.chain_need: dict[str, int] = {}
        self.gathering: str | None = None
        self.mission_t = 0.0
        self.commands: dict[str, dict] = {}
        self.next_id = 0
        self.recovery: str | None = None
        self.deferral_log: dict[tuple, float] = {}
        self.sectors = {s.id: lanes(s, spacing_m, inset_m=spacing_m / 2.0, start_near=self.gcs[:2])
                        for s in sectors}
        self.sweep_index = dict.fromkeys(self.sectors, 0)
        self.last_surveyor: str | None = None
        self.station_assignments: dict[str, Point] = {}
        self.blocked_work: str | None = None
        # stall, hold and deferral bookkeeping
        self.stalls: dict[str, list[dict]] = {}
        self.consecutive_stalls: dict[str, int] = {}
        self.alt_tries: dict[tuple[str, str], int] = {}
        self.first_goal: dict[tuple[str, str], Point] = {}
        self.blocked_since: dict[str, float] = {}
        self.deferred_jobs: dict[str, dict] = {}
        self.excluded: dict[tuple[str, str], float] = {}
        self.rotations: dict[str, dict] = {}
        self.now = 0.0
        self.progress_t = 0.0          # last leg issued to anybody
        self.work_progress_t = 0.0     # last leg issued to an aircraft of the current work

    # ================================================================== main pass
    def plan(self, t: float, fleet: list[UavView], pois: list[PoiView], recall: str | None = None,
             *, mission_t: float | None = None) -> Plan:
        self.now = t
        self.mission_t = t if mission_t is None else mission_t
        out = Plan()
        active = {p.id: p for p in pois if p.status in ACTIVE_POI}
        ready = {u.id: u for u in fleet if u.available and u.state not in SELF_MANAGED}
        loss_present = any(u.link == "LOST" or u.state in {"FAILED", "LANDED"} for u in fleet)
        if not recall:
            for uid, u in list(ready.items()):
                needs_charge = (u.batt < self.p.min_battery_pct or u.batt <= self.p.critical_pct
                                or u.batt < self.p.topup_below_pct)
                if (u.state == "READY" and not u.airborne and uid not in self.commands and needs_charge
                        and u.recharges < self.p.recharge_max_cycles
                        and math.dist(u.pos[:2], u.pad[:2]) <= self.p.pad_arrival_m):
                    out.tasks[uid] = [{"id": f"RECHARGE:{u.recharges + 1}", "kind": "recharge"}]
                    del ready[uid]
        by_id = {u.id: u for u in fleet}
        self.fleet_now = list(fleet)
        for u in fleet:
            if u.airborne and self.was_airborne.get(u.id) is False:
                self.launch_times.append(t)
            self.was_airborne[u.id] = u.airborne
        # Do not replace a movement authorization until the UAV has finished it (reached or
        # stalled) or the watchdog has declared it lost. An ACK alone does not prove arrival.
        for uid, cmd in list(self.commands.items()):
            u = by_id[uid]
            if u.motion_done == cmd["id"]:
                self._settle(t, u, cmd, out)
                del self.commands[uid]
            elif u.link == "LOST" or u.state in UNAVAILABLE:
                del self.commands[uid]
            elif u.state in SELF_MANAGED and cmd["kind"] == "move":
                del self.commands[uid]       # it went home on its own: the guarded leg is void
        homeward = {u.id: u for u in fleet if u.state in SELF_MANAGED and u.airborne and u.link != "LOST"}

        trigger = None if recall else self._return_trigger(fleet)
        if trigger and self.p.parallel_jobs > 1 and self._can_finish_nearby(fleet):
            trigger = None
        if trigger and self.p.parallel_jobs > 1 and not self._low_aircraft_blocked(t):
            # Parallel jobs: only the formation a low aircraft flies in goes home; the other
            # job keeps working. A low aircraft without a job is already on its way home.
            # If a low aircraft gets no admissible leg home, the whole fleet folds as before.
            for low in self._low_aircraft(fleet):
                for pid, w in list(self.works.items()):
                    if low["uav"] in w.goals and not self._finishes_on_margin(w, fleet):
                        del self.works[pid]
                        out.events.append(("CONNECTED_RECHARGE", {
                            "reason": "reserve needed for connected return", "target": pid, **low}))
                self.going_home.add(low["uav"])
            trigger = None
        new_recovery = recall or ("battery" if trigger else None)
        if new_recovery and new_recovery != self.recovery:
            # Start recovery for idle aircraft while the motion gate protects
            # every flight leg that is already in progress.
            self.recovery = new_recovery
            self.progress_t = self.work_progress_t = t
            if new_recovery == "battery":
                out.events.append(("CONNECTED_RECHARGE", {"reason": "reserve needed for connected return",
                                                          **trigger}))
        elif self.recovery == "battery":
            returning = ready.values() if loss_present else (
                u for u in fleet if u.link != "LOST" and u.state not in SELF_MANAGED)
            if not any(u.airborne or u.id in self.commands for u in returning):
                self.recovery = None

        # Keep normal outage holds. Once a loss is declared, the connected fleet
        # may form a replacement route around aircraft still waiting for contact.
        # A battery return never waits for an outage to end.
        separated = {u.id: u for u in fleet
                     if u.airborne and u.link != "LOST" and u.state not in UNAVAILABLE
                     and u.state not in SELF_MANAGED and u.id not in ready}
        if separated and not loss_present and not self.recovery:
            return self._output(out)
        if self.recovery:
            self.work = None
            self.works.clear()
            self.rotations.clear()
            goals = self._home_goals(u for u in ready.values() if u.airborne)
            self._escalate_returns(t, ready, goals, out, self.recovery)      # legs that keep stalling
            self._move_batch(ready, goals, returning=self.recovery, separated=separated, homeward=homeward)
            self._escalate_returns(t, ready, goals, out, self.recovery)      # no admissible leg
            if self.recovery != "battery":
                for u in ready.values():
                    if not u.airborne and u.state == "READY" and u.id not in self.commands:
                        self._issue(u.id, "land", reason=self.recovery)
            return self._output(out)

        if self.p.parallel_jobs > 1:
            return self._plan_concurrent(t, active, ready, out, separated, homeward)

        w = self.work
        pending = set()
        invalid = False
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
                self.rotations.clear()
                self.work = w = self._choose(out, ready, [retry], None) if retry else None
            elif not w.surveying and not self.rotations:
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
            if w is not None:
                self.progress_t = self.work_progress_t = t
        if w is None:
            # Park between batches of work through the same guarded return sequence.
            airborne = self._home_goals(u for u in ready.values() if u.airborne)
            self._escalate_returns(t, ready, airborne, out, "park")
            self._move_batch(ready, airborne, returning="park", separated=separated, homeward=homeward)
            self._escalate_returns(t, ready, airborne, out, "park")
            return self._output(out)

        if any(uid not in ready for uid in w.goals):
            return self._output(out)
        if not w.surveying:
            # Resolve a goal that keeps stalling before issuing it yet another leg.
            if self._work_watchdog(t, w, ready, out):
                return self._output(out)
            self._rotate_low_relays(t, w, ready, out)
            self._move_batch(ready, w.goals, work=w, separated=separated, homeward=homeward)
        # Idle aircraft may still be airborne after a chain change. Retract them
        # only through the same guard so they cannot leave a live dependency.
        spare = self._home_goals(u for u in ready.values() if u.airborne and u.id not in w.goals)
        self._escalate_returns(t, ready, spare, out, "park", patience=2.0)
        self._move_batch(ready, spare, returning="park", separated=separated, homeward=homeward)
        self._escalate_returns(t, ready, spare, out, "park", patience=2.0)
        at_goal = all(math.dist(ready[uid].pos, goal) <= ARRIVAL_M for uid, goal in w.goals.items())
        work_in_motion = self._work_in_motion(w)
        if not w.surveying and not work_in_motion and not at_goal and self.blocked_work != w.job.id:
            self.blocked_work = w.job.id
            out.events.append(("WORK_BLOCKED", {"target": w.job.id, "reason": "no guarded flight leg"}))
        if not w.surveying and not work_in_motion and at_goal and not self.rotations:
            if w.sector:
                self.sweep_index[w.sector] += 1
                if self.sweep_index[w.sector] == len(self.sectors[w.sector]):
                    out.events.append(("SECTOR_COVERED", {"sector": w.sector, "uav": w.surveyor}))
                self.work = None
            else:
                w.surveying = True
                self.deferred_jobs.pop(w.job.id, None)
                out.events.append(("SURVEYOR_DISPATCHED", {"poi_id": w.job.id, "uav": w.surveyor,
                                                           "relays": w.chain.relays}))
        return self._output(out)

    @staticmethod
    def _prioritized(pois, t: float):
        return sorted(pois, key=lambda p: (-p.effective_priority(t), p.known_t, p.id))

    def _output(self, out: Plan) -> Plan:
        out.tasks.update({uid: [task] for uid, task in self.commands.items()})
        works = self.works.values() if self.p.parallel_jobs > 1 else (self.work,)
        for w in works:
            if w is None or w.sector is not None:
                continue
            out.owners[w.job.id] = w.surveyor
            if w.surveying and w.surveyor not in out.tasks:
                goal = w.goals[w.surveyor]
                out.tasks[w.surveyor] = [{"id": w.job.id, "kind": "survey", "pos": list(goal[:2]),
                                         "alt": goal[2], "survey_s": w.job.survey_s,
                                         "priority": w.job.priority}]
        return out

    def work_for(self, poi_id: str) -> Work | None:
        if self.p.parallel_jobs > 1:
            return self.works.get(poi_id)
        return self.work if self.work and self.work.job.id == poi_id else None

    def _plan_concurrent(self, t, active, ready, out, separated, homeward):
        for pid, w in list(self.works.items()):
            unavailable = not w.goals.keys() <= ready.keys()
            finished = w.sector is None and pid not in active
            if unavailable or finished:
                del self.works[pid]
        self._land_by_guard(ready, out)

        waiting = [job for pid, job in active.items() if pid not in self.works]
        jobs = sorted(waiting, key=lambda job: self._concurrent_rank(job, t))
        gather = self._gather_job(jobs, t, out)
        if gather is not None:
            # Start no other job: running jobs finish, idle aircraft charge, then this one flies.
            # An emergency (priority 5) still goes first: it is never held behind a gather.
            jobs = [j for j in jobs if j.priority >= 5 and j.id != gather.id] + [gather]
        held = self._final_reserve(ready)
        for job in jobs:
            sweep = next((w for w in self.works.values() if w.sector), None)
            can_add = len(self.works) < self.p.parallel_jobs
            if not can_add and sweep is None:
                break
            w = None
            if can_add:
                free, shared = self._work_resources(ready)
                free = {uid: u for uid, u in free.items() if uid not in held}
                w = self._choose(out, free, [job], None, shared=shared, shared_fleet=ready)
            if w is None and sweep is not None:
                free, shared = self._work_resources(ready, release=sweep.job.id)
                w = self._choose(out, free, [job], None, shared=shared, shared_fleet=ready)
                if w is not None:
                    del self.works[sweep.job.id]
                    out.events.append(("PREEMPTED", {"target": sweep.job.id, "by": job.id}))
            if w is not None:
                self.works[job.id] = w

        # A PoI with no usable fleet or chain stays queued while otherwise idle
        # aircraft sweep. An already authorized sweep ends at its next waypoint.
        poi_works = sum(1 for w in self.works.values() if not w.sector)
        if poi_works <= self.p.parallel_jobs and not any(w.sector for w in self.works.values()):
            free, shared = self._work_resources(ready)
            sweep = self._choose_sweep(out, free, shared=shared, shared_fleet=ready)
            if sweep:
                self.works[sweep.job.id] = sweep

        assigned = {uid for w in self.works.values() for uid in w.goals}
        for uid in assigned:
            self.idle_since.pop(uid, None)
        for w in list(self.works.values()):
            if w.surveying:
                continue
            if not w.chain_ready and all(uid not in self.commands
                                         and math.dist(ready[uid].pos, goal) <= ARRIVAL_M
                                         for uid, goal in w.goals.items() if uid != w.surveyor):
                w.chain_ready = True
                if not w.sector:
                    out.events.append(("CHAIN_READY", {"poi_id": w.job.id, "relays": w.chain.relays}))
            self.blocked_work = w.job.id  # detached legs may now try clearance-checked detours
            if not w.sector and self.p.chain_hold_s > 0.0:
                # A low relay hands its station to a charged aircraft instead of folding the chain.
                self._rotate_low_relays(t, w, ready, out)
            self._move_batch(ready, w.goals, work=w, separated=separated, homeward=homeward)
            if self._work_in_motion(w):
                continue
            unfinished = [uid for uid, goal in w.goals.items()
                          if math.dist(ready[uid].pos, goal) > ARRIVAL_M]
            if unfinished:
                if all(t - self.blocked_since.get(uid, t) >= BLOCKED_ESCALATE_S for uid in unfinished):
                    free, _ = self._work_resources(ready, release=w.job.id)
                    self._defer(w.job, "no guarded flight leg", free.values(), out)
                    del self.works[w.job.id]
                continue
            if w.sector:
                self.sweep_index[w.sector] += 1
                if self.sweep_index[w.sector] == len(self.sectors[w.sector]):
                    out.events.append(("SECTOR_COVERED", {"sector": w.sector, "uav": w.surveyor}))
                del self.works[w.job.id]
            else:
                w.surveying = True
                out.events.append(("SURVEYOR_DISPATCHED", {"poi_id": w.job.id, "uav": w.surveyor,
                                                           "relays": w.chain.relays}))

        self.station_assignments = {uid: goal for w in self.works.values() for uid, goal in w.goals.items()
                                    if uid != w.surveyor}
        assigned = {uid for w in self.works.values() for uid in w.goals}
        self.going_home &= {u.id for u in ready.values() if u.airborne}
        idle = [u for u in ready.values() if u.airborne and u.id not in assigned]
        # An idle aircraft waits briefly for the next job; one already down to the
        # recharge level goes home now, so it is charged for the next wave.
        spare = self._home_goals(u for u in idle if
                                u.id in self.going_home or u.batt < self.p.recharge_early_pct
                                or t - self.idle_since.setdefault(u.id, t) >= self._idle_hold(u, waiting))
        self._escalate_returns(t, ready, spare, out, "park", patience=2.0)
        self._move_batch(ready, spare, returning="park", separated=separated, homeward=homeward)
        self._escalate_returns(t, ready, spare, out, "park", patience=2.0)
        return self._output(out)

    def _land_by_guard(self, ready: dict, out: Plan) -> None:
        """A job still in progress whose aircraft, folded home from where they are now, would
        land after the land-by time (end_s) is abandoned and its aircraft go home now. A job
        is admitted only if it can finish and land, but a chain that stalls on the way out
        uses up that margin; this keeps the end of the mission safe anyway."""
        if math.isinf(self.p.end_s):
            return
        for pid, w in list(self.works.items()):
            here = {uid: ready[uid].pos for uid in w.goals if uid in ready and ready[uid].airborne}
            if not here:
                continue
            fold = self._fold_s(here, ready)
            finish = 0.0 if w.sector else (w.job.survey_s if w.surveying else 0.0)
            end = self.mission_t + finish
            stalled = any(self.now - self.blocked_since.get(uid, self.now) >= LAND_BY_STALL_S for uid in w.goals)
            if end + LAND_BY_REAL_FRACTION * fold <= self.p.end_s and (
                    end + fold <= self.p.end_s + LAND_BY_SLACK_S or not stalled):
                continue                 # on schedule, or still moving with a realistic fold in time
            del self.works[pid]
            self.going_home.update(here)
            if not w.sector:
                self.deferred_jobs[pid] = {"t": self.now, "fleet": frozenset(),
                                           "reason": "insufficient mission time to finish and land (abandoned)"}
            out.events.append(("WORK_ABANDONED", {"target": pid, "reason": "fold home would miss the land-by time",
                                                  "fold_s": round(fold, 1), "aircraft": sorted(here)}))

    def _idle_hold(self, u: UavView, waiting) -> float:
        """A relay still on station with charge to spare stays up while a job is waiting, so
        the next chain can be built from it instead of folding home and launching again."""
        relay_alt = getattr(self.relay.p, "relay_alt_m", None)
        if (waiting and self.p.chain_hold_s > 0.0 and relay_alt is not None
                and abs(u.pos[2] - relay_alt) <= ARRIVAL_M and u.batt >= self.p.low_battery_pct):
            return max(self.p.idle_hold_s, self.p.chain_hold_s)
        return self.p.idle_hold_s

    def _final_reserve(self, ready: dict) -> set[str]:
        """Shortly before the last PoI appears, keep the best-charged aircraft on the pads so
        the final job can launch at once instead of waiting for a fleet that is still out."""
        if not self.p.final_reserve or not (self.p.poi_window_s - self.p.final_reserve_lead_s
                                            <= self.mission_t < self.p.poi_window_s):
            return set()
        grounded = sorted((u for u in ready.values() if not u.airborne and u.state == "READY"),
                          key=lambda u: (-u.batt, u.id))
        return {u.id for u in grounded[:self.p.final_reserve]}

    def _need(self, job: PoiView) -> int | None:
        """Aircraft a job needs from the apron (relays + surveyor), or None if out of reach."""
        if job.id not in self.chain_need:
            target = (*job.pos[:2], self.p.survey_alt_m or 35.0)
            chain = self.relay.decide(job.id, self.gcs, target, self.p.max_relays)
            self.chain_need[job.id] = chain.relays + 1 if chain.mode == LIVE else -1
        need = self.chain_need[job.id]
        return None if need < 0 else need

    def _gather_job(self, jobs, t: float, out: Plan) -> PoiView | None:
        """A job that needs more than its share of the fleet (T10: all 14 aircraft) and has
        waited gather_after_s: stop starting other jobs until the fleet is home, charged and
        can fly it. Without this, short jobs keep part of the fleet busy and it never starts."""
        usable = [u for u in self.fleet_now if u.state not in ("FAILED", "DONE") and u.link != "LOST"]
        free_now = sum(1 for u in self.fleet_now if u.available and u.state not in SELF_MANAGED
                       and not any(u.id in w.goals for w in self.works.values()))
        chosen = None
        for job in sorted(jobs, key=lambda j: (self._slack_s(j), j.id)):
            need = self._need(job)
            if need is None or need > len(usable) or job.status not in ACTIVE_POI:
                continue
            if self._slack_s(job) < 0.0:
                continue                         # cannot finish and land any more: do not freeze for it
            # Only a whole-fleet job (T10) gathers by age; any job gathers when it is about to
            # miss its latest start and the free aircraft cannot fly it yet.
            whole = need >= len(usable) - 1 and t - job.known_t >= self.p.gather_after_s
            urgent = self._slack_s(job) <= self.p.gather_slack_s and need > free_now
            if whole or urgent:
                chosen = job
                break
        if chosen is not None and self.gathering != chosen.id:
            out.events.append(("FLEET_GATHER", {"target": chosen.id, "aircraft_needed": self._need(chosen),
                                                "aircraft_usable": len(usable)}))
        self.gathering = chosen.id if chosen is not None else None
        return chosen

    def _job_time_s(self, job: PoiView) -> float:
        """From the pads to landed again: take-offs, transit, survey, fold and landings."""
        need = self._need(job) or 1
        d = math.dist(self.gcs[:2], job.pos[:2])
        fly = 1.3 * d / max(self.p.speed_mps, 0.1) + math.ceil(d / self.p.max_leg_m) * self.p.leg_overhead_s
        return need * self.launch_interval_s() + 2.0 * fly + job.survey_s + 15.0 * need + 60.0

    def _slack_s(self, job: PoiView) -> float:
        """Seconds until the latest moment the job can start and still land by end_s."""
        end = self.p.end_s if not math.isinf(self.p.end_s) else self.p.mission_time_s
        if math.isinf(end):
            return math.inf
        return end - self._job_time_s(job) - self.mission_t

    def min_job_s(self, job: PoiView) -> float:
        """A lower bound for one job: a surveyor climbs, flies straight out, surveys, flies
        straight back and lands. No chain, no queue. If even this misses the end, nothing can."""
        d = math.dist(self.gcs[:2], job.pos[:2])
        alt = self.p.survey_alt_m or 35.0
        return (alt / self.p.takeoff_mps + 2.0 * d / max(self.p.speed_mps, 0.1) + job.survey_s
                + alt / self.p.descent_mps + self.p.land_s)

    def time_check(self, job: PoiView, mission_t: float) -> dict:
        """Mission time a job needs from the pads, the time left, and the latest start.

        `fits` is False only when the job cannot finish and land before the end: work time
        is over, the lower bound already misses the end, or the planner tried it with the
        aircraft where they were, deferred it for lack of mission time, and a fresh start
        from the pads would also be too late (time only runs out)."""
        end = self.p.end_s if not math.isinf(self.p.end_s) else self.p.mission_time_s
        if math.isinf(end):
            return {"fits": True, "needed_s": None, "left_s": None, "start_by_s": None, "reason": ""}
        needed = self._job_time_s(job)
        left = end - mission_t
        out = {"needed_s": round(needed, 1), "left_s": round(left, 1),
               "start_by_s": round(end - needed, 0), "min_s": round(self.min_job_s(job), 1)}
        deferred = (self.deferred_jobs.get(job.id) or {}).get("reason", "")
        if mission_t >= self.p.mission_time_s:
            reason = "work time is over"
        elif self.min_job_s(job) > left:
            reason = f"even a direct flight needs {self.min_job_s(job):.0f} s, {left:.0f} s left"
        elif deferred.startswith("insufficient mission time") and needed > left:
            # tried with the aircraft where they are, and a fresh start from the pads is too late too
            reason = f"{deferred} (needs {needed:.0f} s from the pads, {left:.0f} s left)"
        else:
            reason = ""
        return out | {"fits": not reason, "reason": reason}

    def launch_interval_s(self) -> float:
        """Median spacing of recent take-offs (the assumed spacing before there are any)."""
        gaps = [b - a for a, b in zip(self.launch_times, self.launch_times[1:]) if b - a > 0.5]
        if not gaps:
            return LAUNCH_INTERVAL_S
        recent = sorted(gaps[-6:])
        return recent[len(recent) // 2]

    def _concurrent_rank(self, job: PoiView, t: float):
        distance = math.dist(self.gcs[:2], job.pos[:2])
        # Prefer short chains among ordinary work so one distant job cannot
        # occupy the entire fleet before a near PoI can use it.
        load = distance / max(self.relay.hop_m, 1.0)
        if self.p.gather_slack_s > -math.inf:
            slack = self._slack_s(job)
            # Far PoIs run out of time first: rank them by how soon they must start.
            return (job.priority < 5, slack > 2.0 * self.p.gather_slack_s,
                    round(slack / 150.0) if slack <= 2.0 * self.p.gather_slack_s else 0,
                    load - 2 * job.effective_priority(t), job.known_t, job.id)
        return (job.priority < 5, load - 2 * job.effective_priority(t), job.known_t, job.id)

    def _work_resources(self, ready, release=None):
        reserved = {uid for pid, w in self.works.items() if pid != release for uid in w.goals}
        # Only settled relays can be shared. Keep their goal identical in both
        # jobs so neither job can move a relay the other job depends on.
        shared = {uid: goal for pid, w in self.works.items() if pid != release
                  for uid, goal in w.goals.items()
                  if uid != w.surveyor and uid in ready and uid not in self.commands
                  and math.dist(ready[uid].pos, goal) <= ARRIVAL_M}
        return {uid: u for uid, u in ready.items() if uid not in reserved}, shared

    def _work_in_motion(self, work: Work) -> bool:
        return any(uid in self.commands for uid in work.goals)

    # ================================================================== leg outcomes
    def _stall_count(self, uid: str, dest) -> int:
        return max((s["count"] for s in self.stalls.get(uid, ()) if math.dist(s["dest"], dest) <= 1.0),
                   default=0)

    def _settle(self, t: float, u: UavView, cmd: dict, out: Plan) -> None:
        """Book a finished move as reached or stalled."""
        if cmd["kind"] != "move":
            return
        dest = (*cmd["pos"], cmd["alt"])
        error = math.dist(u.pos, dest)
        outcome = u.motion_outcome or "reached"
        if outcome == "reached" and error > cmd.get("arrival_m", ARRIVAL_M) + 2.0:
            outcome = "stalled"             # finished but not there: never count it as arrival
        entries = self.stalls.setdefault(u.id, [])
        if outcome == "stalled":
            entry = next((s for s in entries if math.dist(s["dest"], dest) <= 1.0), None)
            if entry is None:
                entry = {"dest": dest, "count": 0}
                entries.append(entry)
            entry.update(count=entry["count"] + 1, t=t, pos=u.pos, error_m=error)
            self.consecutive_stalls[u.id] = self.consecutive_stalls.get(u.id, 0) + 1
            out.events.append(("LEG_STALLED", {"uav": u.id, "leg": cmd["id"], "target": _r(dest),
                                               "position": _r(u.pos), "error_m": round(error, 1),
                                               "count": entry["count"], "in_a_row": self.consecutive_stalls[u.id],
                                               "limit": MAX_IDENTICAL_RETRIES}))
        else:
            self.consecutive_stalls[u.id] = 0
            self.stalls[u.id] = [s for s in entries if math.dist(s["dest"], dest) > ARRIVAL_M]

    # ================================================================== energy
    def _home_time(self, u: UavView) -> tuple[float, float]:
        """(guarded travel to above the pad, descent + LAND + apron wait) in seconds."""
        d = math.dist(u.pos[:2], u.pad[:2])
        legs = math.ceil(d / self.p.max_leg_m) if d > 1.0 else 0
        travel = self.p.route_factor * d / max(self.p.speed_mps, 0.1) + legs * self.p.leg_overhead_s
        # transit height, then 10 m over the pad: two vertical legs before LAND
        tail = (max(0.0, u.pos[2] - 10.0) / self.p.descent_mps + 2 * self.p.leg_overhead_s
                + self.p.land_s + self.p.land_queue_s)
        return travel, tail

    def _pct(self, seconds: float, u: UavView) -> float:
        endurance = u.endurance_min or self.p.endurance_min
        return seconds * 100.0 * (1.0 + self.p.cruise_penalty) / (60.0 * endurance)

    def _fold_needs(self, airborne) -> dict[str, float]:
        """Charge each aircraft needs when the formation folds home from the outside in:
        everybody stays up until the outermost aircraft has flown its guarded route, one
        handoff step per relay, then descends, lands and keeps the touchdown reserve."""
        airborne = list(airborne)
        if not airborne:
            return {}
        times = {u.id: self._home_time(u) for u in airborne}
        front = max(travel for travel, _ in times.values())
        # Handoff steps measured on a five-aircraft fold; longer chains fold in parallel
        # sections, so the wait is capped at that formation's four steps (not calibrated for GC1).
        wait = self.p.handoff_s * min(max(0, len(times) - 1), 4)
        return {u.id: self._pct(front + wait + times[u.id][1], u) + self.p.reserve_pct for u in airborne}

    def _return_trigger(self, fleet) -> dict | None:
        if self.p.parallel_jobs > 1:
            low = self._low_aircraft(fleet)
            return min(low, key=lambda x: x["margin_pct"]) if low else None
        airborne = [u for u in fleet if u.available and u.airborne and u.state not in SELF_MANAGED]
        needs = self._fold_needs(airborne)
        worst = None
        for u in airborne:
            margin = u.batt - needs[u.id]
            if u.battery_rth or u.batt <= self.p.critical_pct or margin <= self.p.trigger_margin_pct:
                if worst is None or margin < worst["margin_pct"]:
                    worst = {"uav": u.id, "battery_pct": round(u.batt, 1), "need_pct": round(needs[u.id], 1),
                             "margin_pct": round(margin, 1)}
        return worst

    def _low_aircraft_blocked(self, t: float) -> bool:
        """A low aircraft sent home has had no admissible guarded leg for BLOCKED_ESCALATE_S."""
        return any(t - self.blocked_since.get(uid, t) >= BLOCKED_ESCALATE_S for uid in self.going_home)

    def _low_aircraft(self, fleet) -> list[dict]:
        """Every airborne aircraft at its fold trigger. With parallel jobs each formation folds
        on its own, so an aircraft only waits for the aircraft of its own job."""
        airborne = [u for u in fleet if u.available and u.airborne and u.state not in SELF_MANAGED]
        groups = [[u for u in airborne if u.id in w.goals] for w in self.works.values()]
        grouped = {u.id for g in groups for u in g}
        groups += [[u] for u in airborne if u.id not in grouped]
        low = []
        for group in groups:
            needs = self._fold_needs(group)
            for u in group:
                margin = u.batt - needs[u.id]
                if u.battery_rth or u.batt <= self.p.critical_pct or margin <= self.p.trigger_margin_pct:
                    low.append({"uav": u.id, "battery_pct": round(u.batt, 1),
                                "need_pct": round(needs[u.id], 1), "margin_pct": round(margin, 1)})
        return low

    def _finishes_on_margin(self, w: Work, fleet) -> bool:
        """A formation already at its PoI may spend the trigger margin to finish the survey, as
        long as each of its aircraft keeps its own fold reserve. Cutting a survey 5 s short
        sends the whole fleet out again for the same PoI (T4 in the 45-minute seed-42 run)."""
        if w.sector:
            return False
        members = {u.id: u for u in fleet if u.id in w.goals and u.available and u.airborne}
        if members.keys() != w.goals.keys():
            return False
        if not w.chain_ready and math.dist(members[w.surveyor].pos, w.goals[w.surveyor]) > self.p.finish_near_m:
            return False
        if any(u.battery_rth or u.batt <= self.p.critical_pct for u in members.values()):
            return False
        finish_s = max(self._transit_s(u, w.goals[uid]) for uid, u in members.items()) + w.job.survey_s + 5.0
        needs = self._fold_needs([replace(u, pos=tuple(w.goals[uid])) for uid, u in members.items()])
        return all(u.batt > self._pct(finish_s, u) + needs[uid] for uid, u in members.items())

    def _need_recharge(self, fleet) -> bool:
        return self._return_trigger(fleet) is not None

    def _can_finish_nearby(self, fleet) -> bool:
        airborne = {u.id: u for u in fleet if u.available and u.airborne and u.state not in SELF_MANAGED}
        if any(u.battery_rth or u.batt <= self.p.critical_pct for u in airborne.values()):
            return False
        # Let one nearly finished survey consume the trigger margin only when
        # every airborne aircraft still has both the touchdown reserve and time to return.
        for w in self.works.values():
            surveyor = airborne.get(w.surveyor)
            if not surveyor or w.sector or not w.goals.keys() <= airborne.keys():
                continue
            goal = w.goals[surveyor.id]
            if math.dist(surveyor.pos, goal) > self.p.finish_near_m:
                continue
            finish_s = max(self._transit_s(airborne[uid], dest) for uid, dest in w.goals.items())
            finish_s += w.job.survey_s + 5.0
            if self.mission_t + finish_s > self.p.mission_time_s:
                continue
            at_goals = [replace(u, pos=w.goals.get(uid, u.pos)) for uid, u in airborne.items()]
            needs = self._fold_needs(at_goals)
            if all(u.batt > self._pct(finish_s, u) + needs[uid] for uid, u in airborne.items()):
                return True
        return False

    def _fold_s(self, goals: dict, fleet: dict) -> float:
        """Seconds for a formation at `goals` to fold home and land, landing one by one."""
        times = [self._home_time(replace(fleet[uid], pos=tuple(goal))) for uid, goal in goals.items()]
        if not times:
            return 0.0
        front = max(travel for travel, _ in times)
        return (front + self.p.handoff_s * min(len(times) - 1, 4) + max(tail for _, tail in times)
                + 15.0 * len(times))

    def _transit_s(self, u: UavView, goal) -> float:
        if not u.airborne:
            vertical = goal[2] / self.p.takeoff_mps + 5.0
        else:
            dz = goal[2] - u.pos[2]
            vertical = dz / 3.0 if dz > 0 else -dz / self.p.descent_mps
        d = math.dist(u.pos[:2], goal[:2])
        legs = math.ceil(d / self.p.max_leg_m) if d > 1.0 else 0
        return vertical + self.p.route_factor * d / max(self.p.speed_mps, 0.1) + legs * self.p.leg_overhead_s

    def _energy_short(self, goals: dict, job: PoiView, fleet: dict[str, UavView]) -> str | None:
        """The aircraft that could not finish this job and still fold home, or None."""
        setup = max(self._transit_s(fleet[uid], goal) for uid, goal in goals.items())
        busy = setup + job.survey_s + 15.0
        at_goals = [replace(fleet[uid], pos=tuple(goal)) for uid, goal in goals.items()]
        needs = self._fold_needs(at_goals)
        short = [(fleet[uid].batt - (self._pct(busy, fleet[uid]) + needs[uid] + self.p.trigger_margin_pct), uid)
                 for uid in goals]
        worst = min(short)
        return worst[1] if worst[0] < 0.0 else None

    def _can_serve(self, u: UavView, goal, w: Work, ready: dict) -> bool:
        busy = self._transit_s(u, goal) + w.job.survey_s + 15.0
        formation = [replace(ready[uid], pos=tuple(p)) for uid, p in w.goals.items() if uid in ready]
        formation.append(replace(u, pos=tuple(goal)))
        need = self._pct(busy, u) + self._fold_needs(formation)[u.id] + self.p.trigger_margin_pct
        return u.batt >= need

    # ================================================================== choosing work
    def _choose_sweep(self, out: Plan, fleet, busy_sectors=(), *, shared=None, shared_fleet=None) -> Work | None:
        for sector, points in self.sectors.items():
            index = self.sweep_index[sector]
            if sector in busy_sectors or index >= len(points):
                continue
            job = PoiView(f"SWEEP:{sector}:{index}", points[index], priority=0)
            work = self._choose(out, fleet, [job], sector, shared=shared, shared_fleet=shared_fleet)
            if work is not None:
                out.events.append(("SECTOR_ASSIGNED", {"sector": sector, "uav": work.surveyor,
                                                       "waypoint": index + 1, "waypoints": len(points)}))
                return work
        return None

    def _deferred_now(self, job: PoiView, eligible) -> bool:
        entry = self.deferred_jobs.get(job.id)
        if entry is None:
            return False
        fleet_key = frozenset(u.id for u in eligible)
        return self.now - entry["t"] < DEFER_RETRY_S and entry["fleet"] == fleet_key

    def _defer(self, job: PoiView, reason: str, eligible, out: Plan) -> None:
        self.deferred_jobs[job.id] = {"t": self.now, "reason": reason,
                                      "fleet": frozenset(u.id for u in eligible)}
        self._report_deferral(out, job.id, reason, retry_after_s=DEFER_RETRY_S)

    def _report_deferral(self, out: Plan, job_id: str, reason: str, **fields) -> None:
        """One WORK_DEFERRED event per job and kind of reason every DEFER_RETRY_S: the
        planner re-checks every second, the log should not."""
        kind = reason.split(" (")[0]
        last = self.deferral_log.get((job_id, kind))
        if last is not None and self.now - last < DEFER_RETRY_S:
            return
        self.deferral_log[(job_id, kind)] = self.now
        out.events.append(("WORK_DEFERRED", {"target": job_id, "reason": reason, **fields}))

    def _choose(self, out: Plan, fleet, jobs, sector, *, shared=None, shared_fleet=None) -> Work | None:
        eligible_all = [u for u in fleet.values()
                        if u.batt >= self.p.min_battery_pct and (u.airborne or u.state == "READY")
                        and u.id not in self.going_home
                        and u.state != "LANDING"
                        and self.commands.get(u.id, {}).get("kind") not in ("land", "return")]
        if not eligible_all:
            return None
        by_id = {uid: shared_fleet[uid] for uid in shared} if shared else {}
        by_id.update((u.id, u) for u in eligible_all)
        for job in jobs:
            if job is None or self._deferred_now(job, eligible_all):
                continue
            excluded = {uid for (jid, uid), until in self.excluded.items() if jid == job.id and until > self.now}
            short = None
            while True:
                eligible = [u for u in eligible_all if u.id not in excluded]
                candidate = self._shared_candidate(eligible, job, shared, sector) if eligible and shared else None
                if candidate is None and eligible:
                    candidate = self._candidate(eligible, job, sector)
                if candidate is None:
                    break
                w, chain_event = candidate
                if self.p.parallel_jobs > 1:
                    setup_s = max(self._transit_s(by_id[uid], dest) for uid, dest in w.goals.items())
                    if self.mission_t + setup_s + job.survey_s + 15.0 > self.p.mission_time_s:
                        self._defer(job, "insufficient mission time to finish", eligible_all, out)
                        break
                    if self.mission_t + setup_s + job.survey_s + self._fold_s(w.goals, by_id) > self.p.end_s:
                        self._defer(job, "insufficient mission time to finish and land", eligible_all, out)
                        break
                offender = self._energy_short(w.goals, job, by_id)
                if offender is None:
                    return self._commit(out, w, chain_event, eligible, sector)
                if shared and offender in shared:
                    # A shared relay below its reserve stays with the original job.
                    shared = None
                    continue
                short = (offender, by_id[offender].batt)
                excluded.add(offender)
            budget = min(self.p.max_relays, len(eligible_all) - 1)
            if short is not None:
                self._report_deferral(out, job.id, f"not enough charge to finish and fold home "
                                                   f"({short[0]} at {short[1]:.0f} %)", budget=budget)
            else:
                need = self._need(job) if sector is None else None
                if need is not None and need > len(eligible_all):
                    self._report_deferral(out, job.id, f"waiting for aircraft ({len(eligible_all)} of {need} free)",
                                          budget=budget)
                else:
                    self._report_deferral(out, job.id, "no live chain to the target", budget=budget)
        return None

    def _candidate(self, eligible, job, sector):
        """The chain and assignment for `job` with these aircraft, without side effects."""
        budget = min(self.p.max_relays, len(eligible) - 1)
        if self.p.parallel_jobs > 1:
            # Many aircraft: the one that gets there soonest, with the most charge to spare.
            surveyors = sorted(eligible, key=lambda u: (u.reserve, u.batt < self.p.low_battery_pct, round(
                self._transit_s(u, (*job.pos[:2], self.p.survey_alt_m or u.alt)) / 30.0), -u.batt, u.id))
        else:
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
            goals = self._reuse_stations(surveyor, target, candidates) if self.p.parallel_jobs == 1 else None
            if goals is None:
                goals = self._assign_anchors(chain, candidates)
            else:
                points = list(goals.values())
                chain = Chain(chain.target_id, target, points, LIVE, chain.needed, chain.budget,
                              tip=points[-1])
            goals[surveyor.id] = target
            return Work(job, surveyor.id, goals, chain, sector), chain.to_dict()
        return None

    def _shared_candidate(self, eligible, job, shared, sector):
        """Extend a settled, GCS-connected chain using the unassigned aircraft."""
        paths = {None: ()}
        todo = [None]
        for upstream in todo:
            point = self.gcs if upstream is None else shared[upstream]
            for uid, anchor in shared.items():
                if uid not in paths and self.relay._hop_ok(point, anchor, upstream is None):
                    paths[uid] = (*paths[upstream], uid)
                    todo.append(uid)
        surveyor = min(eligible, key=lambda u: (u.reserve, u.batt < self.p.low_battery_pct, self._transit_s(
            u, (*job.pos[:2], self.p.survey_alt_m or u.alt)), -u.batt, u.id))
        target = (*job.pos[:2], self.p.survey_alt_m or surveyor.alt)
        alternatives = []
        for uid in todo[1:]:
            chain = self.relay.decide(job.id, shared[uid], target, len(eligible) - 1)
            if chain.mode == LIVE and len(paths[uid]) + chain.relays <= self.p.max_relays:
                alternatives.append((chain.relays, len(paths[uid]), uid, chain))
        for _, _, uid, chain in sorted(alternatives):
            fixed = {owner: shared[owner] for owner in paths[uid]}
            goals = fixed | self._assign_anchors(chain, {u.id: u for u in eligible if u.id != surveyor.id})
            goals[surveyor.id] = target
            all_points = shared | goals
            spans = {owner: (point, point) for owner, point in all_points.items()}
            if not all(self.guard.allows(spans, owner) for owner in goals.keys() - fixed.keys()):
                continue
            points = [*fixed.values(), *chain.points]
            full = Chain(job.id, target, points, LIVE, len(points), len(eligible) - 1 + len(fixed), points[-1])
            return Work(job, surveyor.id, goals, full, sector), full.to_dict()
        return None

    def _commit(self, out: Plan, w: Work, chain_event: dict, eligible, sector) -> Work:
        self.last_surveyor = w.surveyor
        self.station_assignments = {uid: point for uid, point in w.goals.items() if uid != w.surveyor}
        self.deferred_jobs.pop(w.job.id, None)
        out.events.append(("CHAIN_PLANNED", chain_event))
        for u in eligible:
            if u.reserve and u.id in w.goals:
                out.events.append(("RESERVE_ASSIGNED", {"uav": u.id, "poi_id": w.job.id}))
        if sector is None:
            out.events.append(("ASSIGNED", {"poi_id": w.job.id, "uav": w.surveyor,
                                            "priority": w.job.priority, "relays_needed": w.chain.needed}))
        return w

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
        # Parallel jobs: the outer stations hold longest and fold home last, so they go to the
        # aircraft with the most charge (a % of charge weighs BATTERY_WEIGHT_M at the far end).
        far = max((math.dist(self.gcs, p) for p in chain.points), default=1.0) or 1.0
        weight = BATTERY_WEIGHT_M if self.p.parallel_jobs > 1 else 0.0
        # Below low_battery_pct an aircraft is only worth an inner station: the farther out, the
        # dearer (1 km of penalty at the far end), so the fresh aircraft take the outer ones.
        distances = [[math.dist(u.pos, anchor) + weight * (100.0 - u.batt) * math.dist(self.gcs, anchor) / far
                      + (1000.0 * math.dist(self.gcs, anchor) / far if u.batt < self.p.low_battery_pct else 0.0)
                      for u in aircraft] for anchor in chain.points]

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

    # ================================================================== stuck goals
    def _formation_ok(self, w: Work, overrides: dict) -> bool:
        """The final formation, with `overrides` substituted, is clear, separated and connected."""
        points = {uid: tuple(overrides.get(uid, goal)) for uid, goal in w.goals.items()}
        spans = {uid: (p, p) for uid, p in points.items()}
        self.guard.clear_cache()
        for uid in overrides:
            if uid not in spans:
                continue
            if not self.guard.free(spans[uid], self.p.clearance_m):
                return False
            if not self.guard.allows(spans, uid):
                return False
        return True

    def _alternatives(self, goal, surveyor: bool):
        radii = (4.0, 7.0) if surveyor else (8.0, 15.0)
        for radius in radii:
            for k in range(8):
                a = math.tau * k / 8
                yield (round(goal[0] + radius * math.cos(a), 2), round(goal[1] + radius * math.sin(a), 2), goal[2])

    def _replacement(self, w: Work, uid: str, ready: dict, goal) -> str | None:
        relay_min = getattr(getattr(self.relay, "p", None), "min_battery_pct", 0.0) if uid != w.surveyor else 0.0
        options = [u for u in ready.values()
                   if u.id not in w.goals and u.id != uid and u.id not in self.rotations
                   and not any(u.id in other.goals for other in self.works.values())
                   and u.id not in self.going_home and u.batt >= self.p.low_battery_pct
                   and self.commands.get(u.id, {}).get("kind") not in ("land", "return")
                   and u.state != "LANDING" and (u.airborne or u.state == "READY")
                   and u.batt >= max(self.p.min_battery_pct, relay_min)
                   and self.excluded.get((w.job.id, u.id), -math.inf) <= self.now
                   and self._can_serve(u, goal, w, ready)]
        if not options:
            return None
        return min(options, key=lambda u: (self._transit_s(u, goal), u.id)).id

    def _resolve_unreachable(self, t: float, w: Work, uid: str, ready: dict, out: Plan, cause: str) -> bool:
        """Adopt, move, replace, or defer a goal the aircraft cannot reach."""
        goal = w.goals[uid]
        u = ready[uid]
        surveyor = uid == w.surveyor
        kind = "SURVEY_POINT_ADJUSTED" if surveyor else "RELAY_STATION_ADJUSTED"
        key = (w.job.id, uid)
        planned = self.first_goal.setdefault(key, goal)       # the chain's own anchor
        tries = self.alt_tries.get(key, 0)
        if not surveyor and math.dist(u.pos, goal) <= ADOPT_STATION_M and self._formation_ok(w, {uid: u.pos}):
            w.goals[uid] = tuple(round(v, 2) for v in u.pos)
            self.station_assignments[uid] = w.goals[uid]
            self.stalls.pop(uid, None)
            out.events.append((kind, {"uav": uid, "target": w.job.id, "from": _r(goal), "to": _r(u.pos),
                                      "reason": f"{cause}; chain certified where the relay holds"}))
            self.progress_t = self.work_progress_t = t
            return True
        for c in sorted(self._alternatives(planned, surveyor), key=lambda p: math.dist(p, u.pos)):
            if tries >= MAX_ALTERNATIVES:
                break
            if self._stall_count(uid, c) or not self._formation_ok(w, {uid: c}):
                continue
            w.goals[uid] = c
            self.alt_tries[key] = tries + 1
            if not surveyor:
                self.station_assignments[uid] = c
            out.events.append((kind, {"uav": uid, "target": w.job.id, "from": _r(goal), "to": _r(c),
                                      "reason": f"{cause}; clearance-checked alternative {tries + 1}"
                                                f"/{MAX_ALTERNATIVES}"}))
            self.progress_t = self.work_progress_t = t
            return True
        replacement = self._replacement(w, uid, ready, planned)
        if replacement is not None:
            w.goals.pop(uid)
            w.goals[replacement] = planned
            if surveyor:
                w.surveyor = replacement
            else:
                self.station_assignments.pop(uid, None)
                self.station_assignments[replacement] = planned
            self.excluded[(w.job.id, uid)] = t + DEFER_RETRY_S
            out.events.append(("SURVEYOR_REPLACED" if surveyor else "RELAY_REPLACED",
                               {"target": w.job.id, "from": uid, "to": replacement, "point": _r(goal),
                                "reason": cause}))
            self.progress_t = self.work_progress_t = t
            return True
        self._defer(w.job, f"{'survey point' if surveyor else 'relay station'} unreachable: {uid} {cause}",
                    [x for x in ready.values() if x.batt >= self.p.min_battery_pct], out)
        self.work = None
        self.rotations.clear()
        self.progress_t = self.work_progress_t = t
        return False

    def _work_watchdog(self, t: float, w: Work, ready: dict, out: Plan) -> bool:
        """Resolve a goal that stalls repeatedly or that nobody can make progress towards.
        Returns True when the work changed and the pass should end here."""
        stuck = [uid for uid, goal in w.goals.items()
                 if uid in ready and uid not in self.commands and math.dist(ready[uid].pos, goal) > ARRIVAL_M]
        for uid in stuck:
            n = self._stall_count(uid, w.goals[uid])
            row = self.consecutive_stalls.get(uid, 0)
            if n >= MAX_IDENTICAL_RETRIES or row >= GOAL_STALL_LIMIT:
                self.consecutive_stalls[uid] = 0
                self._resolve_unreachable(t, w, uid, ready, out,
                                          f"stalled {max(n, row)}x on the way to its goal")
                return True
        if stuck and t - self.work_progress_t >= BLOCKED_ESCALATE_S:
            uid = min(stuck, key=lambda x: (self.blocked_since.get(x, t), x))
            if t - self.blocked_since.get(uid, t) >= BLOCKED_ESCALATE_S:
                self._resolve_unreachable(t, w, uid, ready, out,
                                          f"no admissible leg for {t - self.blocked_since[uid]:.0f} s")
                return True
        return False

    # ================================================================== handoffs
    def _handoff_point(self, w: Work, low: str, rep: str, station, rep_pos) -> Point | None:
        best = None
        for k in range(12):
            a = math.tau * k / 12
            c = (round(station[0] + HANDOFF_OFFSET_M * math.cos(a), 2),
                 round(station[1] + HANDOFF_OFFSET_M * math.sin(a), 2), station[2])
            with_both = dict(w.goals)
            with_both[rep] = c
            spans = {uid: (p, p) for uid, p in with_both.items()}
            self.guard.clear_cache()
            if not self.guard.free(spans[rep], self.p.clearance_m) or not self.guard.allows(spans, rep):
                continue
            without_low = {uid: s for uid, s in spans.items() if uid != low}
            if not self.guard.allows(without_low, rep):
                continue
            if best is None or math.dist(c, rep_pos) < math.dist(best, rep_pos):
                best = c
        return best

    def _rotate_low_relays(self, t: float, w: Work, ready: dict, out: Plan) -> None:
        """Staged handoff: a fresh aircraft holds beside a low relay's station, the low relay
        is released home only once the chain is certified through the replacement, and the
        replacement then takes the station."""
        for rep, rot in list(self.rotations.items()):
            low = rot["low"]
            if rot.get("work", w.job.id) != w.job.id:
                continue                     # another job's handoff
            if rep not in w.goals or low not in w.goals or rep not in ready:
                del self.rotations[rep]
                continue
            if rep not in self.commands and math.dist(ready[rep].pos, w.goals[rep]) <= ARRIVAL_M:
                station = w.goals.pop(low)
                w.goals[rep] = station
                self.station_assignments.pop(low, None)
                self.station_assignments[rep] = station
                del self.rotations[rep]
                out.events.append(("RELAY_HANDOFF", {"target": w.job.id, "from": low, "to": rep,
                                                     "point": _r(station)}))
                self.progress_t = self.work_progress_t = t
        if any(r.get("work", w.job.id) == w.job.id for r in self.rotations.values()):
            return
        formation = [ready[uid] for uid in w.goals if uid in ready and ready[uid].airborne]
        if not formation:
            return
        needs = self._fold_needs(formation)
        for u in sorted(formation, key=lambda x: (x.batt, x.id)):
            if u.id == w.surveyor or u.batt > needs[u.id] + self.p.trigger_margin_pct + ROTATE_EXTRA_PCT:
                continue
            station = w.goals[u.id]
            rep = self._replacement(w, u.id, ready, station)
            if rep is None:
                continue
            point = self._handoff_point(w, u.id, rep, station, ready[rep].pos)
            if point is None:
                continue
            w.goals[rep] = point
            self.rotations[rep] = {"low": u.id, "station": station, "work": w.job.id}
            out.events.append(("RELAY_ROTATION", {"target": w.job.id, "low": u.id, "battery_pct": round(u.batt, 1),
                                                  "need_pct": round(needs[u.id], 1), "replacement": rep,
                                                  "handoff_point": _r(point), "station": _r(station)}))
            self.progress_t = self.work_progress_t = t
            return

    # ================================================================== returns
    def _escalate_returns(self, t: float, ready: dict, goals: dict, out: Plan, reason: str,
                          patience: float = 1.0) -> None:
        """A return batch that has admitted no leg for BLOCKED_ESCALATE_S, or an aircraft whose
        home legs keep stalling, becomes an independent clearance-planned flight home:
        battery safety outranks the connected envelope."""
        stalled = [uid for uid in goals if uid in ready and uid not in self.commands
                   and self.consecutive_stalls.get(uid, 0) >= GOAL_STALL_LIMIT]
        blocked = []
        if t - self.progress_t >= BLOCKED_ESCALATE_S * patience:
            # Only a pack that cannot afford to keep waiting leaves the guarded fold; a blocked
            # aircraft with charge to spare holds until the formation lets it through.
            blocked = [uid for uid in goals if uid in ready and uid not in self.commands
                       and self.blocked_since.get(uid) is not None
                       and t - self.blocked_since[uid] >= BLOCKED_ESCALATE_S * patience
                       and (ready[uid].battery_rth or ready[uid].batt <= self._fold_needs([ready[uid]])[uid]
                            + self.p.trigger_margin_pct + ROTATE_EXTRA_PCT
                            # a large fleet can gridlock its own fold: do not wait for the
                            # charge to run down before flying home independently
                            or t - self.blocked_since[uid] >= BLOCKED_LONG_S)]
        for uid in sorted(set(stalled) | set(blocked)):
            u = ready[uid]
            since = self.blocked_since.get(uid, t)
            self.consecutive_stalls[uid] = 0
            self._issue(uid, "return", reason="battery" if reason in ("battery", "park") else reason)
            out.events.append(("RETURN_ESCALATED", {
                "uav": uid, "blocked_s": round(t - since, 1), "battery_pct": round(u.batt, 1), "mode": reason,
                "reason": "home legs keep stalling" if uid in stalled else "no admissible guarded home leg"}))

    def _issue(self, uid, kind, **fields):
        self.next_id += 1
        self.commands[uid] = {"id": f"MOVE:{self.next_id}", "kind": kind, **fields}
        self.blocked_since.pop(uid, None)
        self.progress_t = self.now
        if self.work is not None and uid in self.work.goals:
            self.work_progress_t = self.now

    def _independent_layer(self) -> float:
        """Height the companion flies an independent return or reconnect at (companion.py)."""
        layer = getattr(self.relay.p, "relay_alt_m", 55.0) + 25.0
        if self.relay.map is not None:
            layer = min(layer, self.relay.map.fence_alt_m - 4.0)
        return layer

    @staticmethod
    def _home_goals(airborne):
        return {u.id: (*u.pad[:2], 10.0 if math.dist(u.pos[:2], u.pad[:2]) < 60.0 else min(u.alt, 35.0))
                for u in airborne}

    def _move_batch(self, fleet, goals, work: Work | None = None, returning: str | None = None, separated=None,
                    homeward=None):
        if not goals:
            return
        self.guard.clear_cache()
        homeward = homeward or {}
        # An aircraft landing (on its own or by command) occupies its whole descent column.
        spans = {u.id: (u.pos, (u.pos[0], u.pos[1], 0.0)) if u.state == "LANDING" else (u.pos, u.pos)
                 for u in fleet.values() if u.airborne}
        separated = separated or {}
        protected = {uid: (u.pos, u.pos) for uid, u in separated.items()}
        for uid, u in homeward.items():
            if u.state == "RECONNECT" and u.connected:
                # Just back in contact after a lost-link reconnect: keep its new link intact.
                spans[uid] = (u.pos, u.pos)
                continue
            # Its own path home in the independent layer, as a keep-out; it carries nobody's link.
            protected[uid] = (u.pos, (*u.pad[:2], self._independent_layer()))
        for uid, command in self.commands.items():
            if uid in homeward:
                continue
            u = fleet.get(uid) or separated.get(uid)
            if u is None:
                # Do not assume a command in progress has cleared its span.
                return
            start = u.pos
            if command["kind"] == "move":
                end = (*command["pos"], command["alt"])
            elif command["kind"] == "return":
                end = (*u.pad[:2], u.pos[2])
            else:
                end = (start[0], start[1], 0.0)
            (protected if uid in separated else spans)[uid] = (start, end)
        world = self.relay.map
        apron = work is not None and not returning and world is not None and world.apron_ops
        # Keep the Level 5 formation order. GC1 builds its relay chain from
        # the GCS outward, then releases the surveyor on the same guarded route.
        # Short chains build from the apron outward and release the surveyor last. A long
        # chain (T10: 13 relays) is launch-limited, so its farthest station leaves first and
        # the chain is complete one take-off after the last relay; its surveyor leaves when
        # the chain will be ready by the time it gets there.
        caterpillar = apron and work.chain.relays >= self.p.caterpillar_relays
        surveyor_go = (apron and work.surveyor in goals and not fleet[work.surveyor].airborne
                       and (self._surveyor_queue_ready(work, fleet) if caterpillar
                            else self._surveyor_launch_ready(work, fleet)))
        ordered = sorted(goals, key=lambda uid: (
            ((0 if surveyor_go and caterpillar else 2) if uid == work.surveyor else 1) if apron else 0,
            (-math.dist(self.gcs, goals[uid]) if caterpillar else math.dist(self.gcs, goals[uid])) if apron else
            -math.dist(self.gcs, fleet[uid].pos if returning else goals[uid]), uid))
        next_launch = next((uid for uid in ordered
                            if not fleet[uid].airborne and uid not in self.commands), None)
        launches = {}
        if apron:
            assigned = {uid: point for job in self.works.values() for uid, point in job.goals.items()}
            assigned.update(goals)
            for uid, span in spans.items():
                goal = assigned.get(uid)
                if goal is not None:
                    exit_span = self.guard.apron_exit(span[1], goal, self.p.clearance_m, self.p.max_leg_m)
                    if exit_span:
                        launches[uid] = exit_span
        queue_blocked = False
        for uid in ordered:
            if uid in self.commands:
                continue
            u, goal = fleet[uid], goals[uid]
            if not u.airborne:
                if not apron and uid != next_launch:
                    continue
                if apron and uid == work.surveyor and not surveyor_go:
                    continue
                if caterpillar and queue_blocked:
                    continue             # a long chain leaves the apron in formation order
                if apron and self.p.takeoff_lanes and self._arrivals_on(fleet, self._side(u)):
                    continue             # this half of the apron is landing; the other half launches
                if apron and self._inbound_over_apron(homeward):
                    continue             # an aircraft flying itself home is descending onto the apron:
                                         # a take-off now would park below it and trap both
            if returning and math.dist(u.pos[:2], u.pad[:2]) <= self.p.pad_arrival_m:
                landing = (u.pos, (u.pos[0], u.pos[1], 0.0))
                spans[uid] = landing
                if (self.guard.free(landing, self.p.clearance_m, landing_pad=u.pad)
                        and self.guard.allows(spans, uid, protected.values(), heal=True)):
                    self._issue(uid, "land", reason=returning)
                else:
                    spans[uid] = (u.pos, u.pos)
                    self.blocked_since.setdefault(uid, self.now)
                continue
            if not returning and math.dist(u.pos, goal) <= ARRIVAL_M:
                self.blocked_since.pop(uid, None)
                continue
            for dest in self._legs(u, goal, returning, allow_detours=returning or self.blocked_work == (
                    work.job.id if work else None)):
                if math.dist(u.pos, dest) < 0.25:
                    continue
                if self._stall_count(uid, dest) >= MAX_IDENTICAL_RETRIES:
                    continue                 # bounded identical retries: try something else
                span = (u.pos, dest)
                exit_span = None
                if apron and not u.airborne:
                    exit_span = self.guard.apron_exit(dest, goal, self.p.clearance_m, self.p.max_leg_m)
                    if exit_span and not all(self.guard.pair_safe(exit_span, other)
                                             for other in launches.values()):
                        continue             # avoid admitting climbs that trap each other at the exit
                spans[uid] = span
                if (self.guard.free(span, self.p.clearance_m, departure_pad=u.pad)
                        and self.guard.allows(spans, uid, protected.values(), heal=True)):
                    station = work is not None and uid != work.surveyor and math.dist(dest, goal) <= ARRIVAL_M
                    arrival_m = min(ARRIVAL_M, self.p.pad_arrival_m) if returning and dest[:2] == u.pad[:2] else ARRIVAL_M
                    self._issue(uid, "move", pos=list(dest[:2]), alt=dest[2], arrival_m=arrival_m,
                                takeoff=not u.airborne,
                                relay=station, serves=work.job.id if work else "",
                                scan=bool(work and work.sector and uid == work.surveyor and u.airborne))
                    if exit_span:
                        launches[uid] = exit_span
                    break
            else:
                self.blocked_since.setdefault(uid, self.now)
                if u.airborne:
                    spans[uid] = (u.pos, u.pos)
                else:
                    spans.pop(uid, None)
                    queue_blocked = queue_blocked or (apron and work.chain.relays >= self.p.caterpillar_relays)

    def _inbound_over_apron(self, homeward) -> bool:
        """A self-managed return (battery or lost link) near its pad. Its companion descends
        only when the airspace below is clear, and the planner cannot steer it, so nobody
        launches into that airspace until it is down."""
        return any(u.airborne and u.state == "RETURN"
                   and math.dist(u.pos[:2], u.pad[:2]) <= APRON_INBOUND_M for u in (homeward or {}).values())

    def _surveyor_launch_ready(self, work: Work, fleet: dict[str, UavView]) -> bool:
        relays = [fleet[uid] for uid in work.goals if uid != work.surveyor]
        if any(not u.airborne for u in relays):
            return False
        surveyor = fleet[work.surveyor]
        goal = work.goals[surveyor.id]
        route = [surveyor.pos, *work.chain.points, goal]
        route_m = sum(math.dist(a[:2], b[:2]) for a, b in zip(route, route[1:]))
        surveyor_s = (self.guard.apron_climb_alt(goal[2]) / self.p.takeoff_mps + 5.0
                      + route_m / max(self.p.speed_mps, 0.1))
        relay_s = max((self._transit_s(u, work.goals[u.id]) for u in relays
                       if math.dist(u.pos, work.goals[u.id]) > ARRIVAL_M), default=0.0)
        return relay_s <= surveyor_s

    def _side(self, u: UavView) -> int:
        """+1 for a pad north of the apron centre line, -1 south of it."""
        world = self.relay.map
        y0, y1 = world.apron_box[2], world.apron_box[3]
        return 1 if u.pad[1] > (y0 + y1) / 2.0 else -1

    def _lane_alt(self, u: UavView, goal_alt: float) -> float:
        """Take-off lanes: the north half climbs to the apron exit height, the south half
        leaves the apron low (LOW_LANE_ALT_M). 24 m of height keeps the two exits apart, so
        one aircraft from each half can leave at the same time."""
        high = self.guard.apron_climb_alt(goal_alt)
        if not self.p.takeoff_lanes or self._side(u) > 0:
            return high
        return min(high, LOW_LANE_ALT_M)

    def _arrivals_on(self, fleet: dict, side: int) -> bool:
        """An aircraft without a job is coming down on this half of the apron."""
        world = self.relay.map
        x0, x1, y0, y1 = world.apron_box
        centre = ((x0 + x1) / 2.0, (y0 + y1) / 2.0)
        working = {uid for w in self.works.values() for uid in w.goals}
        return any(u.airborne and u.id not in working and self._side(u) == side
                   and math.dist(u.pos[:2], centre) <= max(x1 - x0, y1 - y0) / 2.0 + 40.0
                   for u in fleet.values())

    def _surveyor_queue_ready(self, work: Work, fleet: dict[str, UavView]) -> bool:
        """Long chain: leave the apron when the chain will be complete by the time the surveyor
        gets there. Relays still on the ground count with their place in the take-off queue."""
        surveyor = fleet[work.surveyor]
        surveyor_s = self._transit_s(surveyor, work.goals[surveyor.id])
        relays = [fleet[uid] for uid in work.goals if uid != work.surveyor]
        grounded = sorted((u for u in relays if not u.airborne),
                          key=lambda u: -math.dist(self.gcs, work.goals[u.id]))
        relay_s = max((self._transit_s(u, work.goals[u.id]) for u in relays
                       if u.airborne and math.dist(u.pos, work.goals[u.id]) > ARRIVAL_M), default=0.0)
        for place, u in enumerate(grounded, 1):
            relay_s = max(relay_s, place * self.launch_interval_s() + self._transit_s(u, work.goals[u.id]))
        return relay_s <= surveyor_s

    def _legs(self, u, goal, returning, allow_detours):
        """Candidate direct advances and short detours. Every candidate goes through the gate."""
        x, y, z = u.pos
        world = self.relay.map
        if not u.airborne:
            height = (self._lane_alt(u, goal[2])
                      if not returning and world is not None and world.in_apron_ops(x, y, z) else goal[2])
            yield (x, y, height)
            return
        if not returning:
            exit_span = self.guard.apron_exit(u.pos, goal, self.p.clearance_m, self.p.max_leg_m)
            if exit_span:
                yield exit_span[1]
                return
            transit = self.guard.apron_climb_alt(goal[2])
            if (self.p.takeoff_lanes and world is not None and world.apron_ops
                    and not world.in_apron_ops(x, y, z) and z < transit - ARRIVAL_M
                    and math.dist((x, y), self.gcs[:2]) < 120.0):
                yield (x, y, transit)        # low lane: up to the transit layer clear of the apron
        dx, dy = goal[0] - x, goal[1] - y
        horizontal = math.hypot(dx, dy)
        if horizontal <= ARRIVAL_M:
            yield (x, y, goal[2])
        # Separate height and horizontal transitions so the physics controller
        # can accelerate on either axis without cutting a certified 3-D corner.
        stage_to_station = (not returning and world and world.apron_ops
                            and z <= self.guard.apron_climb_alt(goal[2]) + 2.0
                            and horizontal > ARRIVAL_M)
        if (z < goal[2] - ARRIVAL_M and not stage_to_station) or (
                returning and goal[2] == 10.0 and z > 12.0):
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
        if world and horizontal > 4.0:
            if not world.segment_clear((x, y), goal[:2], z, self.p.clearance_m):
                path = world.plan((x, y), goal[:2], z, self.p.clearance_m)
                if path:
                    wp = path[0]
                    d = math.dist((x, y), wp)
                    fraction = min(1.0, self.p.max_leg_m / max(d, 0.1))
                    yield (x + (wp[0] - x) * fraction, y + (wp[1] - y) * fraction, z)
        if stage_to_station:
            yield (x, y, goal[2])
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
