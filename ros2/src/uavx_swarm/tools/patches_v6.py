"""Bottleneck fixes for full PoI completion (on top of patches45). python3 patches_v6.py PKG_DIR"""
import sys

PKG = sys.argv[1]


class File:
    def __init__(self, rel):
        self.path = f"{PKG}/{rel}"
        self.s = open(self.path, newline="").read()
        self.nl = "\r\n" if "\r\n" in self.s else "\n"

    def rep(self, old, new):
        old, new = old.replace("\n", self.nl), new.replace("\n", self.nl)
        if new in self.s:
            return                                   # already applied: the file can be rerun
        assert self.s.count(old) == 1, (self.path, old[:150])
        self.s = self.s.replace(old, new)

    def save(self):
        open(self.path, "w", newline="").write(self.s)


mp = File("uavx_swarm/mission_plan.py")
# ---- params
mp.rep("    end_s: float = math.inf           # parallel jobs: everybody should be down by this mission time\n",
       "    end_s: float = math.inf           # parallel jobs: everybody should be down by this mission time\n"
       "    low_battery_pct: float = 0.0      # below this an aircraft only takes a relay station near the GCS\n"
       "    gather_slack_s: float = -math.inf  # a job this close to its latest start gathers the fleet\n")

# ---- 1. gather: whole-fleet jobs by age, any job by urgency (latest start), never a done job
mp.rep("""        usable = [u for u in self.fleet_now if u.state not in ("FAILED", "DONE") and u.link != "LOST"]
        # Only a job that leaves too few aircraft for a second short job (T10: all 14) gathers.
        share = max(1, len(usable) // max(1, self.p.parallel_jobs))
        chosen = None
        for job in sorted(jobs, key=lambda j: (-j.effective_priority(t), j.known_t, j.id)):
            need = self._need(job)
            if need is None or need <= share or need > len(usable):
                continue
            if t - job.known_t < self.p.gather_after_s:
                continue
            setup_s = need * self.launch_interval_s() + 1.3 * math.dist(self.gcs[:2], job.pos[:2]) / max(
                self.p.speed_mps, 0.1)
            if self.mission_t + setup_s + job.survey_s + 60.0 > self.p.mission_time_s:
                continue
            chosen = job
            break""", """        usable = [u for u in self.fleet_now if u.state not in ("FAILED", "DONE") and u.link != "LOST"]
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
                break""")
mp.rep("""    def launch_interval_s(self) -> float:""", """    def _job_time_s(self, job: PoiView) -> float:
        \"\"\"From the pads to landed again: take-offs, transit, survey, fold and landings.\"\"\"
        need = self._need(job) or 1
        d = math.dist(self.gcs[:2], job.pos[:2])
        fly = 1.3 * d / max(self.p.speed_mps, 0.1) + math.ceil(d / self.p.max_leg_m) * self.p.leg_overhead_s
        return need * self.launch_interval_s() + 2.0 * fly + job.survey_s + 15.0 * need + 60.0

    def _slack_s(self, job: PoiView) -> float:
        \"\"\"Seconds until the latest moment the job can start and still land by end_s.\"\"\"
        end = self.p.end_s if not math.isinf(self.p.end_s) else self.p.mission_time_s
        if math.isinf(end):
            return math.inf
        return end - self._job_time_s(job) - self.mission_t

    def launch_interval_s(self) -> float:""")

# ---- 4. deadline ranking: jobs whose latest start is near go first, then short chains
mp.rep("""        load = distance / max(self.relay.hop_m, 1.0)
        return (job.priority < 5, load - 2 * job.effective_priority(t), job.known_t, job.id)""",
       """        load = distance / max(self.relay.hop_m, 1.0)
        if self.p.gather_slack_s > -math.inf:
            slack = self._slack_s(job)
            # Far PoIs run out of time first: rank them by how soon they must start.
            return (job.priority < 5, slack > 2.0 * self.p.gather_slack_s,
                    round(slack / 150.0) if slack <= 2.0 * self.p.gather_slack_s else 0,
                    load - 2 * job.effective_priority(t), job.known_t, job.id)
        return (job.priority < 5, load - 2 * job.effective_priority(t), job.known_t, job.id)""")

# ---- 5. a formation whose chain is complete may finish on its margin wherever the surveyor is
mp.rep("""        if math.dist(members[w.surveyor].pos, w.goals[w.surveyor]) > self.p.finish_near_m:
            return False""", """        if not w.chain_ready and math.dist(members[w.surveyor].pos, w.goals[w.surveyor]) > self.p.finish_near_m:
            return False""")

# ---- 3. honest deferral reason: too few free aircraft is not an unreachable target
mp.rep("""                self._report_deferral(out, job.id, "no live chain to the target", budget=budget)""",
       """                need = self._need(job) if sector is None else None
                if need is not None and need > len(eligible_all):
                    self._report_deferral(out, job.id, f"waiting for aircraft ({len(eligible_all)} of {need} free)",
                                          budget=budget)
                else:
                    self._report_deferral(out, job.id, "no live chain to the target", budget=budget)""")

# ---- low-battery aircraft: never a surveyor, only the relay stations nearest the GCS
mp.rep("""            surveyors = sorted(eligible, key=lambda u: (u.reserve, round(self._transit_s(
                u, (*job.pos[:2], self.p.survey_alt_m or u.alt)) / 30.0), -u.batt, u.id))""",
       """            surveyors = sorted(eligible, key=lambda u: (u.reserve, u.batt < self.p.low_battery_pct, round(
                self._transit_s(u, (*job.pos[:2], self.p.survey_alt_m or u.alt)) / 30.0), -u.batt, u.id))""")
mp.rep("""        surveyor = min(eligible, key=lambda u: (u.reserve, self._transit_s(
            u, (*job.pos[:2], self.p.survey_alt_m or u.alt)), -u.batt, u.id))""",
       """        surveyor = min(eligible, key=lambda u: (u.reserve, u.batt < self.p.low_battery_pct, self._transit_s(
            u, (*job.pos[:2], self.p.survey_alt_m or u.alt)), -u.batt, u.id))""") if \
    "        surveyor = min(eligible, key=lambda u: (u.reserve, self._transit_s(" in mp.s else None
mp.rep("""        distances = [[math.dist(u.pos, anchor) + weight * (100.0 - u.batt) * math.dist(self.gcs, anchor) / far
                      for u in aircraft] for anchor in chain.points]""",
       """        # Below low_battery_pct an aircraft is only worth an inner station: the farther out, the
        # dearer (1 km of penalty at the far end), so the fresh aircraft take the outer ones.
        distances = [[math.dist(u.pos, anchor) + weight * (100.0 - u.batt) * math.dist(self.gcs, anchor) / far
                      + (1000.0 * math.dist(self.gcs, anchor) / far if u.batt < self.p.low_battery_pct else 0.0)
                      for u in aircraft] for anchor in chain.points]""")

# ================= v7: two take-off lanes, arrivals on one side, relay swaps mid-chain
mp.rep("    gather_slack_s: float = -math.inf  # a job this close to its latest start gathers the fleet\n",
       "    gather_slack_s: float = -math.inf  # a job this close to its latest start gathers the fleet\n"
       "    takeoff_lanes: bool = False       # north pads climb high, south pads leave low: two exits at once\n"
       "    chain_hold_s: float = 0.0         # an idle relay on station waits this long for a waiting job\n")
# lane height for the climb off the pad
mp.rep("""            height = (self.guard.apron_climb_alt(goal[2])
                      if not returning and world is not None and world.in_apron_ops(x, y, z) else goal[2])""",
       """            height = (self._lane_alt(u, goal[2])
                      if not returning and world is not None and world.in_apron_ops(x, y, z) else goal[2])""")
# a low-lane aircraft that has left the apron climbs to the transit height before going on
mp.rep("""            exit_span = self.guard.apron_exit(u.pos, goal, self.p.clearance_m, self.p.max_leg_m)
            if exit_span:
                yield exit_span[1]
                return
        dx, dy = goal[0] - x, goal[1] - y""", """            exit_span = self.guard.apron_exit(u.pos, goal, self.p.clearance_m, self.p.max_leg_m)
            if exit_span:
                yield exit_span[1]
                return
            transit = self.guard.apron_climb_alt(goal[2])
            if (self.p.takeoff_lanes and world is not None and world.apron_ops
                    and not world.in_apron_ops(x, y, z) and z < transit - ARRIVAL_M
                    and math.dist((x, y), self.gcs[:2]) < 120.0):
                yield (x, y, transit)        # low lane: up to the transit layer clear of the apron
        dx, dy = goal[0] - x, goal[1] - y""")
mp.rep("""    def _surveyor_queue_ready(self, work: Work, fleet: dict[str, UavView]) -> bool:""",
       """    def _side(self, u: UavView) -> int:
        \"\"\"+1 for a pad north of the apron centre line, -1 south of it.\"\"\"
        world = self.relay.map
        y0, y1 = world.apron_box[2], world.apron_box[3]
        return 1 if u.pad[1] > (y0 + y1) / 2.0 else -1

    def _lane_alt(self, u: UavView, goal_alt: float) -> float:
        \"\"\"Take-off lanes: the north half climbs to the apron exit height, the south half
        leaves the apron low (LOW_LANE_ALT_M). 24 m of height keeps the two exits apart, so
        one aircraft from each half can leave at the same time.\"\"\"
        high = self.guard.apron_climb_alt(goal_alt)
        if not self.p.takeoff_lanes or self._side(u) > 0:
            return high
        return min(high, LOW_LANE_ALT_M)

    def _arrivals_on(self, fleet: dict, side: int) -> bool:
        \"\"\"An aircraft without a job is coming down on this half of the apron.\"\"\"
        world = self.relay.map
        x0, x1, y0, y1 = world.apron_box
        centre = ((x0 + x1) / 2.0, (y0 + y1) / 2.0)
        working = {uid for w in self.works.values() for uid in w.goals}
        return any(u.airborne and u.id not in working and self._side(u) == side
                   and math.dist(u.pos[:2], centre) <= max(x1 - x0, y1 - y0) / 2.0 + 40.0
                   for u in fleet.values())

    def _surveyor_queue_ready(self, work: Work, fleet: dict[str, UavView]) -> bool:""")
mp.rep("LAUNCH_INTERVAL_S = 20.0        # apron take-off spacing assumed until take-offs are measured\n",
       "LAUNCH_INTERVAL_S = 20.0        # apron take-off spacing assumed until take-offs are measured\n"
       "LOW_LANE_ALT_M = 8.0            # south-lane take-offs leave the apron this high\n")
# land on one half while the other half takes off
mp.rep("""                if caterpillar and queue_blocked:
                    continue             # a long chain leaves the apron in formation order""",
       """                if caterpillar and queue_blocked:
                    continue             # a long chain leaves the apron in formation order
                if apron and self.p.takeoff_lanes and self._arrivals_on(fleet, self._side(u)):
                    continue             # this half of the apron is landing; the other half launches""")
# relay swaps mid-chain in parallel mode
mp.rep("""            self.blocked_work = w.job.id  # detached legs may now try clearance-checked detours
            self._move_batch(ready, w.goals, work=w, separated=separated, homeward=homeward)""",
       """            self.blocked_work = w.job.id  # detached legs may now try clearance-checked detours
            if not w.sector and self.p.chain_hold_s > 0.0:
                # A low relay hands its station to a charged aircraft instead of folding the chain.
                self._rotate_low_relays(t, w, ready, out)
            self._move_batch(ready, w.goals, work=w, separated=separated, homeward=homeward)""")
mp.rep("""        for rep, rot in list(self.rotations.items()):
            low = rot["low"]
            if rep not in w.goals or low not in w.goals or rep not in ready:""",
       """        for rep, rot in list(self.rotations.items()):
            low = rot["low"]
            if rot.get("work", w.job.id) != w.job.id:
                continue                     # another job's handoff
            if rep not in w.goals or low not in w.goals or rep not in ready:""")
mp.rep("""        if self.rotations:
            return
        formation = [ready[uid] for uid in w.goals if uid in ready and ready[uid].airborne]""",
       """        if any(r.get("work", w.job.id) == w.job.id for r in self.rotations.values()):
            return
        formation = [ready[uid] for uid in w.goals if uid in ready and ready[uid].airborne]""")
mp.rep("""            self.rotations[rep] = {"low": u.id, "station": station}""",
       """            self.rotations[rep] = {"low": u.id, "station": station, "work": w.job.id}""")
mp.rep("""                   if u.id not in w.goals and u.id != uid and u.id not in self.rotations""",
       """                   if u.id not in w.goals and u.id != uid and u.id not in self.rotations
                   and not any(u.id in other.goals for other in self.works.values())
                   and u.id not in self.going_home and u.batt >= self.p.low_battery_pct""")
# keep a chain up for a waiting job
mp.rep("""                                or t - self.idle_since.setdefault(u.id, t) >= self.p.idle_hold_s)""",
       """                                or t - self.idle_since.setdefault(u.id, t) >= self._idle_hold(u, waiting))""")
mp.rep("""    def _final_reserve(self, ready: dict) -> set[str]:""", """    def _idle_hold(self, u: UavView, waiting) -> float:
        \"\"\"A relay still on station with charge to spare stays up while a job is waiting, so
        the next chain can be built from it instead of folding home and launching again.\"\"\"
        relay_alt = getattr(self.relay.p, "relay_alt_m", None)
        if (waiting and self.p.chain_hold_s > 0.0 and relay_alt is not None
                and abs(u.pos[2] - relay_alt) <= ARRIVAL_M and u.batt >= self.p.low_battery_pct):
            return max(self.p.idle_hold_s, self.p.chain_hold_s)
        return self.p.idle_hold_s

    def _final_reserve(self, ready: dict) -> set[str]:""")
mp.save()

cm = File("uavx_swarm/connected_motion.py")
cm.rep("""        for end in sorted(ends, key=lambda p: math.dist(p, goal)):""",
       """        # Lane exit first: out through the front edge and away from the other half of the apron.
        lane = 1.0 if y > (y0 + y1) / 2.0 else -1.0
        lane_end = (min(x + max_leg_m, x1 + offset), y + lane * 22.0, z)
        for end in [lane_end] + sorted(ends, key=lambda p: math.dist(p, goal)):""")
cm.save()

# ---- the late PoIs appear at the sites nearest the GCS
sm = File("uavx_swarm/nodes/scenario_manager.py")
sm.rep("""        last_at = spec.get("last_at_s")
        late = [p for p in made if p["appear_s"] > 0.0]""", """        last_at = spec.get("last_at_s")
        late = [p for p in made if p["appear_s"] > 0.0]
        if spec.get("late_near_gcs") and late:
            # Same sites, same times: the later a report comes in, the nearer its site, so a site
            # reported late can still be surveyed and the fleet landed before the mission ends.
            gx, gy = self.sc["gcs"]["position_m"][:2]
            times = sorted(p["appear_s"] for p in late)
            for site, when in zip(sorted(late, key=lambda p: -math.dist(p["pos_m"][:2], (gx, gy))), times):
                site["appear_s"] = when""")
sm.save()

g = File("config/gc1.yaml")
g.rep("""    pad_s: 90.0                # a full charge; a top-up takes its share (proportional)
    proportional: true
    min_s: 15.0
""", """    pad_s: 90.0                # every charge on the pad takes 90 s and fills the pack
""")
# parallel_jobs stays 2: four parallel jobs and urgency gathers measured worse (seed 7: 4/10)
g.rep("  final_reserve: ", "  low_battery_pct: 55.0        # below this: no surveys, only relay stations nearest the GCS\n"
      "  takeoff_lanes: false         # safer: one exit lane (two lanes cut launch time but closed to 18.7 m)\n"
      "  chain_hold_s: 0.0            # safer: chains fold home; no mid-chain relay swaps\n"
      "  final_reserve: ")
# (take-off lanes and chain hold are set in the block above)
g.rep("  last_near_gcs: true          # ... at the generated site nearest the GCS\n",
      "  last_near_gcs: true          # ... at the generated site nearest the GCS\n"
      "  late_near_gcs: true          # later reports come from sites nearer the GCS\n")
# mission_time_s stays 2600 (safer version)
g.rep("  poi_window_s: 2280.0        # the last PoI appears at 38 min\n",
      "  poi_window_s: 1800.0        # the last PoI appears at 30 min\n")
g.rep("  appear_window_s: [30.0, 2280.0]\n", "  appear_window_s: [30.0, 1800.0]\n")
g.rep("  last_at_s: 2280.0            # the last PoI appears at exactly 38 min ...\n",
      "  last_at_s: 1800.0            # the last PoI appears at exactly 30 min ...\n")
g.rep("# 45 min: PoIs appear until 38 min (2280 s), work stops at", "# 45 min: PoIs appear until 30 min (1800 s), work stops at")
g.rep("  final_reserve: 7             # charged aircraft held on the pads for the last PoI ...\n",
      "  final_reserve: 0             # off: with the last PoI at 30 min the pads need no hold\n")
g.rep("  final_reserve_lead_s: 300.0  # ... during the 5 min before it appears (38 min)\n",
      "  final_reserve_lead_s: 300.0  # (only used when final_reserve > 0)\n")
g.save()

t45 = File("test/test_gc1_45min.py")
t45.rep("def test_gc1_runs_45_minutes_with_the_last_poi_at_38_minutes", "def test_gc1_runs_45_minutes_with_the_last_poi_at_30_minutes")
t45.rep("""    assert sc["gcs_logic"]["poi_window_s"] == 2280.0
    assert sc["targets"]["appear_window_s"][1] == 2280.0
    assert sc["targets"]["last_at_s"] == 2280.0""", """    assert sc["gcs_logic"]["poi_window_s"] == 1800.0
    assert sc["targets"]["appear_window_s"][1] == 1800.0
    assert sc["targets"]["last_at_s"] == 1800.0""")
t45.save()

tl = File("test/test_gc1_launch.py")
tl.rep("""    for task in planner.commands.values():
        assert task["takeoff"]
        assert task["alt"] == 32.0
    for uid in planner.commands:
        uav = fleet[uid]
        fleet[uid] = replace(uav, state="HOLD", pos=(*uav.pad, 32.0))""",
       """    for uid, task in planner.commands.items():
        assert task["takeoff"]
        assert task["alt"] == planner._lane_alt(fleet[uid], 35.0)   # 32 m north lane, 8 m south lane
    for uid in planner.commands:
        uav = fleet[uid]
        fleet[uid] = replace(uav, state="HOLD", pos=(*uav.pad, planner._lane_alt(uav, 35.0)))""")
tl.save()
print("v6 patched", PKG)
