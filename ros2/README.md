# UAV-X Stage 2: Gazebo + ArduPilot + ROS 2, level by level

This folder holds the high-fidelity stack for Stage 2, built up through the team's implementation plan:

```
LEVEL 0 bench hardware -> 1 one flying UAV -> 2 + camera -> 3 + companion computer
-> 4 two UAVs + communication -> 5 relay and multi-hop -> GC1 the organisers' mission
```

Levels 0 to 5 are implemented, plus `demo3d` and **`gc1`: the Grand Challenge mission on the
organisers' own map**. Each runs with a single command and ends with a PASS/FAIL verdict from
an independent referee that uses Gazebo ground truth.

Start here if you only read one thing: **[docs/architecture.md](docs/architecture.md)** for
what runs where (and for the two labels in the architecture flowchart that need correcting),
and **[docs/organiser_requirements.md](docs/organiser_requirements.md)** for all 48 answers
from the technical session mapped to the code that satisfies them.
The fast Stage 1 Python simulator (its own repo,
[UAV_SWARM_PROJECT_S1](https://github.com/Ananymous08072008/UAV_SWARM_PROJECT_S1)) stays the place
for 100-seed sweeps. This stack is the realistic check: real ArduPilot firmware, lock-step physics
and sensors, and the same radio model and mission constraints.

### Historical timings on the development laptop (2026-10-13)

The machine: Ryzen 9 8940HX, RTX 5070 Ti, WSL 2 with 32 threads and 7.4 GiB RAM.

These timings predate the guarded movement policy. The updated radio scenarios require a new Gazebo run.

| Level | Verdict | Highlights | Sim / wall time |
|---|---|---|---|
| 0 bench | **PASS 19/19** | all sensors at rate; EKF and GPS within 0.74 m of truth; motor map 1->1, 2->4, 3->2, 4->3 (quad X) | 87 s wall |
| 1 one UAV | **PASS 6/6** | 4/4 waypoints, landing 0.19 m off the pad centre, true max 5.10 m/s | 145 s / 238 s |
| 2 + camera | **PASS 9/9** | 3/3 PoIs found from 5-8 m-off reports; geolocation mean 0.57 m, max 0.69 m; 12 images | 172 s / 265 s |
| 3 + companion | **PASS 11/11** | earlier single-UAV communication benchmark | 193 s / 291 s |
| 4 two UAVs | **PASS 15/15** | failure of E1's owner detected in 11.0 s, E1 re-allocated and ACKed 0.05 s later; the 6 s outage ridden through; live reports 0.06 s or less; separation 25 m or more | 223 s / 552 s |
| 3-D mission (`demo3d`, seed 7; recorded before disturbances moved to the console) | **PASS 14/14** | 7/7 PoIs incl. 2 hidden emergencies; all 7 hidden disturbances handled; geolocation mean 0.72 m; 0 collisions, closest approach to a building 10.7 m; separation 25 m or more | 566 s sim |

Gazebo runs below real time with the cameras on: about 0.65x with one UAV, 0.41x with two,
about 0.25x with three. ArduPilot and Gazebo run in lock-step, so the results do not depend on
that; a run just takes longer on the wall clock (`demo3d` takes about 40 minutes). The organisers'
re-run machine (16 cores, 128 GB, Ubuntu) is faster.

> **Don't attach the Gazebo window to a 3-UAV run that is already going.** On this laptop it
> dropped `demo3d` from about 0.25x to 0.05x real time for the rest of the run, about 2 hours
> instead of 40 minutes. Use `--gui` from the start, and only for one- or two-UAV levels. For
> `demo3d`, look at `map3d.png` and `images/` afterwards.

## What is simulated

| Part | Implementation |
|---|---|
| Autopilot | ArduPilot Copter (master) SITL, one instance per UAV, JSON lock-step with Gazebo |
| Physics and sensors | Gazebo Harmonic (gz-sim 8). **`uavx_forest`** has a 1000 m x 1000 m forest centred on the origin, 726 trees, perimeter posts and a 24-pad GCS apron 615 m west with a 10 m mast. `uavx_disaster` uses the Stage 1 layout with the GCS at the origin, 6 pads and rubble. |
| Drone `uavx_quad` | Iris airframe with IMU (1 kHz), GPS, barometer, magnetometer, **nadir camera** 640x480 at 5 Hz (69 deg FOV: 41 m x 31 m of ground from 30 m), **downward rangefinder** (0.02 to 120 m, 10 Hz) and a colour ID beacon |
| Fake sensors in ROS 2 | **mesh radio** (`radio_net`), **20-minute battery** (on the companion), PoI field reports (`scenario_manager`) |
| Autopilot link | ArduPilot's native ROS 2 interface (XRCE-DDS, one micro-ROS agent): `/ap/v<SYSID>/...` topics and services; GUIDED-mode position goals |
| Mission constraints | speed per scenario (`ap_params: WP_SPD` - 5 m/s in Levels 1-4, the organisers' recommended 10 m/s in `gc1`), 100 m ceiling and a fence that covers the area (ArduPilot); 20 min endurance, 20 m separation, 10 s report deadline (companion / GCS / referee) |
| Radio model | Same equations and numbers as the Stage 1 Python simulator's `communication:` parameters (kept here in `src/uavx_swarm/config/radio.yaml`): log-distance path loss, logistic PDR, 85 % PDR at 100 m and nothing beyond, foliage loss through the canopy, plus injected outage, packet loss, **bit error rate** and jamming. `radio_backend.py` is the documented seam for ns-3 |
| Networking | multi-hop: frames carry `final_dst` and a hop budget, every node forwards on behalf of others, routes come from an **ETX distance-vector table built from neighbour beacons alone** (`routing.py`), ACKs come back along the path the frame arrived on, and anything with no route waits in an ARQ outbox |
| Control | a **centralised control panel** on `http://localhost:8089` (`control_panel.py`): per-UAV kill switch, bit error rate, loss, outage, jamming, battery, endurance, new PoIs - all logged as disturbances; the **only** way a disturbance enters a run |

```
             Gazebo Harmonic (lock-step physics, sensors, uavx_forest / uavx_disaster world)
               |  JSON FDM (UDP 9002+10i)        |  ros_gz_bridge (camera, rangefinder,
               v   NOT MAVLink                   v  GPS, baro, mag, ground truth)
 ArduPilot SITL uavN --XRCE-DDS--> micro-ROS agent --> /ap/vN/*  <---- companion (uavN) ---- poi_detector (uavN)
   (MAVProxy UDP 14550+10i)                                              |  /radio/tx  ^ /uavN/radio/rx
                                                                         v            |
  scenario_manager --/scenario/poi--> gcs <--/gcs/radio/rx-- radio_net (channel model on ground truth)
     (PoIs, console disturbances)        ^                               ^
  control_panel (evaluator) --/scenario/inject_request------------------/
  mission_monitor (referee): ground truth + all events -> events.jsonl, timeseries.csv, summary.json
```

No swarm traffic crosses DDS: DDS is the *autopilot* interface. Everything the swarm says to
itself crosses the emulated radio, which is the point of the exercise.

## Prerequisites

The stack runs inside **WSL 2, Ubuntu 22.04** (the distro `Ubuntu-22.04`, not the WSL default
`docker-desktop`), or on native Ubuntu 22.04:

- ROS 2 Humble (`/opt/ros/humble`) and Gazebo Harmonic
- the ArduPilot ROS 2 workspace `~/ardu_ws` (ardupilot, ardupilot_gz, ardupilot_gazebo, ros_gz,
  micro_ros_agent), with `~/ardu_ws/env.sh` sourced from `~/.bashrc`
- Python: numpy, OpenCV (`cv2`), PyYAML, pymavlink, MAVProxy

## Build (once, and again after changing messages or CMake packages)

From Windows PowerShell:

```bash
wsl -d Ubuntu-22.04
```

Then, inside Ubuntu:

```bash
bash /mnt/c/Users/ASUS/Pictures/Screenshots/TechFest/UAV_SWARM_PROJECT_S2/ros2/setup_ws.sh
```

This creates `~/uavx_ws`, links `src/` to this folder and builds `uavx_interfaces`, `uavx_gazebo` and
`uavx_swarm` with `--symlink-install`. Python, YAML and launch edits made in the repository then
apply without a rebuild. A new scenario file still needs one rebuild, so it gets installed.

## Run a level

```bash
bash ros2/run_level.sh 0
```

`run_level.sh 0` to `run_level.sh 5` run Levels 0 to 5, `run_level.sh demo3d` runs the 3-D
mission, and **`run_level.sh gc1` runs the Grand Challenge mission on
the organisers' map**. Add `--gui` to watch in the Gazebo window, for example
`bash ros2/run_level.sh 4 --gui`. Add `--seed N` to fix the random draws (the PoI field,
radio fading) so a run can be replayed exactly.

Every run gets a fresh directory, `~/uavx_runs/level<N>_<date>_<time>/`, so ArduPilot parameters
from one run never leak into the next. The terminal shows the level's own nodes. At the end you
get the referee's table and `summary.json`, and the script's exit code is 0 only on PASS.
The equivalent raw command is
`ros2 launch uavx_swarm uavx.launch.py scenario:=level4 gui:=true`.

### The levels

| Level | `run_level.sh` | What happens | What the referee checks |
|---|---|---|---|
| **0** Bench | `0` | uav1 powers up on pad 1, nothing flies. `bench_check` measures every sensor, reads back the ArduPilot parameters, waits for pre-arm, compares EKF/GPS with ground truth, runs a MAVLink motor test (each motor at 20 %) and arms/disarms over DDS | 19 checks: sensor rates, camera not blank, rangefinder reads the pad, baro/mag plausible, constraint parameters (`WP_SPD` 5, `FENCE_ALT_MAX` 100, ...), pre-arm, frame alignment within 1.5 m, motor-to-output map, arming |
| **1** One flying UAV | `1` | The companion flies an on-board plan: take off to 30 m, four waypoints at 25-40 m, back to the pad, land | all waypoints, landing error 2 m or less, true speed 5.5 m/s or less, height 100 m or less, no geofence breach |
| **2** + camera | `2` | Three red PoI targets, each with a reported position 5 to 8 m off. The UAV flies to each one, the nadir camera finds the real target, `poi_detector` geolocates it and saves imagery | all 3 found, geolocation error 2.5 m or less (against the true target), imagery saved |
| **3** + companion computer | `3` | One UAV surveys three PoIs within direct GCS coverage; the console can degrade its link | all three reports arrive and the route stays up outside radio impairments |
| **4** two UAVs + communication | `4` | Two UAVs build a relay route for a remote PoI and return under coverage | all reports arrive, separation is maintained, and console disturbances are scored |
| **5** Forest | `05` or `5` | Five UAVs on the original 500 m forest, with GCS camera detection | Reachable-PoI completion, priority score, packet delivery, latency, route availability, 20 m airborne separation and landing by minute 45 |

Scenario files are plain YAML (`src/uavx_swarm/config/level*.yaml`). Copy one to make a new
level, for example with more UAVs, or other PoIs, and run it with
`bash ros2/run_level.sh path/to/my_level.yaml`.

### Level 05 forest mission

Run `bash ros2/run_level.sh 05 --seed 42` and open the local control console on port 8089.
All ten scheduled sites lie inside nominal five-UAV relay coverage. The scenario checks
both the marker and the reported survey position before accepting a placement. The GCS
updates visibility after a declared loss or rejoin. Every received PoI report must
record at least one relay forward for the mission to pass. Full
target-field and exclusion records stay with the referee.

Flight legs require a live route. An unexplained airborne route loss fails the run.
The five UAVs fly assigned surveys and relay duties. At the survey site the UAV sends
a calibrated camera image over the mesh. The GCS detects and geolocates the marker,
saves the JPEG, and sends its confirmation. The radio models each JPEG as one
application frame. Simulated latency does not estimate video streaming bandwidth.

The final scheduled site appears at 38:00 on the mission clock. The GCS recalls
the fleet after completing the work, or at 41:00 to reserve four minutes for landing.
The referee checks the actual last landing against 45:00.

In `summary.json`, mission completion is the fraction of all referee-recorded sites
with a GCS detection, a received report and a GCS completion event. The weighted
score divides the priority earned at those sites by the total priority of the field.
Sites outside relay coverage remain in both denominators and are listed separately.

The 2D console labels each planned relay station with its assigned UAV and lists
recent changes. The final relay history includes old and new assignments, positions,
and times to station. Deployment success measures the fraction of requested station
assignments actually reached. Communication metrics report clean and overall
addressed-hop PDR, simulated latency, routed connection availability and downtime.
Disturbance rows include recovery, subsequent PoI completions and surviving UAV
connectivity through the next injection or run end.

### Live relay coverage in every radio scenario

The GCS proposes complete relay chains for targets. It queues targets with no feasible
chain and tries other work. Each horizontal or vertical flight leg is admitted only
when the planned fleet remains connected to the GCS throughout that leg. The guard also
checks obstacle clearance and airborne separation, and tests overlapping moves without
assuming the aircraft move at the same speed. Return and landing use the same gate.

A UAV that loses its route holds until it can communicate again. Reliable frames stay in
the radio outbox and retry over the restored route. Normal in-range delivery is deterministic
on viable links. Console impairments still affect the radio and are recorded.

### 3-D mission (`demo3d`)

```bash
bash ros2/run_level.sh demo3d
```

Add `--gui` to watch it, then open `http://localhost:8089` to inject disturbances.

**The map.** `quake_town` (`src/uavx_gazebo/maps/quake_town.yaml`) is an earthquake-damaged town
east of the GCS: offices, a hospital and housing 18 to 55 m tall, two collapsed blocks, a 60 m
telecom mast and a landslide ridge. That one file is used by every part of the stack:

- **Gazebo:** the map becomes physics and visuals, so the camera and rangefinder see it.
- **Companions:** each one plans an A* path on a 4 m grid around every obstacle taller than its
  flight level minus 10 m. On the 25 m level the paths weave through town; at 65 m only the
  high-rise and the mast are in the way.
- **`radio_net`:** buildings on a radio path attenuate it by 20 dB per concrete building, so a
  low UAV behind a block loses its link.
- **GCS:** it uses the same map to predict links. A UAV hidden behind a building is not
  mistaken for a failure, and allocation prefers the UAV whose flight level keeps contact over
  the PoI.
- **Referee:** it checks obstacle collisions and the minimum clearance, and draws the run.

**The swarm.** Three UAVs fly the 25, 45 and 65 m levels (20 m vertical separation). There are
five announced PoIs, P4 and P5 appearing later.

**Disturbances.** None are scripted, drawn or generated by any swarm node. The evaluator injects
them from the control console (`http://localhost:8089`): UAV kill, radio outage, packet loss,
bit error rate, jamming, low battery and new emergency PoIs. The swarm meets each one only when
it is injected. The scenario manager refuses any request that does not come from the console.
The last healthy UAV can never be taken out, so the mission stays feasible.

**Pass criteria.** Every announced PoI (and every PoI dropped from the console) is found, surveyed and reported. Every report
made while in GCS contact arrives within 10 s. Every injected disturbance is handled; a run with none passes too (the referee builds the
report template's section 7 table: detection, response, recovery time). There is no collision
between UAVs or with the map, separation stays at least 20 m, and every UAV not hit by the
failure lands on its pad.

The run also leaves `map3d.png`, a 3-D view of the town with each flight path (solid while
linked to the GCS, dotted out of contact), the PoIs, the failure point and the jamming zone,
and `map2d.png`, a top view with the GCS's 100 m radio range.

**An earlier run (seed 7), recorded when `demo3d` still scripted its disturbances.** The draw was:

| Mission t | Scripted disturbance (no longer in the scenario) |
|---|---|
| 37 s | emergency PoI H1 |
| 51 s | jamming |
| 87 s | emergency PoI H2 |
| 91 s | 27 % loss on every link |
| 96 s | motor failure of the busiest UAV (uav1, out of range at the time) |
| 104 s | 5 s outage on uav2 |
| 152 s | uav2 down to 19 % battery |

How the swarm handled it:

- The GCS put each emergency PoI at the head of a queue, 0.5 to 1 s after it appeared (3
  pre-emptions in all).
- uav1 failed out of range, so the GCS first assumed it was alive and buffering. It declared
  uav1 lost when it stayed silent past the 90 s out-of-range limit, then moved its four PoIs.
- uav2 went home on its low battery and released its three PoIs.
- uav3, held in reserve on its pad until then, took over and finished the last five alone.
- The GCS recalled the swarm at t = 467 s with all 7 PoIs done. Completion rate and
  priority-weighted score were both 1.0, and nothing hit a building.

![demo3d, seed 7: 3-D view](docs/demo3d_seed7_map3d.png)
![demo3d, seed 7: top view](docs/demo3d_seed7_map2d.png)

**What this run shows still needs work**, all to be fixed by later levels:

- In the historical run, 5 of 7 reports arrived 32 to 167 s late. The current
  policy gates movement on live coverage.
- Detecting a failure out of range took 91 s. A watchdog based on when the UAV is expected back
  would cut it.

**Bring your own map.** Copy `quake_town.yaml`, change or add obstacles (`box` with
size/yaw/tilt, or `cylinder`), and point a scenario at it with `map: <name>`. Nothing else
changes.

## The Grand Challenge mission (`gc1`)

```bash
bash ros2/run_level.sh gc1                 # 14 UAVs in the 1 km forest
bash ros2/run_level.sh gc1 --seed 42       # replay a particular PoI field
# then open http://localhost:8089
bash ros2/preflight.sh gc1                 # readiness check only, starts nothing
```

`run_level.sh` runs `preflight.sh` first: it checks the ArduPilot / Gazebo / ROS 2 programs and
packages, that the scenario, map and generated world parse (and that `gz sdf` accepts the
world), that every pad is clear of obstacles, that the SITL, DDS and panel ports are free, and
warns about CPU and memory. It stops a run in two seconds instead of three minutes in.
`UAVX_SKIP_PREFLIGHT=1` turns it off.

GC1 scales the static forest rendered by the organisers'
[uavsim at a09359a](https://github.com/NirmanJaiswal36/uavsim/tree/a09359a3fa62b0c887f35518f469c857443bebf5).
The generator spreads the 726 trees and boundary posts across a 1000 m × 1000 m square.
It doubles the width and length of each grass tile and preserves the dimensions of each tree.
The ground station sits 615 m west of the origin and has 24 pads. The matching
planner and radio map is `maps/forest_rescue.yaml`. GC1 continues to place its
red camera targets during the mission. Tree meshes and textures are packaged
locally so Gazebo can load the scenery offline.

The checked-in world is ready to launch. To regenerate it from the organiser
checkout, install PyYAML, Jinja2 and jsonschema in the generator environment:

```bash
python3 src/uavx_gazebo/tools/gen_forest_site.py --uavsim ~/src/uavsim
```

**The mission.** T10 spawns at (485, 485) m ENU at mission start, 15 m inside the
northeast boundaries. The GCS receives the approximate report (481, 481) and the
surveyor locates the marker with its camera. Nine seed-generated PoIs spawn at least
15 m apart from each other and from T10. The run records all their true positions in
`target_field.json`. The GCS also divides the area into nine equal sectors, about 333 m on a side.
The surveyors sweep each in lanes at 35 m, where the camera's 48 m footprint gives 34 m
lanes at 30 % overlap. A UAV that sees something while sweeping reports a sighting under its
own id, and the GCS matches it to whichever PoI it announced within 25 m.

### Communication strategy

The radio range is 100 m (Q13). The farthest permitted spawn location for a PoI is
1,202 m from the mast at (-615, 0) with the 15 m inset.

```
GCS mast -> west-edge midpoint   115 m     1 relay for a live link
GCS mast -> area centre          615 m     6 relays
GCS mast -> T10 (485, 485)       1202 m    13 relays
```

The planning hop spacing is about 90 m. The first horizontal hop is about 78 m
because the route climbs from the 10 m ground antenna to the 60 m relay altitude.
T10 uses 13 relay aircraft and one surveyor. The routing limit counts 14 links, and
the report metric counts 13 forwards. The movement guard reserves 6 m below the
hard radio range for tracking error and checks the map along the planned legs.

GC1 runs two PoI jobs at once and a sector sweep with spare aircraft. Relays leave the
apron nearest station first and the surveyor last, timed to reach its target as the
chain completes. A low aircraft sends only its own formation home; if it gets no guarded
leg home for 20 s, the whole fleet folds as before. Relay deployment, repositioning, and recovery
consume mission time. Reaching the northeast target is a geometry check; full coverage
and all PoI reports within the GC1 limits still require a completed Gazebo run.
The referee records unexpected airborne route loss in
`metrics.network.unexpected_route_down_s` and emits `UNEXPECTED_ROUTE_LOSS`
when it observes a loss outside a console radio impairment.

### Disturbances

`gc1` scripts no disturbance and no swarm node creates one; the swarm learns of a disturbance
only when it is injected. The evaluator injects them live from the control console:

| Disturbance | Console control |
|---|---|
| UAV motor failure | **kill** on that UAV's row |
| low battery | battery |
| radio outage | radio outage (UAV, seconds) |
| packet loss on all links or one UAV | packet loss |
| bit error rate | bit error rate slider |
| jamming | click the map, then radius and dB |
| emergency PoI | shift-click the map |

At most all-but-one UAV can be taken out, so the mission stays feasible.

### Endurance

A 20 minute aircraft cannot cover a mission whose PoIs appear over 700 s on its own, so a UAV
that comes home on its battery lands, waits `pad_s` on the pad and launches again
(`recharge:`). Endurance itself is one number: set `battery.endurance_min` to 15 and the
return-home reserve and relay eligibility adapt, which is what
Q8 asks for. The console changes it mid-run.

## Centralised control panel

```
http://localhost:8089        (started with the run, in `components:`)
```

The organisers asked for a single place to switch an individual UAV off during the mission
and a slider for the bit error rate, with the model responding live rather than the run being
restarted for each change (Q32-Q35). The panel shows the mission clock, every UAV (state,
role, battery, route cost, next hop, hops to the GCS, buffered reports, sweep progress), the
live link graph with the relay chain, the PoIs with their report latency against the 10 s
limit, and a top view of the search area. It changes:

| Control | Effect |
|---|---|
| **kill** per UAV | motors stop and it falls - the same `uav_failure` the scenario fires |
| **bit error rate** 0..1 | with a live readout of what fraction of frames survive (at 2048 bits a frame, 1e-4 delivers 815 in 1000 and 1e-2 delivers none) |
| **packet loss** 0..1 | extra frame loss, per UAV or on every link |
| **radio outage** | a UAV's radio dead for N seconds |
| **jamming** | click the map to place the zone, then radius and dB |
| **battery**, **endurance** | set a level, or change the endurance mid-flight |
| **new PoI** | shift-click the map to drop an emergency PoI anywhere |
| **clear** | remove every impairment |

Every control publishes a `/scenario/inject_request`, which the scenario manager accepts only
from the panel. It is logged as a `DISTURBANCE` and scored by the referee - one code path, one
audit trail, and the panel cannot command a UAV anywhere.
It binds `0.0.0.0` so the page is reachable when the simulation runs in a container; set
`panel_host: 127.0.0.1` in the scenario to keep it local.

## Drone POV window

Levels 3 to 5, `gc1` and `demo3d` open a second window, **UAV-X drone POV**, next to the
control console: every UAV's own camera, live, in one grid with a `Drone N` label on each tile
(2x2 for four UAVs, 4x4 for GC1's 14). It shows the same downward survey camera `poi_detector`
reads (`/<uav>/camera/image`). A UAV whose feed has not started yet shows "no signal".

| Key | Effect |
|---|---|
| `f` | fullscreen on / off |
| `q` or `Esc` | close the window (the run carries on) |

The viewer only watches: it publishes nothing and never ends the run. It needs a display; on a
machine without one (SSH, Docker, CI) it logs one warning and idles. To skip it, use
`bash ros2/run_level.sh gc1 --no-pov` or `ros2 launch uavx_swarm uavx.launch.py ... pov:=false`. Tile
size, columns and refresh rate are the node's `tile_w`, `tile_h`, `cols` and `fps` parameters.
The tiling is in `pov_grid.py` and is unit-tested without a simulator.

## Injecting disturbances

The control console is the only way to inject a disturbance. The old `inject` command-line tool
was removed, no scenario file can schedule one, and `scenario_manager` refuses requests that do
not come from the console.

## What a run leaves behind

| File | Contents |
|---|---|
| `summary.json` | verdict, criteria, and the metrics the organisers listed in Q42: positions, inter-UAV range, battery and endurance, mission start and completion times, communication reliability, PoI detection and reporting - plus coverage, relay and connectivity sections |
| `events.jsonl` | every decision and disturbance, in sim time: state changes, sector assignments, chain plans, relay stations, guarded motion, route changes, reports, re-allocations, recoveries |
| `timeseries.csv` | 2 Hz per UAV: true position, speed, state, battery, GCS link, separation |
| `packets.csv` | every radio frame per hop: source, next hop, final destination, route taken, hops, delivered or why not (`no_link`, `lost`, `outage`), latency, PDR, bit error rate, distance |
| `target_field.json` | the PoI field that was drawn, with the seed - what the swarm was actually looking for |
| `images/` | survey snapshots from the nadir camera with the geolocated targets marked |
| `launch.log`, `0/`, `1/`, `mav.tlog` | full simulator output, per-instance ArduPilot eeprom/logs, MAVLink log |

## Files

```
ros2/
  setup_ws.sh, run_level.sh
  docs/                  architecture.md (what runs where; flowchart corrections)
                         organiser_requirements.md (all 48 answers -> the code)
  src/uavx_interfaces/   RadioPacket (final_dst + ttl: multi-hop), LinkState, NetworkState,
                         PoiDetection
  src/uavx_gazebo/       models/uavx_quad, models/poi_marker
                         worlds/uavx_forest.sdf (the organisers' site), uavx_disaster.sdf
                         maps/forest_rescue.yaml (1 km forest), quake_town.yaml
                         tools/gen_forest_site.py (regenerates both from their uavsim)
                         config/uavx_quad.parm (ArduPilot), config/uavx_quad_bridge.yaml
  src/uavx_swarm/        config/level0..5.yaml, demo3d.yaml, gc1.yaml, radio.yaml
                         launch/uavx.launch.py
    uavx_swarm/          common.py (scenarios, the map-driven ENU frame, events)
                         ap_client.py      ArduPilot over DDS
                         world_map.py      map, canopy, A*, radio shadowing, world generation
                         coverage.py       camera swath, sector split, lanes, sweep progress
                         routing.py        ETX distance-vector to the GCS
                         relay_plan.py     validated live relay anchors
                         mission_plan.py   survey scheduling, relay placement and guarded recall
                         connected_motion.py  connectivity and clearance checks for flight legs
                         radio_model.py    channel equations, bit error rate
                         radio_backend.py  the ns-3 seam
                         radio_endpoint.py ARQ, multi-hop forwarding, reverse-path ACKs
    uavx_swarm/nodes/    bench_check, companion, poi_detector, radio_net, gcs,
                         scenario_manager, control_panel, pov_viewer, mission_monitor
    test/                unit tests, no simulator and no ROS 2 install needed
```

The offline suite runs in about two seconds and is where most of the checking happens - the
organisers' geometry, the coverage planner, the routing table, the live relay and movement guards,
the channel model, multi-hop forwarding, and every scenario's internal consistency:

```bash
cd ros2/src/uavx_swarm && python3 -m pytest -q test
```

## Validation

The offline suite exercises chain geometry, the guard for overlapping aircraft movements,
the radio model, and the planner's dispatch and recall for the bundled fixed targets.
Run Level 5 in Gazebo to check live relay behavior, then run GC1 to measure forest coverage,
report delivery, landing, and communication continuity. Keep `summary.json` and
`events.jsonl` for the verdict and route loss evidence.

[docs/organiser_requirements.md](docs/organiser_requirements.md) links the challenge criteria to code.
