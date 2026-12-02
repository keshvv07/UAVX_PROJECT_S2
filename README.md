# UAV-X Stage 2 — Resilient BVLOS Swarm (Gazebo + ArduPilot + ROS 2)

A 3-D simulation of an autonomous UAV swarm searching a forest for Points of Interest and
getting its findings back to a Ground Control Station over a radio that cannot reach most of
the area, built on **real ArduPilot firmware (SITL), Gazebo Harmonic physics, and ROS 2
Humble**.

PUSHPAK Grand Challenge 2026 · Grand Challenge 1 — UAV-X: Resilient BVLOS Swarm · Team Sampati.

## The problem, in two numbers

This GC1 variant expands the organisers' 500 m square to **1000 m × 1000 m**.
The launch apron sits 100 m west of the forest edge. The **100 m** radio range gives
the following distances and relay counts.

```
GCS mast → west-edge midpoint   115 m     1 relay for a live link
GCS mast → area centre          615 m     6 relays
GCS mast → T10 (485, 485)       1202 m    13 relays
```

The **14-UAV fleet** runs two PoI jobs at once (`gcs_logic.parallel_jobs`), shorter
relay chains first, and sweeps sectors with aircraft left over. T10, which spawns at
mission start in the northeast, needs 13 relays and one surveyor, the whole fleet. The
other nine PoIs are generated from the seed. The GCS admits each flight leg and relay
move using a live route to the mast. Work beyond available relay coverage remains queued.

## What this simulates

- **The drone** (`uavx_quad`): an ArduPilot quadcopter with IMU, GPS, barometer, magnetometer,
  a downward survey **camera** and a **rangefinder**, flown by real ArduPilot firmware over
  its ROS 2 (DDS) interface — exactly as a companion computer would on the real aircraft.
- **The forest world** (`forest_rescue`) contains 726 trees across a 1000 m × 1000 m
  search area centred on the world origin, with perimeter posts every 40 m. The 24-pad
  apron is 615 m west of the origin and the antenna mast is 10 m tall.
- **The swarm**: the GCS schedules camera lanes, relay positions and recovery while
  preserving the planned connection. The UAVs geolocate targets and forward reports
  through the emulated mesh. An aircraft holds if its route is interrupted.
- **The radio**: log-distance path loss, foliage loss through the canopy, obstacle shadowing,
  and a hard 100 m range. Viable links deliver every frame in a clean run. The control
  console injects outages, packet loss, bit errors and jamming.
- **Disturbances from the control console only**: UAV kills, low batteries, radio outages,
  packet loss, bit error rates, jamming and surprise emergency PoIs are injected live by the
  evaluator. The swarm code and the scenario files generate none, so the swarm never knows
  what is coming.
- **A drone POV window** showing every UAV's own camera live in one labelled grid.
- **A control console** (web page) the evaluator drives: a per-UAV kill switch, a bit error
  rate slider, comms degradation, new PoIs and the rest, all live, all logged as disturbances.

An independent referee scores every run against the challenge metrics and draws a map of
each mission.

## Quick start

You need WSL Ubuntu 22.04 with ArduPilot SITL, Gazebo Harmonic and ROS 2 Humble installed.
Full setup and prerequisites are in **[ros2/README.md](ros2/README.md)**.

**1. Get the code**

```bash
git clone https://github.com/keshvv07/UAVX_PROJECT_S2.git
cd UAVX_PROJECT_S2/ros2
```

**2. Build the workspace (only once)**

```bash
bash setup_ws.sh
```

**3. Run the Grand Challenge mission**

```bash
bash run_level.sh gc1
```

When it starts, open **http://localhost:8089** in a browser.

**4. Run the five-UAV forest or an earlier level**

```bash
bash run_level.sh 05           # five UAVs, original 500 m forest
bash run_level.sh 4 --gui      # an earlier level, with the Gazebo window open
```

For a real-time Level 5 practice flight on an NVIDIA-equipped Docker host, run from the project root:

```bash
docker compose -f compose.yaml -f compose.gpu.yaml run -d --service-ports sim run 5 --realtime --seed 42
```

This practice mode uses a 4 ms physics step, a 125 Hz simulated flight-control loop,
rounded landing contacts, and low-detail tree visuals. The run directory contains
the effective scenario, world, and generated meshes. Camera imagery and ground
contact can differ from the detailed configuration. Actual speed depends on the host.
Pad recharges take 90 simulated seconds (`recharge.pad_s` in `level5.yaml`) and only
start after the aircraft has disarmed within the pad tolerance of its own launch pad.
Add `--spare` after `--realtime`
to stage one reserve UAV on the apron side of the GCS. The planner uses it when
the primary fleet cannot fill a survey and its relay chain.

The 14-UAV GC1 mission has the same practice profile, with light scenery for one GPU:

```bash
docker compose -f compose.yaml -f compose.gpu.yaml run -d --service-ports sim run gc1 --realtime --seed 42
docker compose -f compose.yaml -f compose.gpu.yaml run -d --service-ports -e R_COMM=60 sim run gc1 --realtime --seed 42
```

`gc1.yaml` `scenery:` keeps 300 of the 726 trees (the planner, radio model and referee
use the same 300), draws the grass as one tile and the boundary posts and trees as
merged meshes; `sensors:` runs the survey camera at 4 Hz with a 150 m far clip and drops
the downward rangefinder (the ground is flat, so the EKF height is used).

**Organisers' update (30 Nov 2026).**
- **R_COMM** is one parameter: `max_range_m` in `config/radio.yaml`, a scenario `radio:` block,
  or `R_COMM` in the environment (`run_level.sh gc1 --r-comm 60`). Link budget, planning
  margins (94 % of R_COMM), relay spacing and the referee's range check all follow it.
- **GCS** at (-615, 0) on the 30 × 42 m apron (x -630..-600, y -21..21).
- **Geofence**: the forest, the 100 m corridor and the GCS apron (`geofence.boxes` in
  `maps/forest_rescue.yaml`). Planned paths leave and enter the apron through its front edge.
- **Pad operations**: the organisers' pads are 6 m apart, so take-off, landing and the hover
  over a pad (inside the apron, below 40 m) keep 4 m from a neighbour instead of 20 m. The
  referee reports `min_separation_in_flight_m` (scored) and `min_separation_m` (all pairs).

**5. Run the tests without the simulator**

The offline test suite needs no simulator and no ROS 2 install. From the `ros2` folder:

```bash
cd src/uavx_swarm
python3 -m pytest -q test
```

**6. Model-in-the-loop mission checks (no Gazebo, no ArduPilot)**

`tools/model_loop` runs the real companion, GCS, radio, scenario and referee nodes on a
simulated clock with kinematic aircraft that reproduce ArduPilot's home-relative pose
(HOME moves at arming) and the practice pads' pre-take-off slide. A full Level 5 mission
takes under a minute and writes the usual run directory and `summary.json`. It checks
planning, routing, recovery and scoring logic; it does not model flight dynamics, contact,
EKF noise or the real-time factor, so a Gazebo/SITL run remains the acceptance test.

```bash
cd src/uavx_swarm
python3 tools/model_loop/run.py --seed 42 --spare --creep seed42 --out /tmp/mil_seed42
python3 tools/model_loop/run.py --scenario gc1 --seed 42 --out /tmp/mil_gc1          # 14 UAVs
python3 tools/model_loop/batch.py --out /tmp/mil --only L5 --seeds 42,7,23           # Level 5 matrix
python3 tools/model_loop/batch.py --out /tmp/gc1 --only GC1 --seeds 42,7,23          # GC1: 1/2/3 failures, R_COMM 60/150
python3 tools/report_tables.py /tmp/mil/results.jsonl /tmp/gc1/results.jsonl --out /tmp/report
python3 tools/compare_runs.py BEFORE_RUN_DIR AFTER_RUN_DIR      # before/after table
```

`report_tables.py` writes the Stage 2 report's section 9.2 scenario table, the section 10
metrics (baseline vs under disturbance, mean ± std), the section 7 disturbance table, the
section 7.3 performance-vs-failures figure, an R_COMM sweep and connectivity/coverage plots.

During a Gazebo run, `python3 tools/inject_schedule.py S1-uav-failure` plays the same
disturbance schedule through the control panel (`/api/inject`).

## The levels

The project builds up in levels. Each level adds one capability to the level before it, runs
from the `ros2` folder with `bash run_level.sh <name>` and ends with a PASS or FAIL verdict
from the referee. The referee judges by Gazebo ground truth and not by the swarm's own
opinion of itself.

```mermaid
flowchart TD
    L0["Level 0 : bench check<br/>sensors, parameters, motors, arming"]
    L1["Level 1 : first flight<br/>one UAV flies a waypoint circuit and lands"]
    L2["Level 2 : camera<br/>finds and geolocates ground targets"]
    L3["Level 3 : companion computer<br/>GCS tasking and reporting over the radio"]
    L4["Level 4 : two UAVs<br/>communication, a UAV failure and task re-allocation"]
    L5["Level 05 · Five UAVs<br/>500 m forest and GCS camera detection"]
    GC1["gc1 : the 1 km forest mission<br/>14 UAVs, a live chain for T10, area coverage<br/>and console-controlled disturbances"]
    L0 --> L1 --> L2 --> L3 --> L4 --> L5 --> GC1
    style GC1 stroke-width:3px
```

Also available : `demo3d`, three UAVs in a 3-D town; disturbances are injected from the control console.

## Documentation

Start with **ros2/README.md**. The other two files each go deeper into one area.

**[ros2/README.md](ros2/README.md)** : setup, every level, the mission, the communication
strategy, the control panel and the files each run leaves behind.

**[ros2/docs/architecture.md](ros2/docs/architecture.md)** : what runs where, and how the
ArduPilot, Gazebo and ROS 2 parts connect.

**[ros2/docs/organiser_requirements.md](ros2/docs/organiser_requirements.md)** : all 48
answers from the organisers' technical session, each mapped to the code that satisfies it,
with the open gaps listed.

## Stage 1

The fast Python proof-of-concept simulator from Stage 1 lives in a separate repository:
[UAV_SWARM_PROJECT_S1](https://github.com/Ananymous08072008/UAV_SWARM_PROJECT_S1). It stays
the place for 100-seed sweeps; this repository is the high-fidelity counterpart, and the
relay placement, routing metric and energy rules here are ports of the algorithms proved
there.

## Licence

MIT — see [LICENSE](LICENSE). The `forest_rescue` map is generated from the *coordinates*
published in the organisers' simulation environment; no file from that repository is included
here.
