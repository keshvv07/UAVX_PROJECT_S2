# UAV-X Stage 2 software architecture

What actually runs, and where the flowchart in `UAV-X_SITL_Architecture_Flowchart_1.pdf`
needs correcting. Use the diagram below in the Stage 2 report instead of that flowchart: the
flowchart labels the physics link as MAVLink, draws two nodes that do not exist, and leaves
out the radio emulator that carries all swarm traffic.

![UAV-X Stage 2 architecture as built](architecture_as_built.png)

Vector version: [architecture_as_built.svg](architecture_as_built.svg). The module
(software) view is in the next section, and the path to the organisers' `uavsim`
environment is in the last section.

## Software architecture (modules)

![UAV-X software architecture](architecture_software.png)

Vector version: [architecture_software.svg](architecture_software.svg). Each node is one
OS process; the libraries are imported by the nodes and by the model-in-the-loop harness
(`tools/model_loop`), so the same planner, gate, radio and referee code runs in Gazebo and
in the offline runs. Imports, from the code:

| Node | Libraries it imports |
|---|---|
| `companion` | `ap_client`, `common`, `mission_plan`, `motion_watch`, `radio_endpoint`, `radio_model`, `routing`, `world_map` |
| `gcs` | `camera_vision`, `common`, `coverage`, `mission_plan`, `radio_endpoint`, `radio_model`, `relay_plan`, `routing`, `world_map` |
| `radio_net` | `common`, `radio_backend`, `radio_model`, `world_map` |
| `scenario_manager` | `common`, `radio_model`, `relay_plan`, `world_map` |
| `control_panel` | `common`, `radio_model`, `world_map` |
| `mission_monitor` | `common`, `coverage`, `forest_metrics`, `radio_model`, `referee_checks`, `routing`, `world_map` |
| `poi_detector` | `ap_client`, `camera_vision`, `common` |
| `pov_viewer` | `common`, `pov_grid` |
| `bench_check` | `ap_client`, `common` |

Inside the library layer: `mission_plan` → `connected_motion`, `relay_plan`, `coverage`;
`connected_motion` → `radio_model`, `world_map`; `relay_plan` and `radio_backend` →
`radio_model`; `radio_model` and `radio_endpoint` → `common`; `common` → `world_map`;
`ap_client` → `world_frame`, `common`.

GC1 planning (2 Dec 2026): the GCS runs two PoI jobs at once (`gcs_logic.parallel_jobs`)
plus a sector sweep with spare aircraft. Relays leave the apron nearest station first and
the surveyor last, timed to reach its target as the chain completes. A low aircraft sends
only its own formation home (`ConnectedPlanner._low_aircraft`); if it gets no guarded leg
home for 20 s the whole fleet folds as before.

GC1 time check and emergency PoIs (2 Dec 2026, later):

![Emergency PoIs and the time check](architecture_time_check.png)

Vector version: [architecture_time_check.svg](architecture_time_check.svg).

* **Pad charge 30 s** (`companion.recharge.pad_s`); every landing charges to 100 %.
* **Emergency PoIs, any time, any number.** The console's *Emergency PoIs* box (or
  `tools/emergency_pois.py`) posts `new_poi` with a count, a priority and an optional
  point; it can repeat every N s. `control_panel` expands the count into single requests,
  `scenario_manager` draws a clear site inside relay coverage when no point is given
  (`emergency:` block), spawns the marker, announces it on `/scenario/poi` and logs a
  `DISTURBANCE`. A priority 5 PoI goes to the head of the GCS queue. Requests after the
  fleet has been recalled are refused with the reason.
* **Time check** (`gcs_logic.time_check`). Every planning pass, `Gcs._time_check` asks
  `ConnectedPlanner.time_check` for each open PoI: the job time from the pads
  (take-offs, transit, survey, fold, landings), the time left to the land-by time
  (`duration_s − 20`) and the latest start. A PoI is marked `NO_TIME` (event
  `POI_NO_TIME`, never flown) only when work time is over, when even a direct flight
  (`min_job_s`) misses the end, or when the planner tried it with the aircraft where they
  were, deferred it for lack of time, and a fresh start from the pads is also too late.
* **Clean end.** When the last scheduled PoI has appeared and every PoI is `DONE` or
  `NO_TIME`, the GCS recalls the fleet; otherwise the recall comes at
  `mission_time_s` (2600 s). Every job already admitted can land by 2680 s.
* **Apron safety.** No aircraft takes off from the apron while an aircraft flying
  itself home (self-managed `RETURN`) is within 80 m of its pad
  (`ConnectedPlanner._inbound_over_apron`); a take-off under it trapped both and ran the
  returning aircraft's battery flat in a seed-23 run.
* **Console PoI table:** priority (P1 Routine … P5 Emergency, with the aged queue
  priority), type (scheduled / emergency), time it appeared, status, surveyor, time check
  (start-by and slack, or "no time" with what it needs), report latency, hops.
* **Referee.** `pass.pois_out_of_time: declared` accepts the GCS's `NO_TIME` verdict;
  `allowed` excuses only a PoI that could not fit even if started when it appeared. The
  strict done count and both judgements are in `summary.json` (`metrics.out_of_time`).

ArUco plates (2 Dec 2026, GC1, `aruco:` in `gc1.yaml`):

* **World.** `scenario_manager` gives every site an ArUco id (DICT_4X4_50; the scheduled
  sites take 0-9 in a seeded shuffle, emergency PoIs the next free ids) and spawns a plate:
  the 5 m red plate with a 4.6 m white board on it carrying a 3.9 m marker (0.65 m cells,
  about 9 px each at the 35 m survey height with the 640 px, 1.2 rad camera). The plate SDF
  and texture are written to `<run>/markers/`. The ids are ground truth in
  `target_field.json`; the swarm is never told them.
* **Perception.** `camera_vision.locate_aruco` decodes the plate (OpenCV 4.5 and >= 4.7 APIs;
  a mirrored texture is read too) and geolocates its centre with the same pinhole
  projection as the red-plate detector, which remains the fallback. `poi_detector` publishes
  `PoiDetection.marker_id` (-1 when found by colour only).
* **Reports.** The companion's `POI_REPORT` carries `marker_id`; a PoI first seen by colour
  from too high gets a follow-up report when a later frame reads the id (`POI_ID_READ`).
  The GCS stores the id, the console shows it in the PoI table (ArUco column).
* **Referee.** `metrics.aruco` counts plates, ids read, correct and wrong;
  `pass.aruco_ids: read` requires every completed PoI to be reported with its correct id.

Mission-end safety added with it: a job in progress whose formation could no longer fold
home by the land-by time is abandoned and its aircraft sent home (`WORK_ABANDONED`,
`ConnectedPlanner._land_by_guard`), and an emergency (priority 5) PoI is never held behind
a whole-fleet gather.

## The stack as built

```
                      GAZEBO HARMONIC - one shared world, lock-step physics
                      uavx_forest (organisers' map) or uavx_disaster (quake_town)
                      ground truth - pose, velocity, IMU, GPS, baro, mag, camera, rangefinder
                            |                                        |
         ArduPilot JSON FDM |  UDP 9002 + 10i, one link per UAV      | ros_gz_bridge
         (NOT MAVLink)      v                                        v  camera, rangefinder,
                      ARDUPILOT SITL x N                            navsat, baro, mag, odometry
                      one arducopter process per UAV
                      EKF, control loops, flight modes, geofence
                            |  XRCE-DDS, one shared micro-ROS agent
                            v  /ap/v<SYSID>/... topics and services
 ===========================================================================================
                      ROS 2 HUMBLE
 -------------------------------------------------------------------------------------------
  PER UAV                                      SINGLETONS
   companion            onboard autonomy        radio_net        the emulated mesh radio:
     state machine, ETX routing table,            channel model on ground truth, per-frame
     sector sweep, relay hold, partial             delivery, injected impairments, packets.csv
     route hold, battery and endurance rules          gcs              tasking, coverage, relay
   poi_detector         camera -> ground                           chains, movement gate,
     HSV blob, pinhole projection with the                         watchdog, re-allocation
     rangefinder height, geolocated report      scenario_manager  mission clock, PoI field,
                                                                   console-driven PoIs
                                                control_panel     the evaluator's controls
                                                mission_monitor   referee: logs, metrics,
                                                                   verdict, figures
 -------------------------------------------------------------------------------------------
  SHARED LIBRARIES (no ROS dependency, unit-tested without a simulator)
   world_map   the map: obstacles, canopy, mission area, geofence, pads, A*, radio shadowing
   coverage    camera swath, sector split, lane paths, resumable sweep progress
   routing     ETX distance-vector to the GCS, from neighbour beacons alone
   relay_plan  validated anchors from the channel model
   radio_model the channel equations and the bit error rate
   radio_backend  the seam an external simulator (ns-3) plugs into
   radio_endpoint ARQ, multi-hop forwarding, reverse-path ACKs, retry on route recovery
 ===========================================================================================
                      /uavx/events  ->  events.jsonl, timeseries.csv, packets.csv,
                                        summary.json, images/, map3d.png, map2d.png
```

The autonomy only ever reads what a real aircraft would: its own autopilot over DDS, its
own camera and rangefinder, and whatever arrives over the emulated radio. Ground truth goes
to two places that are not part of the swarm - the radio channel model, which needs real
positions to decide what a link does, and the referee, which needs them to judge the run.

## Corrections to the flowchart

| In the flowchart | What the stack does |
|---|---|
| "Gazebo ⇄ ArduPilot (**MAVLink**, per UAV)", and the two arrows labelled *MAVLink: UAV state → its ArduPilot* and *actuator / motor cmds → Gazebo* | That link is ArduPilot's **JSON SITL FDM protocol over UDP** (port 9002 + 10·instance), served by the `ardupilot_gazebo` plugin. MAVLink exists in the run, but only as MAVProxy's own channel on 14550 + 10·instance, used for the bench motor test and for the force-disarm that simulates a motor failure. Relabel these arrows, or the report claims a protocol the simulation does not use. |
| "ROS 2 … **hosts the entire swarm logic**", drawn as one Mission Command Node plus one Status Monitor Node | The GCS schedules work, relays and connected flight legs. Each companion flies the approved leg, geolocates detections, and makes its routing decisions from local link state and received radio frames. |
| ns-3 as a conditional branch feeding link conditions | The channel is the internal model (`radio_model.py`), which shares its equations and numbers with the Stage 1 simulator and is what the results are validated against. `radio_backend.py` is the documented seam where ns-3 goes; selecting it fails loudly rather than falling back, so a run can never report numbers from a channel it did not use. Q26 permits ns-3, it does not require it. |
| Not shown at all | **radio_net** - the node that actually decides whether a frame arrives. The diagram shows DDS carrying "mission & mode commands" between the GCS and the UAVs, but no swarm traffic crosses DDS: it crosses the emulated radio, which is the whole point. |
| Not shown at all | **scenario_manager** (mission clock, the PoI field; no disturbances of its own), **control_panel** (now required by Q32-Q35), **mission_monitor** (the referee), and the **map** as one artefact shared by Gazebo, the planner, the radio and the referee. |
| Not shown at all | **poi_detector** per UAV (camera → HSV blob → pinhole geolocation → report), **ros_gz_bridge** (camera, navsat, baro, mag, rangefinder, odometry), the shared **micro-ROS agent** (UDP 2019) that carries AP_DDS, and **MAVProxy** per UAV. |
| "mission terrain (landslide scenario)" and "IMU / GPS / LiDAR" | The worlds are `uavx_forest` (the organisers' 1 km forest, GC1), `uavx_forest_500` (Level 5) and `uavx_disaster` (quake_town, used by demo3d). There is no LiDAR: each UAV has IMU, GPS, barometer, magnetometer, a downward camera and a rangefinder (GC1 drops the rangefinder). |
| "MISSION PLANNER / GCS (operator) … manual override available" | There is no Mission Planner and no operator override. `gcs` is an autonomous node, and the web control panel (:8089) can only inject disturbances. |
| "COMMAND STATUS == COMPLETED?" / "LOOP 2 - not completed → hold & re-poll" | Right in spirit, wrong in shape. There is no poll-until-complete loop. The GCS re-plans on a 1 Hz supervise tick and on every event that changes the fleet (a PoI appears, a report arrives, a UAV goes quiet, a battery gets low), and a companion holds if its route to the GCS goes down. |
| "MISSION COMPLETE → GCS DASHBOARD REPORT" | The run ends when every UAV is down or the watchdog fires, and the referee writes `summary.json` with a PASS/FAIL per criterion plus the figures. The live dashboard is the control panel, which is for the evaluator during the run, not a report after it. |

Everything else in the flowchart - one ArduPilot SITL instance per UAV, one shared Gazebo
world, DDS as the autopilot interface and a GCS that tasks the swarm - matches.

## Communication strategy, in numbers

GC1 uses the organisers' 100 m radio range (Q13, `R_COMM`). The GCS mast is at
(-615, 0) m. The farthest permitted PoI spawn, T10, is at (485, 485) m ENU, 1202 m
from the mast.

```
GCS mast -> west-edge midpoint   115 m     1 relay for a live link
GCS mast -> area centre          615 m     6 relays
GCS mast -> T10 (485, 485)       1202 m    13 relays
```

The normal hop spacing is 90 m. The first hop reaches 78 m horizontally because it
climbs from the 10 m antenna to the 60 m relay altitude. A live chain to T10 uses
13 relays and one surveyor. Insufficient relay coverage leaves the target queued.
All of these follow `R_COMM`: at 60 m T10 is unreachable with 14 UAVs, at 150 m it
needs fewer relays (`test_rcomm_fence_scenery.py`).

The GCS checks a conservative connected subgraph for each batch of movements. It
checks radio range, map attenuation and separation across different positions along
each leg. The same guard admits changes of relay position and returns to the pad.
Companions hold on a lost route and retry pending radio frames after it returns.

## What each node decides, and with what information

| Node | Sees | Decides |
|---|---|---|
| `companion` | its own autopilot, its camera, radio frames that reach it, the last orders and chain it was told about | when a guarded leg has finished, when to hold for a route, which neighbour to route through |
| `gcs` | the radio frames that reach it (directly or forwarded), the map | which target can be reached, whether time still allows it (`NO_TIME`), who flies each anchor, which flight legs to admit, and when to recall |
| `radio_net` | ground truth, the map, injected impairments | whether each frame arrives, when, and why not |
| `scenario_manager` | the scenario, the run seed, UAV status | when each PoI appears, where a random emergency PoI goes, and executes what the control console injects |
| `control_panel` | everything on the ROS graph | nothing - it can only inject disturbances (including any number of emergency PoIs), which is the only power an evaluator grading a run should have |
| `mission_monitor` | ground truth and every event | the verdict |

The referee observes Gazebo and radio state independently and measures airborne route
loss outside console radio impairments. Reports still go through the emulated radio.

## The map is one artefact

`uavx_gazebo/maps/<name>.yaml` is read by five consumers, which is what stops the Gazebo
world, the path planner, the radio model and the referee from drifting apart:

- **Gazebo**: the obstacles and the forest canopy become collision and visual geometry, so
  the camera and the rangefinder see what the planner avoids.
- **companion**: A* on a grid at the UAV's flight level, obstacles inflated by the clearance.
  The 726 trees are a canopy *layer*, not 726 obstacles: at 35 m they are nothing to fly
  round, so treating them as obstacles would only make every planner call slow and timid.
- **radio_net**: obstacle attenuation plus foliage loss per metre of canopy a path crosses.
- **gcs**: the same prediction, to place anchors and to judge whether a silent UAV should
  have been audible.
- **mission_monitor**: collisions, clearance, the geofence, and the figures.

The map also carries the geographic origin, and `load_scenario` pins the ENU frame to it.
That is not a detail: the two maps in this repository put their origin in different places
(`quake_town` at the GCS, `forest_rescue` at the centre of the search area, 615 m east of the apron), and
a frame that disagrees with the Gazebo world converts every position goal into a latitude
and longitude somewhere else entirely. `test_scenarios.py` checks the map, the world file
and the loaded frame against each other for every scenario.

## Aligning with the organisers' `uavsim`

The organisers' environment (`meity_grand_challenge` with `uavsim`) runs the same ArduPilot
SITL and Gazebo Harmonic foundation, but each drone is reachable only over MAVLink
(UDP 14650 + 10·i, listed in `manifest.json`) with `ros2_native: false`. It flies the
`ardupilot_iris_gimbal` vehicle, places ArUco 4x4_50 markers (ids 0-9) that appear between
30 s and 30 min, reads R_SAFE, R_COMM and T_MAX_BATTERY from `test/params.yaml`, and defines
the required logs in `LOGGING.md`. The target keeps the swarm logic and changes its edges:

![UAV-X on the organisers' uavsim](architecture_target_uavsim.png)

| Part | Action | Change |
|---|---|---|
| fleet adapter | Replace | pymavlink per drone from `manifest.json` instead of AP_DDS services and the micro-ROS agent |
| perception | Replace | gimbal camera and `cv2.aruco` DICT_4X4_50; the report carries the marker id and image |
| companion logic | Keep | state machine, routing, relay hold, battery rules |
| params loader | Add | R_SAFE, R_COMM and T_MAX_BATTERY from `test/params.yaml` at start-up |
| comms layer | Adapt | R_COMM gate on positions from each drone's own telemetry instead of Gazebo odometry |
| gcs planner | Adapt | search first (no reported PoI positions) and keep searching until the last marker can appear |
| team logger | Add | `/team/mission`, `/team/report` and `/team/comms` as in `LOGGING.md`, next to the `uavsim` run log |
