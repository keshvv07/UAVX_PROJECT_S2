#!/usr/bin/env bash
# Run one UAV-X level end to end and print its verdict.
#
#   bash ros2/run_level.sh 0                  # bench check
#   bash ros2/run_level.sh 4 --gui            # two UAVs + radio, with the Gazebo window
#   bash ros2/run_level.sh demo3d --seed 42   # 3-D town; inject disturbances from the console
#   bash ros2/run_level.sh my.yaml            # any scenario file
#   bash ros2/run_level.sh gc1 --realtime --seed 42 --no-pov   # 14 UAVs, 4 ms practice physics
#   bash ros2/run_level.sh gc1 --realtime --r-comm 60          # R_COMM changed for one run
#
# Each run gets a fresh directory (~/uavx_runs/<name>_<time>/): ArduPilot eeprom and
# logs, launch.log, events.jsonl, timeseries.csv, packets.csv, images/, map3d.png,
# map2d.png and summary.json.
set -uo pipefail

LEVEL="${1:?usage: run_level.sh <0-5 | scenario name | scenario.yaml> [--gui] [--no-pov] [--seed N] [--realtime] [--spare] [--r-comm M]}"
shift
case "$LEVEL" in 05|level05) LEVEL=5 ;; esac
GUI=false
POV=true
REALTIME=false
SPARE=false
SEED=-1
RCOMM=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --gui) GUI=true ;;
    --realtime) REALTIME=true ;;
    --spare) SPARE=true ;;
    --no-pov) POV=false ;;      # skip the drone point-of-view window
    --seed) SEED="${2:?--seed needs a number}"; shift ;;
    --r-comm) RCOMM="${2:?--r-comm needs a range in metres}"; shift ;;   # R_COMM for this run
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
  shift
done
if [[ -n "$RCOMM" ]]; then
  [[ "$RCOMM" =~ ^[0-9]+([.][0-9]+)?$ ]] || { echo "--r-comm needs a number of metres" >&2; exit 2; }
  export R_COMM="$RCOMM"        # every node reads it (radio_model.load_radio_params)
fi

WS="${UAVX_WS:-$HOME/uavx_ws}"
set +u
source "${ARDU_ENV:-$HOME/ardu_ws/env.sh}"
source "$WS/install/setup.bash"
set -u

# Fail fast on a missing package, a busy port or a world file Gazebo would reject.
if [[ "${UAVX_SKIP_PREFLIGHT:-0}" != "1" ]]; then
  PRE_SCENARIO="$LEVEL"; [[ "$LEVEL" =~ ^[0-9]+$ ]] && PRE_SCENARIO="level$LEVEL"
  bash "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/preflight.sh" "$PRE_SCENARIO" || {
    echo "preflight failed - fix the FAIL lines, or UAVX_SKIP_PREFLIGHT=1 to run anyway" >&2; exit 1; }
fi

if [[ "$LEVEL" =~ ^[0-9]+$ ]]; then SCENARIO="level$LEVEL"; NAME="level$LEVEL"
elif [[ -f "$LEVEL" ]]; then SCENARIO="$(realpath "$LEVEL")"; NAME="$(basename "$LEVEL" .yaml)"
else SCENARIO="$LEVEL"; NAME="$LEVEL"; fi           # a scenario in uavx_swarm/config
if [[ "$REALTIME" == true ]]; then
  [[ "$SCENARIO" == level5 || "$SCENARIO" == gc1 ]] || {
    echo "--realtime is a Level 5 or GC1 practice configuration" >&2; exit 2; }
  NAME="${NAME}_practice"
fi
if [[ "$SPARE" == true && ( "$REALTIME" != true || "$SCENARIO" != level5 ) ]]; then
  echo "--spare requires Level 5 --realtime practice" >&2
  exit 2
fi
[[ -n "${R_COMM:-}" ]] && NAME="${NAME}_r${R_COMM%.*}"
RUN_DIR="$HOME/uavx_runs/${NAME}_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN_DIR"
cd "$RUN_DIR"

# Leftovers from an interrupted run would steal the SITL / MAVLink ports.
pkill -x arducopter 2>/dev/null; pkill -f mavproxy.py 2>/dev/null; pkill -f micro_ros_agent 2>/dev/null
pkill -f "gz sim" 2>/dev/null; pkill -f parameter_bridge 2>/dev/null; sleep 1

echo "UAV-X $NAME -> $RUN_DIR"
START=$(date +%s)
setsid ros2 launch uavx_swarm uavx.launch.py scenario:="$SCENARIO" gui:="$GUI" pov:="$POV" \
  headless_rendering:="${UAVX_HEADLESS_RENDERING:-false}" realtime_practice:="$REALTIME" practice_spare:="$SPARE" run_dir:="$RUN_DIR" seed:="$SEED" \
  > "$RUN_DIR/launch.log" 2>&1 &
LAUNCH_PID=$!
trap 'kill -INT -- -$LAUNCH_PID 2>/dev/null' INT TERM
# Live view of the level's own nodes (the simulator's output stays in launch.log).
tail -n +1 -f "$RUN_DIR/launch.log" --pid=$LAUNCH_PID \
  | tee "${UAVX_LIVE_LOG:-/dev/null}" \
  | grep --line-buffered -E "UAV-X|RuntimeError|\[ERROR\]|\[(bench_check|companion|gcs|radio_net|scenario_manager|mission_monitor|poi_detector)" \
  | sed -u -E 's/\x1b\[[0-9;]*m//g' &
wait $LAUNCH_PID
sleep 2
# make sure nothing is left behind
kill -TERM -- -$LAUNCH_PID 2>/dev/null; sleep 2; kill -KILL -- -$LAUNCH_PID 2>/dev/null
pkill -x arducopter 2>/dev/null; pkill -f mavproxy.py 2>/dev/null; pkill -f micro_ros_agent 2>/dev/null
pkill -f "gz sim" 2>/dev/null

echo
echo "wall time: $(( $(date +%s) - START )) s   run dir: $RUN_DIR"
if [[ -f "$RUN_DIR/summary.json" ]]; then
  python3 - "$RUN_DIR/summary.json" <<'PY'
import json, sys
s = json.load(open(sys.argv[1]))
print(f"LEVEL {s.get('level')} {s.get('name')}: {'PASS' if s.get('pass') else 'FAIL'}")
for c in s.get("results", s.get("criteria", [])):
    print(f"  {'PASS' if c['pass'] else 'FAIL'}  {c['check']:<34} {c.get('value')}")
PY
  python3 -c "import json,sys; sys.exit(0 if json.load(open('$RUN_DIR/summary.json')).get('pass') else 1)"
else
  echo "no summary.json - see $RUN_DIR/launch.log"
  exit 1
fi
