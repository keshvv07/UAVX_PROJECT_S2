"""Model-in-the-loop regression of the seed-42 practice failure (tools/model_loop).

Runs the real companion, gcs, radio_net, scenario_manager and mission_monitor code on a
simulated clock with kinematic aircraft, including UAV6's measured pre-take-off slide.
The run is in a subprocess so the ROS stand-in modules never leak into this test session.
"""
import json
import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
RUN = os.path.join(os.path.dirname(HERE), "tools", "model_loop", "run.py")


@pytest.mark.skipif(not os.path.isfile(RUN), reason="model-in-the-loop harness not present")
def test_seed42_spare_reaches_t9_without_a_relay_stall(tmp_path):
    out = tmp_path / "mil"
    proc = subprocess.run([sys.executable, RUN, "--seed", "42", "--spare", "--creep", "seed42",
                           "--duration", "700", "--out", str(out)], capture_output=True, text=True, timeout=600)
    assert proc.returncode == 0, proc.stdout[-2000:] + proc.stderr[-2000:]
    events = [json.loads(line) for line in (out / "events.jsonl").read_text().splitlines() if line.strip()]
    uav6 = [e for e in events if e.get("src") == "uav6"]
    resets = [e for e in uav6 if e["type"] == "POSITION_FRAME_RESET"]
    assert resets and resets[0]["error_m"] > 5.0               # the home reset after the slide was caught
    assert not [e for e in uav6 if e["type"] == "MOVE_STALLED"]  # no phantom stall at the T9 station
    completed = {e["poi_id"] for e in events if e["type"] == "POI_COMPLETED"}
    assert {"T1", "T2", "T6", "T7", "T9"} <= completed
    assert not [e for e in events if e["type"] == "BATTERY_LAND_EMERGENCY"]
