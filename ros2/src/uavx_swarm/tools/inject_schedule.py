"""Play a disturbance schedule into a live run through the control panel (Gazebo runs).

    python3 tools/inject_schedule.py S1-uav-failure            # default http://127.0.0.1:8089
    python3 tools/inject_schedule.py S5-combined --panel http://127.0.0.1:8089

Uses the same scenario IDs and mission times as tools/model_loop/batch.py, so a Gazebo
run and a model-in-the-loop run of one scenario are directly comparable. Injections go
through POST /api/inject exactly as an evaluator's clicks do, and are logged by the
referee as DISTURBANCE events.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
import urllib.request

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "model_loop"))
from batch import SCENARIOS  # noqa: E402


def _get(url):
    with urllib.request.urlopen(url, timeout=5) as r:
        return json.loads(r.read().decode())


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("scenario", choices=sorted(SCENARIOS))
    ap.add_argument("--panel", default="http://127.0.0.1:8089")
    args = ap.parse_args(argv)
    pending = sorted(SCENARIOS[args.scenario]["disturb"], key=lambda d: d["mission_t"])
    while pending:
        try:
            mission_t = _get(args.panel + "/api/state").get("mission_t")
        except OSError:
            mission_t = None
        if mission_t is not None and mission_t >= pending[0]["mission_t"]:
            body = {k: v for k, v in pending.pop(0).items() if k != "mission_t"}
            req = urllib.request.Request(args.panel + "/api/inject", data=json.dumps(body).encode(),
                                         headers={"Content-Type": "application/json"}, method="POST")
            with urllib.request.urlopen(req, timeout=5) as r:
                print(f"mission t={mission_t:.1f} s injected {body}: {r.read().decode()}", flush=True)
        time.sleep(0.5)
    return 0


if __name__ == "__main__":
    sys.exit(main())
