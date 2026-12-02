"""Replay the GC1 seed-23 disturbance schedule into a live run through the control panel.

    python3 replay_s23_disturbances.py                       # panel at http://127.0.0.1:8089
    python3 replay_s23_disturbances.py --panel http://127.0.0.1:8090

Start the run first (run_level.sh gc1 --realtime --seed 23 ...). The script waits for the
mission clock and posts each injection at the mission time it was made in the reported run
(gc1_practice_20261202_123221), exactly as the console buttons do (POST /api/inject).
Python 3 standard library only.
"""
import argparse
import json
import time
import urllib.error
import urllib.request

# (mission time s, request body) - copied from the run's PANEL_INJECT / DISTURBANCE events
SCHEDULE = [
    (29.9, {"type": "uav_failure", "target": "uav4"}),
    (163.6, {"type": "uav_failure", "target": "uav5"}),
    (221.9, {"type": "ber", "target": "uav1", "ber": 0.211864}),
    (222.8, {"type": "ber", "target": "uav1", "ber": 0.211864}),
    (249.1, {"type": "packet_loss", "target": "uav1", "loss": 0.15}),
    (252.0, {"type": "packet_loss", "target": "uav1", "loss": 0.15}),
    (252.8, {"type": "packet_loss", "target": "uav1", "loss": 0.15}),
    (304.2, {"type": "ber", "target": "uav1", "ber": 0}),
    (304.5, {"type": "packet_loss", "target": "uav1", "loss": 0}),
    # E1: the run drew this site at random; it is given explicitly here so the replay matches
    (332.8, {"type": "new_poi", "priority": 5, "pos_m": [-205.2, -189.4]}),
    (522.5, {"type": "comm_outage", "target": "uav11", "duration_s": 10}),
]


def get(url):
    with urllib.request.urlopen(url, timeout=5) as r:
        return json.loads(r.read().decode())


def post(url, body):
    req = urllib.request.Request(url, data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return json.loads(r.read().decode())
    except urllib.error.HTTPError as exc:
        return json.loads(exc.read().decode() or "{}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--panel", default="http://127.0.0.1:8089")
    args = ap.parse_args()
    pending = list(SCHEDULE)
    print(f"waiting for the mission clock on {args.panel} ...", flush=True)
    while pending:
        try:
            mt = get(args.panel + "/api/state").get("mission_t")
        except OSError:
            mt = None
        if mt is not None and mt >= pending[0][0]:
            at, body = pending.pop(0)
            print(f"mission t={mt:7.1f} s (planned {at:6.1f}) -> {json.dumps(body)}: "
                  f"{json.dumps(post(args.panel + '/api/inject', body))}", flush=True)
            continue
        time.sleep(0.2)
    print("all 11 injections sent", flush=True)


if __name__ == "__main__":
    main()
