"""Drop emergency PoIs into a live run from a terminal (robustness tests, Gazebo or MIL panel).

    python3 tools/emergency_pois.py                          # 1 PoI now, random clear site, priority 5
    python3 tools/emergency_pois.py --count 5                # 5 at once
    python3 tools/emergency_pois.py --at 120 -80 --priority 4
    python3 tools/emergency_pois.py --count 2 --every 180 --start 300 --until 2400
                                                             # 2 every 3 min from t=300 s to t=2400 s

Every drop goes through POST /api/inject exactly like the console's "Emergency PoIs" box,
so the referee logs it as a DISTURBANCE and the GCS checks whether time still allows it.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
import urllib.error
import urllib.request


def _get(url):
    with urllib.request.urlopen(url, timeout=5) as r:
        return json.loads(r.read().decode())


def _post(url, body):
    req = urllib.request.Request(url, data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return json.loads(r.read().decode())
    except urllib.error.HTTPError as exc:
        return json.loads(exc.read().decode() or "{}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--panel", default="http://127.0.0.1:8089")
    ap.add_argument("--count", type=int, default=1, help="PoIs per drop (random sites)")
    ap.add_argument("--priority", type=int, default=5)
    ap.add_argument("--at", nargs=2, type=float, metavar=("EAST", "NORTH"), help="one PoI at this point")
    ap.add_argument("--every", type=float, default=0.0, help="repeat every N s of mission time")
    ap.add_argument("--start", type=float, default=0.0, help="first drop at this mission time")
    ap.add_argument("--until", type=float, default=float("inf"), help="no drops after this mission time")
    args = ap.parse_args(argv)
    body = {"type": "new_poi", "priority": args.priority, "count": 1 if args.at else args.count}
    if args.at:
        body["pos_m"] = list(args.at)
    next_t = args.start
    while True:
        try:
            state = _get(args.panel + "/api/state")
        except OSError:
            time.sleep(1.0)
            continue
        mt = state.get("mission_t")
        if state.get("recall"):
            print(f"fleet recalled ({state['recall']['reason']}): stopping", flush=True)
            return 0
        if mt is not None and mt >= next_t:
            if mt > args.until:
                return 0
            out = _post(args.panel + "/api/inject", body)
            print(f"mission t={mt:.1f} s: {json.dumps(body)} -> {json.dumps(out)}", flush=True)
            if not args.every or out.get("error"):
                return 0 if out.get("ok") else 1
            next_t = mt + args.every
        time.sleep(0.5)


if __name__ == "__main__":
    sys.exit(main())
