"""Pace the practice simulator against elapsed wall time using Gazebo's native rate limit."""
import sys
import threading
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.physics_pb2 import Physics
from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.transport13 import Node


def main(world):
    node = Node()
    service = f"/world/{world}/set_physics"
    lock = threading.Lock()
    latest = None

    def sample(message):
        nonlocal latest
        sim = message.sim_time.sec + message.sim_time.nsec * 1e-9
        with lock:
            latest = (time.monotonic(), sim, message.paused)

    node.subscribe(WorldStatistics, f"/world/{world}/stats", sample)
    rate = 1.0
    previous = None
    while True:
        time.sleep(5)
        with lock:
            current = latest
        if current is None or current[2] or time.monotonic() - current[0] > 1:
            previous = None
            continue
        if previous is not None:
            elapsed = current[0] - previous[0]
            advanced = current[1] - previous[1]
            if elapsed >= 4 and 0 < advanced < 2 * elapsed:
                # Adjust Gazebo's wall-time sleep allowance. The physics step and
                # simulation timestamps still come exclusively from the engine.
                requested = min(1.30, max(0.98, rate + 0.65 * (1 - advanced / elapsed)))
                if abs(requested - rate) >= 0.002:
                    ok, reply = node.request(service, Physics(real_time_factor=requested),
                                             Physics, Boolean, 500)
                    if ok and reply.data:
                        rate = requested
        previous = current


if __name__ == "__main__":
    main(sys.argv[1])
