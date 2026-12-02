"""Select a recent coherent timing snapshot without extending watchdog bounds."""
from collections import deque
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy,qos_profile_sensor_data


def local_sensor_qos(latest=False):
    # State snapshots are replaceable; do not consume queued old robot states.
    return (QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,
                       durability=DurabilityPolicy.VOLATILE) if latest else qos_profile_sensor_data)


def coherent_stamps(history, keys, sim, wall, age, skew, heartbeat):
    eligible={key:[(s,w) for s,w in history.get(key,())
                   if -skew<=sim-s<=age and 0<=wall-w<=heartbeat] for key in keys}
    if any(not values for values in eligible.values()):return None
    # The oldest latest sample limits the newest possible coherent window.
    end=min(max(s for s,_ in values) for values in eligible.values())+skew
    selected={key:max((s for s,_ in values if s<=end+1e-12),default=float('-inf'))
              for key,values in eligible.items()}
    if max(selected.values())-min(selected.values())>skew+1e-12:return None
    return selected


class SourceSnapshots:
    """Defer early DDS deliveries until eligible against the received clock.

    Never shift /clock or message stamps. Retained snapshots expire at the
    original source-age and wall-heartbeat bounds, even if newer messages
    keep arriving with invalid future stamps.
    """
    def __init__(self):
        self.history = {}

    def append(self, key, source_stamp, wall, value):
        self.history.setdefault(key, deque(maxlen=64)).append((source_stamp, wall, value))

    def select(self, keys, sim, wall, age=.05, skew=.02, heartbeat=.15):
        timing = {key: [(s, w) for s, w, _ in self.history.get(key, ())] for key in keys}
        stamps = coherent_stamps(timing, keys, sim, wall, age, skew, heartbeat)
        if stamps is None:
            return None
        return {key: next(v for s, _, v in reversed(self.history[key]) if s == stamps[key])
                for key in keys}
