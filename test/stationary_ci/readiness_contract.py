"""Reference evidence contracts for civilian warehouse simulation.

Read-only diagnostic predicates: no ROS imports, nodes, goals, or velocity publishers.
The observer adapts real samples without inventing source timestamps.
"""
from dataclasses import dataclass

SECOND = 1_000_000_000
MAX_AGE = SECOND
LIFECYCLE = (
    "map_server", "amcl", "controller_server", "planner_server",
    "behavior_server", "bt_navigator", "smoother_server",
    "waypoint_follower", "velocity_smoother",
    "local_costmap/local_costmap", "global_costmap/global_costmap",
)
STREAMS = ("scan", "wheel_odom", "ground_truth", "imu", "amcl_pose")

@dataclass(frozen=True)
class Sample:
    source: int
    receipt: int
    valid: bool = True

@dataclass(frozen=True)
class Lifecycle:
    state: int
    label: str
    requested: int
    received: int
    pending: bool = False

def stamp(x):
    return type(x) is int and x >= 0

def fresh(sample, now, source_now):
    return (isinstance(sample, Sample) and sample.valid is True
            and stamp(sample.source) and stamp(sample.receipt)
            and stamp(now) and stamp(source_now)
            and 0 <= source_now-sample.source <= MAX_AGE
            and 0 <= now-sample.receipt <= MAX_AGE)

def recent_since(previous, current, now):
    return (
        isinstance(previous, Sample) and isinstance(current, Sample)
        and previous.valid is True and current.valid is True
        and stamp(previous.source) and stamp(previous.receipt)
        and fresh(current, now, current.source)
        and previous.source < current.source
        and previous.receipt < current.receipt
    )

def readiness(now, previous_clock, clock, lifecycle, streams,
              endpoint_attributed, existing_checks_passed):
    """Send-time reference check. Clock and AMCL source age are independent
    from receipt age. A stale label cannot remain active indefinitely."""
    clock_ok = recent_since(previous_clock, clock, now)
    source_now = clock.source if clock_ok else None
    checks = {
        "existing_checks": existing_checks_passed is True,
        "endpoint_attributed": endpoint_attributed is True,
        "observed_clock_advancing": clock_ok,
    }
    for name in LIFECYCLE:
        s = lifecycle.get(name)
        checks["lifecycle:"+name] = bool(
            isinstance(s, Lifecycle) and type(s.state) is int and s.state == 3
            and s.label == "active" and s.pending is False and stamp(now)
            and stamp(s.requested) and stamp(s.received)
            and s.requested <= s.received <= now
            and now-s.requested <= MAX_AGE)
    for name in STREAMS:
        checks["fresh:"+name] = fresh(streams.get(name), now, source_now)
    return checks

