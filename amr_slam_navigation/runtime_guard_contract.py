"""Reference evidence contracts for civilian warehouse simulation.

Pure predicates: no ROS imports, nodes, goals, or velocity publishers.
The observer adapts real samples without inventing source timestamps.
"""
import math
from dataclasses import dataclass

SECOND = 1_000_000_000
MAX_AGE = SECOND
STOP_HOLD = 2 * SECOND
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

@dataclass(frozen=True)
class Ack:
    return_code: int
    goal_ids: tuple
    receipt: int

@dataclass(frozen=True)
class Result:
    goal_id: bytes
    status: int
    error_code: int
    receipt: int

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

def valid_id(value):
    return type(value) is bytes and len(value) == 16 and any(value)

def in_window(value, begin, deadline):
    return all(stamp(x) for x in (value, begin, deadline)) and begin <= value <= deadline

def cancellation(goal_id, cancel_sent_at, deadline, ack, result):
    """An ACK is evidence of accepted cancellation, NOT terminal completion.
    Both messages must be correlated with the single intended goal."""
    ack_ok = (valid_id(goal_id) and isinstance(ack, Ack)
              and type(ack.return_code) is int and ack.return_code == 0
              and type(ack.goal_ids) is tuple and ack.goal_ids == (goal_id,)
              and in_window(ack.receipt, cancel_sent_at, deadline))
    canceled = (valid_id(goal_id) and isinstance(result, Result)
                and result.goal_id == goal_id and type(result.status) is int
                and result.status == 5
                and in_window(result.receipt, cancel_sent_at, deadline))
    return {"ack_accepted_for_goal": ack_ok, "terminal_canceled_for_goal": canceled,
            "cancel_verified": ack_ok and canceled}

def normal_terminal(goal_id, sent_at, deadline, result, aborted):
    return (valid_id(goal_id) and isinstance(result, Result)
            and result.goal_id == goal_id and type(result.status) is int
            and result.status == 4 and type(result.error_code) is int
            and result.error_code == 0 and aborted is False
            and in_window(result.receipt, sent_at, deadline))

def finite_pair(value):
    try:
        return (type(value) is tuple and len(value) == 2
                and all(type(x) in (float, int) and math.isfinite(x) for x in value))
    except (OverflowError, ValueError):
        return False

def stopped_evidence(samples, terminal_receipt, now, source_now, limits):
    """Synthetic observation coverage contract for independent command/truth
    samples. No sample or a repeat must not masquerade as sustained zero."""
    if not all(stamp(v) for v in (terminal_receipt, now, source_now)) or now < terminal_receipt:
        return False
    if len(samples) < 2:
        return False
    previous_cmd = previous_truth = None
    first_receipt = None
    for command, cmd_value, truth, truth_value in samples:
        if (not finite_pair(cmd_value) or not finite_pair(truth_value)
                or not isinstance(command, Sample) or not isinstance(truth, Sample)
                or not all(stamp(v) for v in
                           (command.source, command.receipt, truth.source, truth.receipt))
                or command.valid is not True or truth.valid is not True
                or not (terminal_receipt <= min(command.receipt, truth.receipt)
                        <= max(command.receipt, truth.receipt) <= now)
                or max(abs(v) for v in cmd_value) > limits["command_abs"]
                or abs(truth_value[0]) > limits["linear_stop_m_s"]
                or abs(truth_value[1]) > limits["angular_stop_rad_s"]
                or max(command.source, truth.source) > source_now
                or abs(command.receipt-truth.receipt) > MAX_AGE
                or abs(command.source-truth.source) > MAX_AGE):
            return False
        if previous_cmd is not None:
            for old, current in ((previous_cmd, command), (previous_truth, truth)):
                if not (0 < current.receipt-old.receipt <= MAX_AGE
                        and 0 < current.source-old.source <= MAX_AGE):
                    return False
        else:
            first_receipt = max(command.receipt, truth.receipt)
        previous_cmd, previous_truth = command, truth
    return (min(previous_cmd.receipt, previous_truth.receipt)-first_receipt >= STOP_HOLD
            and fresh(previous_cmd, now, source_now) and fresh(previous_truth, now, source_now))
