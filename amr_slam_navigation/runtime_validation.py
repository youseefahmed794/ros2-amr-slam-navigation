
import hashlib
import json
import math
import re
from pathlib import Path
from types import MappingProxyType

CASES = MappingProxyType({
    "straight": (2.5, 0.0, 0.0),
    "positive_turn": (2.5, 1.0, math.pi / 2),
    "negative_turn": (2.5, -1.0, -math.pi / 2),
})
LIMITS = MappingProxyType({
    "position_m": 0.25,
    "yaw_rad": 0.30,
    "minimum_displacement_m": 0.50,
    "command_abs": 0.001,
    "linear_stop_m_s": 0.02,
    "angular_stop_rad_s": 0.05,
    "freshness_wall_s": 1.0,
    "clearance_m": 0.60,
    "max_tilt_deg": 5.0,
    "max_tf_delta_s": 0.50,
})

def make_plan(case, domain_id, partition, startup_seconds=75.0, goal_timeout=60.0):
    if case not in CASES:
        raise ValueError("Unknown navigation case")
    if type(domain_id) is not int or not 0 <= domain_id <= 232:
        raise ValueError("Invalid ROS domain ID")
    if not isinstance(partition, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,96}", partition):
        raise ValueError("Invalid Gazebo partition")
    for value in (startup_seconds, goal_timeout):
        if type(value) not in (int, float) or not math.isfinite(value) or not 1 <= value <= 180:
            raise ValueError("Timeout must be finite and between 1 and 180 seconds")
    return {
        "schema_version": 1,
        "case": case,
        "target_map_pose": list(CASES[case]),
        "ros_domain_id": domain_id,
        "gz_partition": partition,
        "startup_seconds": float(startup_seconds),
        "goal_timeout_seconds": float(goal_timeout),
        "limits": dict(LIMITS),
        "simulation_only": True,
    }

def new_run_directory(path):
    directory = Path(path).expanduser().resolve()
    directory.mkdir(parents=True, exist_ok=False)
    return directory

def write_json(path, payload):
    encoded = (json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) + "\n").encode()
    with Path(path).open("xb") as handle:
        handle.write(encoded)
    return hashlib.sha256(encoded).hexdigest()

def _vector(value, length):
    try:
        if isinstance(value, (str, bytes)) or len(value) != length:
            return None
        converted = tuple(float(x) for x in value)
        return converted if all(math.isfinite(x) for x in converted) else None
    except (TypeError, ValueError, OverflowError):
        return None

def evaluate_navigation_result(
    status, safety_abort, target, initial_truth, final_truth,
    last_command, truth_speed
):
    vectors = [
        _vector(target, 3), _vector(initial_truth, 3),
        _vector(final_truth, 3), _vector(last_command, 2),
        _vector(truth_speed, 2),
    ]
    checks = {
        "action_succeeded": status == 4,
        "no_safety_abort": safety_abort is None,
        "finite_measurements": all(value is not None for value in vectors),
    }
    if not checks["finite_measurements"]:
        return {
            "passed": False,
            "evaluation_checks": checks,
            "measurement_error": "Missing, malformed or nonfinite measurement",
        }

    target, initial, final, command, speed = vectors
    distance = math.hypot(final[0] - target[0], final[1] - target[1])
    yaw_error = abs(math.atan2(
        math.sin(final[2] - target[2]),
        math.cos(final[2] - target[2])
    ))
    movement = math.hypot(final[0] - initial[0], final[1] - initial[1])
    checks.update({
        "position_within_threshold": distance <= LIMITS["position_m"],
        "yaw_within_threshold": yaw_error <= LIMITS["yaw_rad"],
        "sufficient_displacement": movement >= LIMITS["minimum_displacement_m"],
        "zero_command": max(abs(x) for x in command) <= LIMITS["command_abs"],
        "physically_stopped": (
            abs(speed[0]) <= LIMITS["linear_stop_m_s"]
            and abs(speed[1]) <= LIMITS["angular_stop_rad_s"]
        ),
    })
    return {
        "passed": all(checks.values()),
        "evaluation_checks": checks,
        "final_position_error_m": distance,
        "final_yaw_error_rad": yaw_error,
        "displacement_m": movement,
    }
