#!/usr/bin/env python3
"""Read-only arithmetic and integrity audit of the three archived Nav2 endpoints.

This script never imports ROS, starts a simulator, or sends robot commands.
It checks the existing JSON evidence, not a new runtime result.
"""

import argparse
import hashlib
import json
import math
from pathlib import Path
import sys


ARCHIVE = Path(__file__).resolve().parents[1] / "docs/runtime_validation_2026_11_22"
BASELINE = "a2a4f3eadf8e0be43917740fe8c0a515194f7f42"
CASES = ("straight", "positive_turn", "negative_turn")
SOURCE_SHA256 = {
    "SUMMARY.json": "d81d15a5113bd62c35e25215127543d595031606f91a8b640b798e176828089c",
    "straight.json": "dd8f4e440076618b06e71d715e52b5508a459e22f3e34c6984e89b864922d841",
    "positive_turn.json": "e5565ac7076b7f9d94ffb3e50f6ba2a68d89e416f1b4745a922aadba7843a914",
    "negative_turn.json": "2eeba35dd6b50e1aacb00af6d65663d2faa087683e259922d0d7ceebb4360417",
}
READINESS_KEYS = {
    "all_lifecycle_nodes_active", "both_action_servers_ready", "clock_advancing",
    "valid_lidar_received", "map_and_both_costmaps_received",
    "both_footprints_published", "tf_chain_available",
    "initial_localization_position_within_0_25_m",
    "initial_localization_yaw_within_0_25_rad",
    "smoothed_command_is_only_cmd_vel_publisher",
    "bridge_subscribes_to_smoothed_command",
    "controller_and_behaviors_feed_velocity_smoother",
    "no_nonzero_commands_seen",
}
ATOL = 1e-12


def require(condition, field):
    """Fail closed when an expected recorded field cannot be verified."""
    if not condition:
        raise ValueError(field)


def number(value, field):
    """Reject Boolean or non-finite values in numeric evidence."""
    require(type(value) in (float, int) and math.isfinite(value), field)
    return float(value)


def vector(value, length, field):
    """Require a finite numeric vector of the expected size."""
    require(isinstance(value, list) and len(value) == length, field)
    return tuple(number(item, field) for item in value)


def close(observed, expected, field):
    """Compare without a magnitude-dependent relative tolerance."""
    require(math.isclose(number(observed, field), expected,
                         rel_tol=0.0, abs_tol=ATOL), field)


def no_duplicate_keys(pairs):
    """Reject ambiguous JSON objects instead of silently keeping last values."""
    obj = {}
    for key, value in pairs:
        require(key not in obj, f"duplicate JSON key: {key}")
        obj[key] = value
    return obj


def reject_constant(value):
    """Reject nonstandard JSON NaN and infinities."""
    raise ValueError(f"non-finite JSON constant: {value}")


def parse_json(raw):
    """Decode strict JSON for this archive."""
    return json.loads(raw, object_pairs_hook=no_duplicate_keys,
                      parse_constant=reject_constant)


def audit_records(summary, observations):
    """Cross-check summary and observation records and reproduce endpoint math.

    This does not establish independent coordinate transforms or timestamp
    pairing; it uses the recorded target and initial/final ground-truth poses
    exactly as the original observer did.
    """
    require(summary["baseline_commit"] == BASELINE, "baseline_commit")
    close(summary["configured_xy_goal_tolerance_m"], 0.20,
          "configured_xy_goal_tolerance_m")
    close(summary["observer_thresholds"]["position_m"], 0.25, "observer position threshold")
    close(summary["observer_thresholds"]["yaw_rad"], 0.30, "observer yaw threshold")
    rows = summary["trials"]
    require(isinstance(rows, list) and len(rows) == len(CASES), "archive trial count")
    by_case = {row["case"]: row["result"] for row in rows}
    require(set(by_case) == set(CASES), "missing or duplicate case")
    require(set(observations) == set(CASES), "observation case set")
    results = []
    for case in CASES:
        recorded = by_case[case]
        ob = observations[case]
        require(recorded == ob["navigation_result"], f"{case}: summary/observation mismatch")
        require(recorded["request_sent"] is True and recorded["accepted"] is True,
                f"{case}: goal record")
        require(recorded["passed"] is True and recorded["safety_abort"] is None,
                f"{case}: recorded result")
        require(type(recorded["status"]) is int and recorded["status"] == 4
                and type(recorded["error_code"]) is int and recorded["error_code"] == 0
                and recorded["error_msg"] == "", f"{case}: recorded terminal status")
        require(ob["no_navigation_goal_sent"] is False
                and ob["readiness_all_checks_passed"] is True, f"{case}: readiness flag")
        readiness = ob["readiness_checks_before_goal"]
        require(set(readiness) == READINESS_KEYS and all(v is True for v in readiness.values()),
                f"{case}: recorded readiness checks before goal")
        target = vector(recorded["target_map_pose"], 3, f"{case}: target")
        initial = vector(recorded["initial_ground_truth"], 3, f"{case}: initial truth")
        final = vector(recorded["final_ground_truth"], 3, f"{case}: final truth")
        require(vector(ob["poses"]["ground_truth"], 3, f"{case}: observation truth") == final,
                f"{case}: final truth mismatch")
        for key, observed_key in (("last_command", "last_command"),
                                  ("final_truth_speed", "truth_speed")):
            require(vector(recorded[key], 2, f"{case}: {key}") == (0.0, 0.0)
                    and vector(ob[observed_key], 2, f"{case}: {observed_key}") == (0.0, 0.0),
                    f"{case}: recorded final zero values")
        position = math.hypot(final[0] - target[0], final[1] - target[1])
        delta = final[2] - target[2]
        yaw = abs(math.atan2(math.sin(delta), math.cos(delta)))
        displacement = math.hypot(final[0] - initial[0], final[1] - initial[1])
        close(recorded["final_position_error_m"], position, f"{case}: position arithmetic")
        close(recorded["final_yaw_error_rad"], yaw, f"{case}: yaw arithmetic")
        close(recorded["displacement_m"], displacement, f"{case}: displacement arithmetic")
        require(position <= 0.25 and yaw <= 0.30, f"{case}: observer endpoint limits")
        results.append({
            "case": case, "recorded_terminal_status": recorded["status"],
            "recomputed_position_error_m": position, "recomputed_yaw_error_rad": yaw,
            "recomputed_displacement_m": displacement,
            "recorded_readiness_checks_count": len(readiness),
            "recorded_final_command_and_speed_are_zero": True,
        })
    return results


def audit_archive(directory):
    """Verify exact archived files, then recompute saved values."""
    parsed = {}
    for filename, expected in SOURCE_SHA256.items():
        raw = (directory / filename).read_bytes()
        require(hashlib.sha256(raw).hexdigest() == expected, f"archive SHA-256 mismatch: {filename}")
        parsed[filename] = parse_json(raw)
    checks = audit_records(parsed["SUMMARY.json"], {
        case: parsed[case + ".json"] for case in CASES
    })
    return {
        "audit_scope": "Archived endpoint arithmetic and recorded-field consistency only",
        "baseline_commit": BASELINE, "absolute_tolerance": ATOL,
        "source_sha256": dict(SOURCE_SHA256), "archived_case_count": len(checks),
        "cases": checks,
        "limitations": [
            "No ROS, Gazebo, robot or new trajectory run.",
            "No independent coordinate-frame or timestamp alignment verification.",
            "Three distinct archived cases, not a success-rate or trajectory-RMSE benchmark.",
            "December single-goal video is separate evidence and not covered.",
        ],
    }


def main():
    """Read the frozen archive and print a deterministic JSON audit to stdout."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive-dir", type=Path, default=ARCHIVE,
                        help="Directory containing exact copies of the four archived JSON files")
    args = parser.parse_args()
    try:
        report = audit_archive(args.archive_dir)
    except (OSError, ValueError, KeyError, TypeError, OverflowError) as exc:
        print(f"ARCHIVE AUDIT FAILED: {exc}", file=sys.stderr)
        return 1
    print(json.dumps(report, indent=2, sort_keys=True, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
