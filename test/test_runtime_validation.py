
import json
import math
from pathlib import Path
import sys
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from amr_slam_navigation.runtime_validation import (
    CASES, evaluate_navigation_result, make_plan,
    new_run_directory, write_json,
)

def evaluate(**changes):
    values = {
        "status": 4, "safety_abort": None,
        "target": (2.5, 0.0, 0.0),
        "initial_truth": (1.5, 0.0, 0.0),
        "final_truth": (2.4, 0.0, 0.0),
        "last_command": (0.0, 0.0),
        "truth_speed": (0.0, 0.0),
    }
    values.update(changes)
    return evaluate_navigation_result(**values)

def test_case_plans_are_portable():
    for name, target in CASES.items():
        plan = make_plan(name, 219, "amr_runtime_test")
        assert plan["case"] == name
        assert plan["target_map_pose"] == list(target)
        encoded = json.dumps(plan, allow_nan=False)
        assert "/tmp/" not in encoded and "/home/" not in encoded

def test_opposite_yaw_targets_use_relative_error():
    for sign in (1, -1):
        target = (2.5, sign * 1.0, sign * math.pi / 2)
        result = evaluate(
            target=target,
            final_truth=(2.4, sign * 0.9, target[2] + 0.1)
        )
        assert result["passed"]
        assert math.isclose(result["final_yaw_error_rad"], 0.1, abs_tol=1e-12)

def test_yaw_wraparound():
    result = evaluate(
        target=(2.5, 0.0, -math.pi + 0.01),
        final_truth=(2.4, 0.0, math.pi - 0.01)
    )
    assert result["passed"]
    assert math.isclose(result["final_yaw_error_rad"], 0.02, abs_tol=1e-12)

def test_action_success_does_not_override_guard():
    result = evaluate(safety_abort="stale sensor")
    assert not result["passed"]
    assert not result["evaluation_checks"]["no_safety_abort"]

def test_nonfinite_or_missing_measurements_fail():
    for changes in [
        {"final_truth": (float("nan"), 0, 0)},
        {"initial_truth": (float("inf"), 0, 0)},
        {"last_command": None},
        {"truth_speed": (0,)},
        {"target": (2.5, float("inf"), 0)},
    ]:
        result = evaluate(**changes)
        assert not result["passed"]
        assert not result["evaluation_checks"]["finite_measurements"]

def test_nonzero_command_or_motion_fails():
    assert not evaluate(last_command=(0.1, 0))["passed"]
    assert not evaluate(truth_speed=(0.1, 0))["passed"]
    assert not evaluate(truth_speed=(-0.1, 0))["passed"]

def test_failed_action_and_no_displacement_fail():
    assert not evaluate(status=6)["passed"]
    assert not evaluate(initial_truth=(2.4, 0, 0))["passed"]
    assert not evaluate(final_truth=(2.0, 0, 0))["passed"]

def test_invalid_plan_inputs_are_rejected():
    for values in [
        ("unknown", 219, "valid", 75, 60),
        ("straight", -1, "valid", 75, 60),
        ("straight", 233, "valid", 75, 60),
        ("straight", True, "valid", 75, 60),
        ("straight", 219, "", 75, 60),
        ("straight", 219, "invalid partition", 75, 60),
        ("straight", 219, "valid", 0, 60),
        ("straight", 219, "valid", 75, float("nan")),
    ]:
        with pytest.raises(ValueError):
            make_plan(*values)

def test_existing_run_directory_is_preserved(tmp_path):
    directory = new_run_directory(tmp_path / "run")
    marker = directory / "marker"
    marker.write_text("preserve")
    with pytest.raises(FileExistsError):
        new_run_directory(directory)
    assert marker.read_text() == "preserve"

def test_json_records_are_exclusive_and_strict(tmp_path):
    path = tmp_path / "record.json"
    digest = write_json(path, {"passed": True})
    assert len(digest) == 64
    original = path.read_bytes()
    with pytest.raises(FileExistsError):
        write_json(path, {"passed": False})
    assert path.read_bytes() == original
    invalid = tmp_path / "invalid.json"
    with pytest.raises(ValueError):
        write_json(invalid, {"value": float("nan")})
    assert not invalid.exists()
