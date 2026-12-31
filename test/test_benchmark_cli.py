"""Regression tests for the offline benchmark-summary CLI."""
import json
import subprocess
import sys
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'benchmark_navigation.py'


def run_summary(directory):
    return subprocess.run(
        [sys.executable, str(SCRIPT), '--results-dir', str(directory)],
        capture_output=True, text=True, check=False,
    )


def write_trial(directory):
    (directory / 'trial.json').write_text(json.dumps({'waypoints': [{
        'nav2_result': 'SUCCEEDED', 'path_efficiency': 0.9,
        'localization_rmse_m': 0.05, 'wall_time_s': 1.5,
        'path_length_m': 2.0, 'optimal_distance_m': 1.8,
    }]}))


def test_cli_summary_rerun_does_not_count_report(tmp_path):
    write_trial(tmp_path)
    first = run_summary(tmp_path)
    assert first.returncode == 0, first.stderr
    summary_file = tmp_path / 'benchmark_summary.json'
    first_summary = json.loads(summary_file.read_text())
    second = run_summary(tmp_path)
    assert second.returncode == 0, second.stderr
    second_summary = json.loads(summary_file.read_text())
    assert first_summary['total_trials'] == second_summary['total_trials'] == 1
    assert first_summary['total_waypoints'] == second_summary['total_waypoints'] == 1
    assert first_summary['success_rate'] == second_summary['success_rate'] == 1.0


def test_cli_ignores_unrelated_reports_and_no_waypoint_input(tmp_path):
    (tmp_path / 'metadata.json').write_text(json.dumps({'notes': 'fixture'}))
    (tmp_path / 'list.json').write_text('[]')
    empty = run_summary(tmp_path)
    assert empty.returncode == 0, empty.stderr
    assert not (tmp_path / 'benchmark_summary.json').exists()

    (tmp_path / 'empty_trial.json').write_text('{"waypoints": []}')
    no_waypoints = run_summary(tmp_path)
    assert no_waypoints.returncode == 0, no_waypoints.stderr
    assert not (tmp_path / 'benchmark_summary.json').exists()
