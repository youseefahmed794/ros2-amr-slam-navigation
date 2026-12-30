"""Offline measurement regressions with known trajectories. No ROS required."""
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

root = str(Path(__file__).resolve().parents[1])
if root not in sys.path:
    sys.path.insert(0, root)

from amr_slam_navigation.nav_benchmarks import (
    PoseStamped, compute_localization_error, compute_relative_pose_error, evaluate_navigation,
)
from scripts.benchmark_navigation import load_results, summarize_results


def sample(t, offset=0, yaw=0, frame="common"):
    return PoseStamped(t + offset, 0.0, yaw, t, frame)


class TestPoseAlignment(unittest.TestCase):
    def test_unequal_rates_and_known_bias(self):
        est = [sample(t, 0.04) for t in (0.01, 0.04, 0.08, 0.16)]
        truth = [sample(t) for t in (0, 0.1, 0.2)]
        metrics = evaluate_navigation(est, truth, est[-1])
        self.assertEqual((metrics.localization_pairs, metrics.rpe_intervals), (4, 3))
        self.assertAlmostEqual(metrics.localization_rmse, 0.04)
        self.assertAlmostEqual(metrics.rpe_trans_rmse, 0.0)

    def test_missing_data_is_json_null(self):
        p = sample(0)
        for path, truth, status in (([], [p], "no_estimates"), ([p], [], "no_truth"),
                                    ([p], [sample(1)], "no_valid_pairs")):
            data = evaluate_navigation(path, truth, p).to_dict()
            self.assertEqual(data["localization_status"], status)
            self.assertIsNone(data["localization_rmse_m"])
            self.assertIsNone(data["rpe_trans_rmse_m"])
            json.dumps(data, allow_nan=False)

    def test_no_extrapolation(self):
        path = [sample(t) for t in (0, 0.1, 0.2)]
        result = evaluate_navigation(path, [sample(0.1)], path[-1])
        self.assertEqual(result.localization_status, "partial")
        self.assertEqual(result.localization_pairs, 1)
        self.assertEqual(result.localization_rmse, 0.0)
        self.assertIsNone(result.rpe_rot_rmse)

    def test_exact_endpoints_do_not_authorize_gap_interpolation(self):
        path = [sample(t) for t in (0, 0.2, 0.4)]
        truth = path[::2]
        result = evaluate_navigation(path, truth, path[-1])
        self.assertEqual((result.localization_pairs, result.rpe_intervals), (2, 0))
        self.assertEqual(compute_relative_pose_error(path, truth, 2), (None,)*4)
        self.assertEqual(compute_localization_error([path[1]], truth), (None,)*3)

    def test_shortest_yaw_arc(self):
        truth = [sample(0, yaw=math.radians(179)), sample(0.1, yaw=math.radians(-179))]
        path = [truth[0], sample(0.05, yaw=math.pi), truth[1]]
        result = compute_relative_pose_error(path, truth)
        for number in result:
            self.assertAlmostEqual(number, 0)

    def test_relative_motion_invariant_to_rigid_offset(self):
        truth = [sample(0), sample(1)]
        path = [PoseStamped(5, 3+t, math.pi/2, t) for t in (0, 1)]
        self.assertAlmostEqual(compute_relative_pose_error(path, truth)[1], 0)

    def test_equal_world_vectors_with_wrong_heading(self):
        truth = [sample(0), sample(1)]
        path = [sample(t, yaw=math.pi/2) for t in (0, 1)]
        self.assertAlmostEqual(compute_relative_pose_error(path, truth)[1], math.sqrt(2))

    def test_accumulated_drift(self):
        truth = [sample(t, yaw=t*0.1) for t in range(10)]
        path = [sample(t, t*0.02, t*0.1) for t in range(10)]
        self.assertAlmostEqual(compute_relative_pose_error(path, truth)[1], 0.02)
        self.assertAlmostEqual(compute_relative_pose_error(path, truth, 2)[1], 0.04)

    def test_invalid_sample(self):
        p = sample(1)
        for truth, reason in (([p, p], "invalid_timestamps"), ([p, sample(0)], "invalid_timestamps"),
                              ([sample(-1)], "invalid_timestamps"), ([sample(math.nan)], "nonfinite_pose"),
                              ([sample(1, math.inf)], "nonfinite_pose")):
            with self.assertRaisesRegex(ValueError, reason):
                compute_localization_error([p], truth)
            result = evaluate_navigation([p], truth, p)
            self.assertEqual(result.localization_status, reason)
            self.assertIsNone(result.localization_rmse)

    def test_bad_parameters(self):
        for step in (0, -1, True, 1.5):
            with self.assertRaises(ValueError):
                compute_relative_pose_error([], [], step)
        for gap in (0, -1, math.inf, math.nan):
            with self.assertRaises(ValueError):
                compute_localization_error([], [], max_gap_s=gap)

    def test_unaligned_frames(self):
        path = [sample(t, frame="map") for t in (0, 1)]
        for frame in ("odom", ""):
            gt = [sample(0, frame=frame)]
            state = evaluate_navigation(path, gt, path[-1])
            self.assertEqual(state.localization_status, "incompatible_frames")
            self.assertIsNone(state.localization_rmse)
            self.assertTrue(state.goal_reached)
        data = evaluate_navigation(path, path, sample(1, frame="odom")).to_dict()
        for field in ("goal_reached", "goal_xy_error_m", "optimal_distance_m", "path_efficiency"):
            self.assertIsNone(data[field])
        self.assertEqual(data["localization_pairs"], 2)

    def test_scored_count_keeps_zero_and_skips_invalid_scores(self):
        def row(v, status, pairs, outcome="SUCCEEDED"):
            return dict(localization_rmse_m=v, localization_status=status,
                        localization_pairs=pairs, nav2_result=outcome, path_efficiency=None)
        missing = [row(None, "no_truth", 0), row(0, "no_valid_pairs", 0),
                   row(10, "paired", 2, "FAILED"), row(math.nan, "paired", 2)]
        stats = summarize_results([{"waypoints": missing}])["localization_rmse_m"]
        self.assertEqual(stats["count"], 0)
        self.assertIsNone(stats["mean"])
        more = [row(0, "paired", 2), row(0.1, "partial", 1)]
        stats = summarize_results([{"waypoints": missing + more}])["localization_rmse_m"]
        self.assertEqual(stats["count"], 2)
        self.assertAlmostEqual(stats["mean"], 0.05)

    def test_summary_is_not_a_trial(self):
        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder)
            trial = {"waypoints": [{"nav2_result": "SUCCEEDED", "localization_rmse_m": 0.04}]}
            (base/"trial.json").write_text(json.dumps(trial))
            (base/"benchmark_summary.json").write_text(json.dumps(summarize_results([trial])))
            data = summarize_results(load_results(base))
            self.assertEqual(data["total_trials"], 1)
            self.assertEqual(data["localization_rmse_m"]["legacy_count"], 1)


if __name__ == "__main__":
    unittest.main()
