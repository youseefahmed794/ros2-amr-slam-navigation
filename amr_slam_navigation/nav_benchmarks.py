"""
Navigation benchmark utilities.

Measures path efficiency, localization accuracy, and obstacle avoidance
performance by comparing Nav2-followed paths against ground truth and
optimal straight-line distances.
"""
from __future__ import annotations

import math
from bisect import bisect_left
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np


@dataclass
class PoseStamped:
    """Lightweight pose for benchmarking (avoids ROS dependency in tests)."""
    x: float
    y: float
    yaw: float
    stamp: float  # seconds
    frame_id: str = "common"  # pre-aligned offline inputs


@dataclass
class NavigationMetrics:
    """Aggregate metrics for a navigation run."""
    # Goal-reaching
    goal_reached: bool = False
    goal_xy_error: float = float('inf')
    goal_yaw_error: float = float('inf')
    time_to_goal: float = float('inf')

    # Path quality
    path_length: float = 0.0
    optimal_distance: Optional[float] = None
    path_efficiency: Optional[float] = None  # optimal / actual (1.0 = perfect)

    # Smoothness
    mean_curvature: float = 0.0
    max_curvature: float = 0.0
    jerk_metric: float = 0.0

    # Localization
    mean_localization_error: Optional[float] = None
    max_localization_error: Optional[float] = None
    localization_rmse: Optional[float] = None
    rpe_trans_rmse: Optional[float] = None
    rpe_rot_rmse: Optional[float] = None
    localization_status: str = "no_estimates"
    estimate_count: int = 0
    localization_pairs: int = 0
    rpe_intervals: int = 0

    # Safety
    min_obstacle_clearance: float = float('inf')
    collision_count: int = 0

    def to_dict(self) -> dict:
        """Serialize to JSON-friendly dictionary."""
        def rounded(value, digits):
            return round(value, digits) if value is not None and math.isfinite(value) else None
        return {
            'localization_status': self.localization_status,
            'estimate_count': self.estimate_count,
            'localization_pairs': self.localization_pairs,
            'rpe_intervals': self.rpe_intervals,
            'goal_reached': self.goal_reached if math.isfinite(self.goal_xy_error) else None,
            'goal_xy_error_m': rounded(self.goal_xy_error, 4),
            'goal_yaw_error_rad': rounded(self.goal_yaw_error, 4),
            'time_to_goal_s': rounded(self.time_to_goal, 2),
            'path_length_m': rounded(self.path_length, 3),
            'optimal_distance_m': rounded(self.optimal_distance, 3),
            'path_efficiency': rounded(self.path_efficiency, 4),
            'mean_curvature': rounded(self.mean_curvature, 4),
            'max_curvature': rounded(self.max_curvature, 4),
            'jerk_metric': rounded(self.jerk_metric, 4),
            'mean_localization_error_m': rounded(self.mean_localization_error, 4),
            'max_localization_error_m': rounded(self.max_localization_error, 4),
            'localization_rmse_m': rounded(self.localization_rmse, 4),
            'rpe_trans_rmse_m': rounded(self.rpe_trans_rmse, 4),
            'rpe_rot_rmse_rad': rounded(self.rpe_rot_rmse, 4),
            'min_obstacle_clearance_m': rounded(self.min_obstacle_clearance, 4),
            'collision_count': self.collision_count,
        }


def compute_path_length(poses: List[PoseStamped]) -> float:
    """Total Euclidean path length through a sequence of poses."""
    if len(poses) < 2:
        return 0.0
    length = 0.0
    for i in range(1, len(poses)):
        dx = poses[i].x - poses[i - 1].x
        dy = poses[i].y - poses[i - 1].y
        length += math.hypot(dx, dy)
    return length


def compute_path_efficiency(actual_length: float, start: PoseStamped,
                            goal: PoseStamped) -> float:
    """Ratio of straight-line distance to actual path length."""
    optimal = math.hypot(goal.x - start.x, goal.y - start.y)
    if actual_length < 1e-6:
        return 0.0
    return min(optimal / actual_length, 1.0)


def compute_curvature(poses: List[PoseStamped]) -> Tuple[float, float]:
    """Mean and max curvature from heading changes per unit distance."""
    if len(poses) < 3:
        return 0.0, 0.0
    curvatures = []
    for i in range(1, len(poses) - 1):
        dx1 = poses[i].x - poses[i - 1].x
        dy1 = poses[i].y - poses[i - 1].y
        dx2 = poses[i + 1].x - poses[i].x
        dy2 = poses[i + 1].y - poses[i].y
        ds1 = math.hypot(dx1, dy1)
        ds2 = math.hypot(dx2, dy2)
        if ds1 < 1e-6 or ds2 < 1e-6:
            continue
        heading1 = math.atan2(dy1, dx1)
        heading2 = math.atan2(dy2, dx2)
        dtheta = abs(math.atan2(math.sin(heading2 - heading1),
                                math.cos(heading2 - heading1)))
        ds = (ds1 + ds2) / 2.0
        curvatures.append(dtheta / ds)
    if not curvatures:
        return 0.0, 0.0
    return float(np.mean(curvatures)), float(np.max(curvatures))


def _validate_streams(*streams):
    for poses in streams:
        previous = None
        for pose in poses:
            if not all(math.isfinite(v) for v in (pose.stamp, pose.x, pose.y, pose.yaw)):
                raise ValueError("nonfinite_pose")
            if pose.stamp < 0 or (previous is not None and pose.stamp <= previous):
                raise ValueError("invalid_timestamps")
            previous = pose.stamp
    # Default frame 'common' is for already aligned offline arrays only.
    frames = {p.frame_id for stream in streams for p in stream}
    if frames and (len(frames) != 1 or not all(frames)):
        raise ValueError("incompatible_frames")


def _aligned_pairs(estimated, ground_truth, max_gap_s=0.1):
    """Return one entry per estimate. None preserves an unpaired timestamp."""
    if not math.isfinite(max_gap_s) or max_gap_s <= 0:
        raise ValueError("invalid_gap")
    _validate_streams(estimated, ground_truth)
    stamps = [p.stamp for p in ground_truth]
    pairs = []
    for est in estimated:
        i = bisect_left(stamps, est.stamp)
        if i < len(stamps) and stamps[i] == est.stamp:
            pairs.append((est, ground_truth[i]))
        elif 0 < i < len(stamps) and stamps[i] - stamps[i-1] <= max_gap_s + 1e-12:
            a, b = ground_truth[i-1], ground_truth[i]
            w = (est.stamp - a.stamp) / (b.stamp - a.stamp)
            angle = math.atan2(math.sin(b.yaw - a.yaw), math.cos(b.yaw - a.yaw))
            gt = PoseStamped(a.x + w*(b.x-a.x), a.y + w*(b.y-a.y),
                             a.yaw + w*angle, est.stamp, est.frame_id)
            pairs.append((est, gt))
        else:
            pairs.append(None)
    return pairs


def _position_stats(pairs):
    errors = [math.hypot(est.x - gt.x, est.y - gt.y)
              for est, gt in (p for p in pairs if p is not None)]
    if not errors:
        return None, None, None
    return float(np.mean(errors)), max(errors), math.hypot(*errors) / math.sqrt(len(errors))


def compute_localization_error(estimated, ground_truth, *, max_gap_s=0.1):
    """Sample mean, max and RMSE, or three None values without temporal overlap."""
    return _position_stats(_aligned_pairs(estimated, ground_truth, max_gap_s))


def compute_jerk(poses: List[PoseStamped]) -> float:
    """Jerk metric: mean rate of acceleration change along the path."""
    if len(poses) < 4:
        return 0.0
    velocities = []
    for i in range(1, len(poses)):
        dt = poses[i].stamp - poses[i - 1].stamp
        if dt < 1e-6:
            continue
        ds = math.hypot(poses[i].x - poses[i - 1].x,
                        poses[i].y - poses[i - 1].y)
        velocities.append((ds / dt, poses[i].stamp))

    if len(velocities) < 3:
        return 0.0

    accels = []
    for i in range(1, len(velocities)):
        dt = velocities[i][1] - velocities[i - 1][1]
        if dt < 1e-6:
            continue
        accels.append(((velocities[i][0] - velocities[i - 1][0]) / dt,
                       velocities[i][1]))

    if len(accels) < 2:
        return 0.0

    jerks = []
    for i in range(1, len(accels)):
        dt = accels[i][1] - accels[i - 1][1]
        if dt < 1e-6:
            continue
        jerks.append(abs(accels[i][0] - accels[i - 1][0]) / dt)

    return float(np.mean(jerks)) if jerks else 0.0


def _local_displacement(a, b):
    dx, dy = b.x - a.x, b.y - a.y
    c, s = math.cos(a.yaw), math.sin(a.yaw)
    return c*dx + s*dy, -s*dx + c*dy, b.yaw - a.yaw


def _relative_stats(pairs, delta_steps):
    if type(delta_steps) is not int or delta_steps < 1:
        raise ValueError("delta_steps must be a positive integer")
    trans, rot = [], []
    last_missing = -1
    for i, pair in enumerate(pairs):
        if pair is None:
            last_missing = i
            continue
        j = i - delta_steps
        if j <= last_missing:
            continue
        e0, g0 = pairs[j]
        e1, g1 = pair
        ex, ey, ea = _local_displacement(e0, e1)
        gx, gy, ga = _local_displacement(g0, g1)
        # The final inverse ground-truth rotation preserves the vector norm.
        trans.append(math.hypot(ex-gx, ey-gy))
        rot.append(abs(math.atan2(math.sin(ea-ga), math.cos(ea-ga))))
    if not trans:
        return (None, None, None, None), 0
    n = len(trans)
    stats = (float(np.mean(trans)), math.hypot(*trans)/math.sqrt(n),
             float(np.mean(rot)), math.hypot(*rot)/math.sqrt(n))
    return stats, n


def compute_relative_pose_error(estimated, ground_truth, delta_steps=1, *, max_gap_s=0.1):
    """SE(2) relative translation and angle mean/RMSE on paired estimate steps.

    Interpolate truth at the estimate stamps. Never compress out a missing
    estimate/truth pair to form a longer interval. Return None without intervals.
    """
    pairs = _aligned_pairs(estimated, ground_truth, max_gap_s)
    return _relative_stats(pairs, delta_steps)[0]


def evaluate_navigation(
    path: List[PoseStamped],
    ground_truth: List[PoseStamped],
    goal: PoseStamped,
    xy_tolerance: float = 0.25,
    yaw_tolerance: float = 0.30,
) -> NavigationMetrics:
    """Compute full navigation benchmark from recorded poses."""
    metrics = NavigationMetrics()

    if not path:
        return metrics

    metrics.estimate_count = len(path)
    try:
        _validate_streams(path)
    except ValueError as error:
        metrics.localization_status = str(error)
        return metrics
    start = path[0]
    end = path[-1]

    metrics.time_to_goal = end.stamp - start.stamp
    metrics.path_length = compute_path_length(path)
    # Nav2 goals are in map. Wheel odometry may be in an unrelated frame.
    if goal.frame_id == start.frame_id:
        metrics.goal_xy_error = math.hypot(end.x - goal.x, end.y - goal.y)
        metrics.goal_yaw_error = abs(math.atan2(
            math.sin(end.yaw - goal.yaw), math.cos(end.yaw - goal.yaw)))
        metrics.goal_reached = (metrics.goal_xy_error <= xy_tolerance and
                                metrics.goal_yaw_error <= yaw_tolerance)
        metrics.optimal_distance = math.hypot(goal.x - start.x, goal.y - start.y)
        if len(path) > 1:
            metrics.path_efficiency = compute_path_efficiency(
                metrics.path_length, start, goal)

    # Smoothness
    metrics.mean_curvature, metrics.max_curvature = compute_curvature(path)
    metrics.jerk_metric = compute_jerk(path)

    # A missing or unusable comparison must not look like perfect localization.
    if not ground_truth:
        metrics.localization_status = "no_truth"
        return metrics
    try:
        pairs = _aligned_pairs(path, ground_truth)
    except ValueError as error:
        metrics.localization_status = str(error)
        return metrics
    metrics.localization_pairs = sum(pair is not None for pair in pairs)
    if not metrics.localization_pairs:
        metrics.localization_status = "no_valid_pairs"
        return metrics
    metrics.localization_status = "paired" if metrics.localization_pairs == len(path) else "partial"
    (metrics.mean_localization_error, metrics.max_localization_error,
     metrics.localization_rmse) = _position_stats(pairs)
    relative, metrics.rpe_intervals = _relative_stats(pairs, 1)
    _, metrics.rpe_trans_rmse, _, metrics.rpe_rot_rmse = relative
    return metrics
