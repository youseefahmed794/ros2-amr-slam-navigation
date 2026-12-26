# Navigation Verification Guide

## 1. Offline Unit & Configuration Tests

With ROS 2 Jazzy sourced from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
pytest test/ -v
```

- **Recorded 2026-12-09:** 32 passed in 22.17 s across all 6 test modules (`test_benchmarks.py`, `test_config.py`, `test_robot_support.py`, `test_runtime_processes.py`, `test_runtime_validation.py`, `test_waypoint_logic.py`).
- GitHub Actions CI runs the offline pytest suite, `colcon build --symlink-install`, and `colcon test`; it does not launch Gazebo or RViz.

## 2. Build and Plan-Only CLI Check

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select amr_slam_navigation
source install/setup.bash
ros2 run amr_slam_navigation run_runtime_validation.py --case straight --output ./straight-plan
```

This writes a validation plan (`plan.json`) to `./straight-plan` without starting Gazebo or sending navigation commands.

## 3. Simulated Goal Runs

See [docs/RUNTIME_VALIDATION.md](RUNTIME_VALIDATION.md) for the exact `straight`, `positive_turn`, and `negative_turn` runtime commands, thresholds, and retained JSON evidence (`docs/runtime_validation_suite/results.json`).

- Each of the three predefined cases has one recorded successful goal run.
- Two readiness failures were retained (straight at 75 s startup and an initial negative-turn attempt at 150 s startup); neither sent a goal.
- These runs are development checks, not a statistical success-rate benchmark.

## 4. RViz Retained-Map Delivery (`fix(rviz): receive retained map for late subscribers`)

- **Configuration:** In [rviz/navigation.rviz](../rviz/navigation.rviz), the `Global Map` display explicitly sets `Reliability Policy: Reliable`, `Durability Policy: Transient Local`, `History Policy: Keep Last`, and `Depth: 1` (background in [docs/RVIZ_MAP_QOS.md](RVIZ_MAP_QOS.md)).
- **Live visual check:** Launch `ros2 launch amr_slam_navigation navigation.launch.py gui:=true rviz:=true` on a graphical host and confirm the 620 x 420 occupancy grid renders instead of `"No map received"`.
- **Endpoint verification:** Running `ros2 topic info /map --verbose` should show the `rviz` subscription durability as `TRANSIENT_LOCAL`.
- **Status:** Offline configuration tests pass; the live visual check with the updated RViz profile is still pending.

## 5. What These Checks Do Not Establish

- Physical hardware transfer or wheel-parameter calibration on a real robot.
- Full-trajectory RMSE, general dynamic obstacle avoidance, or recovery robustness.
- Startup reliability guarantees across arbitrary host loads or cold caches.
- Production readiness.
