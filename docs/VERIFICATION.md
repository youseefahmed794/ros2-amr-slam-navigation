# Navigation Verification Guide

## 1. Offline Unit & Configuration Tests

With ROS 2 Jazzy sourced from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
pytest test/ -v
```

- **Recorded 2026-12-09:** 32 passed in 22.17 s across all 6 test modules (`test_benchmarks.py`, `test_config.py`, `test_robot_support.py`, `test_runtime_processes.py`, `test_runtime_validation.py`, `test_waypoint_logic.py`).
- **Recorded 2026-12-31 (merged main):** [GitHub Actions run 52986341086](https://github.com/youseefahmed794/ros2-amr-slam-navigation/actions/runs/52986341086), commit `eff1e3fd2a4b72fff9c2996d3e740a1ba157c33e`: 45 standalone pytest tests passed, `colcon build` succeeded, all 6 CTest targets passed, and `colcon test-result` reported 39 entries, 0 errors/failures/skips. Counts overlap and are not independent totals.
- **Latest merged main (2026-12-31):** [run 53011693300](https://github.com/youseefahmed794/ros2-amr-slam-navigation/actions/runs/53011693300) at `e02ff07e3f02c97d36f62d73e12d4abb44d4c5d7`: 95 pytest tests, successful colcon build, six CTest targets, 39 colcon-reported entries with zero errors/failures/skips. These counts overlap.
- The ordinary GitHub Actions CI runs pytest, colcon build and colcon test without launching Gazebo/RViz. The separate [stationary diagnostic workflow](../test/stationary_ci/README.md) does launch isolated headless Gazebo with all ROS-to-Gazebo actuation channels removed. Both exact pre-merge PR18 stationary trials [passed](https://github.com/youseefahmed794/ros2-amr-slam-navigation/actions/runs/53010519127); no navigation goal or hardware run occurred. Archived endpoint tests reproduce saved numerical evidence only.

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

## 6. Read-only audit of the original three endpoint records

The following check reads the four files in
[`runtime_validation_2026_11_22/`](runtime_validation_2026_11_22/) and prints an
audit to standard output. No ROS installation, Gazebo instance, control
messages, robot, or hardware is used.

```bash
python3 -B scripts/audit_archived_endpoints.py
python3 -B -m unittest discover -s test -p 'test_archived_endpoints.py' -v
```

The script verifies the frozen SHA-256 hashes, one unique summary row for each
of the three observations, the recorded terminal status and pre-goal readiness
fields, and agreement between the saved endpoint and observation records.
It then independently recomputes the position error, wrapped absolute yaw
error and planar displacement from the saved poses with an absolute tolerance
of `1e-12`. Its results are **the original endpoint arithmetic**, not a new
simulation.

| Archived case | Position error (m) | Yaw error (rad) |
| --- | ---: | ---: |
| straight | 0.19388 | 0.00071 |
| positive_turn | 0.18854 | 0.08117 |
| negative_turn | 0.19172 | 0.14610 |

The source baseline recorded in the archive is
[`a2a4f3e`](https://github.com/youseefahmed794/ros2-amr-slam-navigation/commit/a2a4f3eadf8e0be43917740fe8c0a515194f7f42);
the summary also lists six changed source files. This is not a proof that the
published baseline commit alone recreates those runs. The archive does not
establish independent coordinate-frame alignment, timestamp pairing or complete
trajectory data. Three distinct recorded endpoints are not a statistical
success rate, obstacle-avoidance benchmark, localization RMSE, or hardware
validation.

The separate [December simulation video release](https://github.com/youseefahmed794/ros2-amr-slam-navigation/releases/tag/demo-cloud-simulation-2026-12)
identifies a different source snapshot
[`924bbad`](https://github.com/youseefahmed794/ros2-amr-slam-navigation/tree/924bbadf205c5a2c0dcde3cb5211ed55833707f0)
and reports a single-run 0.113 m goal offset. The three-case arithmetic above
does **not** reproduce that separate video metric. The original video and
archive are unchanged by this audit.

This new audit complements, rather than replaces, the runtime-validation guide
and its retained development attempts.
