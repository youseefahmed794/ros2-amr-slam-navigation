# Navigation Verification Guide

## 1. Offline Unit & Configuration Tests

With ROS 2 Jazzy sourced from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
pytest test/ -v
```

- **Recorded 2026-12-09:** 32 passed in 22.17 s across all 6 test modules (`test_benchmarks.py`, `test_config.py`, `test_robot_support.py`, `test_runtime_processes.py`, `test_runtime_validation.py`, `test_waypoint_logic.py`).
- **Recorded 2026-12-31 (merged main):** [GitHub Actions run 52986341086](https://github.com/youseefahmed794/ros2-amr-slam-navigation/actions/runs/52986341086), commit `eff1e3fd2a4b72fff9c2996d3e740a1ba157c33e`: 45 standalone pytest tests passed, `colcon build` succeeded, all 6 CTest targets passed, and `colcon test-result` reported 39 entries, 0 errors/failures/skips. Counts overlap and are not independent totals.
- **Recorded 2026-12-31 (post-PR23 main):** [GitHub Actions run 53041378410](https://github.com/youseefahmed794/ros2-amr-slam-navigation/actions/runs/53041378410), commit `55165b4a19d1ed4853da3a8f09b579d00e6cc53a`: 156 standalone pytest tests passed, one skipped; `colcon build` succeeded; all 6 CTest targets passed; 39 colcon result entries, 0 errors/failures/skips. Counts overlap and are not independent totals.
- Regular `CI` runs offline pytest, `colcon build`, and `colcon test`; it does not launch Gazebo or RViz. Separate, branch-restricted stationary diagnostic workflows use simulated Jazzy/Gazebo under the evidence boundaries below. Archived endpoint tests reproduce saved numerical evidence only.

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

## 7. Stationary read-only simulation evidence

Merged [PR #23](https://github.com/youseefahmed794/ros2-amr-slam-navigation/pull/23) extracts test-only, read-only evidence from draft PR #22. The exact tested head `d9de60b12c8c04c26c3f9416c922bc9ab9faea1e` and the post-merge commit `55165b4a19d1ed4853da3a8f09b579d00e6cc53a` have the same change set relative to their common base; only test and workflow files changed. The installed runtime observer, production configuration and launch files are unchanged. PR #22 remains a draft; cancellation and moving-goal integration are outside this evidence.

| Recorded check | Result | Scope |
| --- | --- | --- |
| [Read-only diagnostic](https://github.com/youseefahmed794/ros2-amr-slam-navigation/actions/runs/53030584023) | 2/2 fixed independent trials passed | Both stationary read-only observers reported current lifecycle and source/receipt evidence; independent ground truth remained stationary. |
| [Stationary baseline](https://github.com/youseefahmed794/ros2-amr-slam-navigation/actions/runs/53030583927) | 2/2 fixed independent trials passed | Original strict stationary readiness checks and explicitly requested no-motion localization updates. |
| [Post-merge regular CI](https://github.com/youseefahmed794/ros2-amr-slam-navigation/actions/runs/53041378410) | 156 passed, 1 skipped; 39 colcon result entries; 6/6 CTest | Offline software verification and ROS 2 build; not a fresh Gazebo run. |

The fixed trials use isolated, staged simulation copies with the motion bridge removed. No action client or goal is created by the extracted observer, no nonzero command or movement was observed, and owned process groups were cleaned up. The moving gate deliberately remained false. The two no-motion updates are explicitly requested; responsiveness to those requests is not proof of continuous passive localization. See [read-only evidence protocol](../test/stationary_ci/READ_ONLY_EVIDENCE.md) for the extraction boundary. Earlier failed and experimental runs remain recorded in their original pull requests and logs.

These outcomes establish bounded stationary evidence only. They do not establish navigation performance, real cancellation, moving-goal behavior, barrier compliance, safety certification, hardware transfer or production readiness.
