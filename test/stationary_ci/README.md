# Stationary Warehouse readiness diagnostic (simulation only)

This bounded ROS 2 Jazzy / Gazebo Harmonic CI diagnostic exercises initial localization, startup lifecycle states and current no-motion update observation without publishing a navigation goal or enabling actuation. It is an observer/test harness, not a production configuration or safety certification. The staged copy removes all ROS-to-Gazebo bridge channels and uses local-only discovery and uniquely named simulation partitions. No physical robot or navigation trajectory was validated.

## Repeatable checks

The `Warehouse Stationary Diagnostic` workflow runs two independent disposable containers with 8 s deferral for three read-only navigation lifecycle clients (planner, controller, BT navigator). AMCL and map-server observation are not deferred. It runs 50 focused tests (12 positive prior, 16 freshness, 8 lifecycle, 14 bounded polling) including the native ROS serialization contracts, then the stationary diagnostic. It is limited to same-repository PRs touching the diagnostic, or manual dispatch from main when available. The other main CI workflow remains unchanged.

After a stationary five-second passive hold, if continuous freshness was not observed, the observer permits at most two explicitly requested no-motion epochs. Each request is scheduled 10–30 ms after the most recent distinct observed scan, provided the previous scan interval is 80–120 ms; if no suitable opportunity appears within two wall seconds the attempt fails without sending. This is a timing heuristic for the nominal 10 Hz scan, not causal synchronization. A response alone is insufficient: source timestamps must strictly advance beyond the request and prior pose, receipt and source freshness must pass, and scan progress, endpoint identity, TF, stationary and all original readiness checks must hold. No retry of an unsuccessful epoch, timestamp relabeling or movement is allowed. The original four-wall-second epoch bound and two-request budget remain intact. The test stops on gate loss and checks owned-process cleanup. It does not change AMCL, Nav2, motion commands, production launch or configuration.

## Recorded development evidence (historical; not evidence from the clean-branch rerun)

All rows refer to isolated stationary simulations; no motion goals, hardware, periodic localization guarantee or navigation success is inferred.

| Run | Result |
| --- | --- |
| [PR14](https://github.com/youseefahmed794/ros2-amr-slam-navigation/actions/runs/52997228170) | 8/10 original startup gates. Localization and stationary drift passed; navigation startup and action graph did not. |
| [PR15](https://github.com/youseefahmed794/ros2-amr-slam-navigation/actions/runs/52998846459) | One 8 s deferral run, 10/10 readiness and two successful explicitly requested updates. |
| [PR16 first A/B](https://github.com/youseefahmed794/ros2-amr-slam-navigation/actions/runs/53000273622) | Four pre-runtime isolation-name failures. 47/47 native tests in each. No simulation result. |
| [PR16 corrected A/B](https://github.com/youseefahmed794/ros2-amr-slam-navigation/actions/runs/53005430461) | A immediate: 9/10 and 8/10 startup; B 8 s deferral: 10/10 both. B1 full success; B2 request and pose both 12.300 s, so strict epoch gate rejected equality despite an acknowledgement and new valid pose. All four 47/47 tests; zero observed nonzero velocity and successful cleanup. |
| [PR17 phase timing](https://github.com/youseefahmed794/ros2-amr-slam-navigation/actions/runs/53008987711) | Both 50/50 and 10/10; 4/4 bounded requested epochs accepted (request phase 10–12 ms, observed scan interval 100 ms, pose source age 9–12 ms). 780 and 765 ground-truth samples, maximum drift 1.620e-12 m each; zero observed nonzero velocity and successful cleanup. Passive hold: 50 new scans, no new pose in each; requested updates are not continuously observed passive freshness. |

The clean PR contains byte-identical diagnostic Python files from PR17 head `e7c9b155fba0601c860dfd6abc93bedb12d0ce53`; it replaces multiple experimental workflow definitions with one scoped workflow. Prior branches and all original outcomes remain available. New two-replicate CI results must be evaluated independently; no selective retry or statistical/causal proof is claimed. Nav2 Jazzy AMCL stamps the pose from the source laser scan; see the [upstream implementation](https://api.nav2.org/nav2-jazzy/html/amcl__node_8cpp_source.html).

## Clean-branch acceptance criteria

Retain both results, successful or failed. Each must pass all 50 tests, the original startup/prior and stationary checks, strict freshness after any bounded requested epochs, no motion and cleanup. If a run fails, report exact failure, do not rerun or change thresholds to obtain a pass. This diagnostic does not establish full navigation reliability; moving simulation requires separate, scoped evaluation.
