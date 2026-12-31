# Portable simulation runtime validation

The installed CLI supports three predefined cases: straight, positive_turn,
and negative_turn. By default it creates a plan without starting simulation.

Prerequisites: a sourced ROS 2 Jazzy installation and this package's built
installation, Gazebo Harmonic and Nav2 dependencies, and working GPU sensor
rendering. The tested host had a desktop X11 session. Display-free operation
has not been verified.

Plan only:

    ros2 run amr_slam_navigation run_runtime_validation.py --case straight --output ./straight-plan

Execute one isolated simulated navigation goal:

    ros2 run amr_slam_navigation run_runtime_validation.py --case straight --output ./straight-run --domain-id 219 --startup-seconds 150 --goal-timeout 60 --nvidia-offload --execute-simulation

Output directories must not already exist. Choose an unused ROS domain.
The runner checks for existing nodes before launch, creates a unique Gazebo
partition, and stops its owned process groups after completion or failure.
The domain preflight is an observation, not an exclusive reservation;
do not start other applications in that domain during the run.

The CLI default startup interval remains 75 seconds. The documented command
explicitly uses 150 seconds: one measured cold startup needed about 80.2 seconds
before all sensor streams were available. A 75-second attempt failed readiness
and sent no goal. A separate sensor diagnostic observed ten seconds of stable
streams and recorded Gazebo in nvidia-smi using 76 MiB. The CLI flag requests
NVIDIA offload; it does not itself prove GPU use.

Validation completed for this checkpoint:
- 32 unique Python tests passed across six pytest groups.
- A build without symlink-install and installed CLI plan-only checks passed.
- Installed straight, positive-turn, and negative-turn goal runs passed
  readiness, endpoint thresholds, physical stop, and owned-process cleanup.
- The evidence retains a straight startup failure at 75 seconds and an initial
  negative-turn readiness failure at 150 seconds. Neither sent a goal.
- A later negative-turn attempt using the same declared plan passed.
  A 150-second startup interval is therefore not a startup reliability guarantee.

The original straight excerpt remains in runtime_validation_suite/straight.json.
The combined successful and failed attempt excerpts are in
runtime_validation_suite/results.json, with hashes of the full source evidence.

Each case has one recorded successful goal run. The five recorded development
attempts include two readiness failures; they are not an independent statistical
success-rate benchmark. These checks do not validate hardware, trajectory RMSE,
or general obstacle avoidance. Earlier experiments are separate evidence.

For the turning cases, use fresh output directories:

    ros2 run amr_slam_navigation run_runtime_validation.py --case positive_turn --output ./positive-turn-run --domain-id 219 --startup-seconds 150 --goal-timeout 60 --nvidia-offload --execute-simulation

    ros2 run amr_slam_navigation run_runtime_validation.py --case negative_turn --output ./negative-turn-run --domain-id 219 --startup-seconds 150 --goal-timeout 60 --nvidia-offload --execute-simulation

Outputs include plan.json, observation.json, result.json, launch.log,
observer.log, and domain-preflight.log. Runtime failure returns a nonzero
exit code. Inspect the evidence before rerunning; retain failed runs.

The supervisor and tests cover process-group cleanup, unrelated-process
preservation, and signal escalation. They do not guarantee cleanup of
descendants that deliberately leave their process group.

GitHub CI runs offline tests and builds. It does not run the Gazebo scenario.
