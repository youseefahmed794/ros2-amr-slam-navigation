"""Portable navigation validation CLI; execution requires an explicit flag."""

import argparse
import uuid

from .runtime_validation import CASES, make_plan, new_run_directory, write_json


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=(
            "Create a navigation validation plan. "
            "Default: plan only. --execute-simulation starts ROS and Gazebo; "
            "requires a sourced installation and working sensor rendering."
        )
    )
    parser.add_argument("--case", choices=tuple(CASES), default="straight")
    parser.add_argument("--output", required=True)
    parser.add_argument("--domain-id", type=int, default=219)
    parser.add_argument("--startup-seconds", type=float, default=75.0)
    parser.add_argument("--goal-timeout", type=float, default=60.0)
    parser.add_argument("--execute-simulation", action="store_true")
    parser.add_argument("--nvidia-offload", action="store_true")
    args = parser.parse_args(argv)

    plan = make_plan(
        args.case,
        args.domain_id,
        "amr-validation-" + uuid.uuid4().hex,
        args.startup_seconds,
        args.goal_timeout,
    )
    output = new_run_directory(args.output)
    write_json(output / "plan.json", plan)
    if args.execute_simulation:
        from .runtime_execution import execute
        return execute(plan, output, args.nvidia_offload)
    write_json(output / "result.json", {
        "plan_only": True,
        "simulation_executed": False,
        "runtime_validation_performed": False,
    })
    print("EVIDENCE_DIRECTORY:", output, flush=True)
    print("PLAN_ONLY_NO_SIMULATION_EXECUTED", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
