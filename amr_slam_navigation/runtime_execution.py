"""Own and supervise the processes of one simulated validation run."""

import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

from .runtime_validation import write_json


def group_exists(pgid):
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False


def stop_group(process):
    for sig, seconds in (
        (signal.SIGINT, 10.0),
        (signal.SIGTERM, 5.0),
        (signal.SIGKILL, 3.0),
    ):
        process.poll()
        if not group_exists(process.pid):
            return True
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            pass
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            process.poll()
            if not group_exists(process.pid):
                return True
            time.sleep(0.1)
    process.poll()
    return not group_exists(process.pid)


def check_domain():
    import rclpy
    rclpy.init(args=[])
    node = rclpy.create_node("runtime_domain_preflight")
    try:
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            own = (node.get_name(), node.get_namespace())
            others = [
                pair for pair in node.get_node_names_and_namespaces()
                if tuple(pair) != own
            ]
            if others:
                raise RuntimeError("ROS domain already contains nodes: " + repr(others))
            for topic in ("/clock", "/cmd_vel", "/ground_truth"):
                if node.get_publishers_info_by_topic(topic):
                    raise RuntimeError("ROS domain already has publishers: " + topic)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def execute(plan, output, nvidia=False):
    processes = []
    streams = []
    report = {
        "passed": False,
        "simulation_executed": False,
        "nvidia_offload_requested": bool(nvidia),
        "nvidia_use_verified": False,
    }
    interrupted = False
    try:
        if os.name != "posix" or shutil.which("ros2") is None:
            raise RuntimeError("Source a ROS installation on a POSIX host first")
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory("amr_slam_navigation"))
        report["installed_package_share"] = str(share)
        if not (share / "launch/navigation.launch.py").is_file():
            raise RuntimeError("Installed navigation launch file is missing")

        env = os.environ.copy()
        env.update(
            ROS_DOMAIN_ID=str(plan["ros_domain_id"]),
            GZ_PARTITION=plan["gz_partition"],
            ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
            ROS_LOG_DIR=str(output / "ros-logs"),
            PYTHONDONTWRITEBYTECODE="1",
        )
        env.pop("ROS_LOCALHOST_ONLY", None)
        if nvidia:
            env.update(
                __NV_PRIME_RENDER_OFFLOAD="1",
                __GLX_VENDOR_LIBRARY_NAME="nvidia",
            )
        prefix = [
            sys.executable, "-B", "-m",
            "amr_slam_navigation.runtime_execution",
        ]
        preflight = subprocess.run(
            prefix + ["check-domain"], env=env,
            capture_output=True, text=True, timeout=15,
        )
        (output / "domain-preflight.log").write_text(
            preflight.stdout + preflight.stderr
        )
        if preflight.returncode != 0:
            raise RuntimeError("Domain preflight failed; inspect domain-preflight.log")

        launch_log = (output / "launch.log").open("xb")
        streams.append(launch_log)
        launch = subprocess.Popen(
            [
                "ros2", "launch", "amr_slam_navigation",
                "navigation.launch.py", "gui:=false", "rviz:=false",
            ],
            env=env, stdout=launch_log, stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        processes.append(launch)
        report["simulation_executed"] = True

        observer_log = (output / "observer.log").open("xb")
        streams.append(observer_log)
        worker = subprocess.Popen(
            prefix + [
                "probe", str(output / "plan.json"),
                str(output / "observation.json"),
            ],
            env=env, stdout=observer_log, stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        processes.append(worker)
        deadline = (
            time.monotonic() + plan["startup_seconds"]
            + plan["goal_timeout_seconds"] + 40.0
        )
        while worker.poll() is None:
            if launch.poll() is not None:
                raise RuntimeError("Simulation launcher exited before observer")
            if time.monotonic() >= deadline:
                raise RuntimeError("Observer exceeded overall wall-clock deadline")
            time.sleep(0.1)

        report["observer_exit_code"] = worker.returncode
        observation = json.loads((output / "observation.json").read_text())
        report["passed"] = bool(
            worker.returncode == 0
            and observation.get("readiness_all_checks_passed") is True
            and observation.get("navigation_result", {}).get("passed") is True
        )
    except KeyboardInterrupt:
        interrupted = True
        report["error"] = "Interrupted by user"
        report["passed"] = False
    except Exception as exc:
        report["error"] = str(exc)
        report["passed"] = False
    finally:
        cleanup = []
        for process in reversed(processes):
            cleanup.append({
                "pgid": process.pid,
                "group_stopped": stop_group(process),
            })
        for stream in streams:
            stream.close()
        report["owned_process_cleanup"] = cleanup
        report["cleanup_passed"] = all(x["group_stopped"] for x in cleanup)
        report["passed"] = report["passed"] and report["cleanup_passed"]
        write_json(output / "result.json", report)
        print(json.dumps(report, indent=2), flush=True)
    return 130 if interrupted else (0 if report["passed"] else 1)


def main():
    arguments = sys.argv[1:]
    if arguments == ["check-domain"]:
        check_domain()
        return 0
    if len(arguments) == 3 and arguments[0] == "probe":
        from .runtime_observer import probe
        plan = json.loads(Path(arguments[1]).read_text())
        if os.environ.get("ROS_DOMAIN_ID") != str(plan["ros_domain_id"]):
            raise RuntimeError("Worker domain differs from plan")
        if os.environ.get("GZ_PARTITION") != plan["gz_partition"]:
            raise RuntimeError("Worker partition differs from plan")
        return 0 if probe(arguments[2], plan) else 1
    raise SystemExit("Invalid internal execution arguments")


if __name__ == "__main__":
    raise SystemExit(main())
