"""Exercise real process cleanup without ROS or Gazebo."""

import os
from pathlib import Path
import select
import signal
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from amr_slam_navigation.runtime_execution import group_exists, stop_group


def start(code):
    return subprocess.Popen(
        [sys.executable, "-B", "-c", code],
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        text=True,
        start_new_session=True,
    )


def ready(process):
    readable, _, _ = select.select([process.stdout], [], [], 5.0)
    assert readable, "Child did not become ready"
    assert process.stdout.readline().strip() == "READY"


def emergency_cleanup(process):
    try:
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    process.wait(timeout=5)
    process.stdout.close()


def test_cleanup_stops_parent_and_child_but_preserves_unrelated_group():
    parent = start("""
import signal
import subprocess
import sys
import time

def interrupted(signum, frame):
    raise SystemExit(0)

signal.signal(signal.SIGINT, interrupted)
child = subprocess.Popen(
    [sys.executable, "-B", "-c", "import time; time.sleep(60)"],
    stdout=subprocess.DEVNULL,
    stderr=subprocess.DEVNULL,
)
try:
    print("READY", flush=True)
    time.sleep(60)
finally:
    if child.poll() is None:
        child.terminate()
    child.wait(timeout=3)
""")
    unrelated = start(
        "import time; print('READY', flush=True); time.sleep(60)"
    )
    try:
        ready(parent)
        ready(unrelated)
        assert stop_group(parent)
        assert parent.poll() is not None
        assert not group_exists(parent.pid)
        assert unrelated.poll() is None
        assert group_exists(unrelated.pid)
        assert stop_group(parent), "Repeated cleanup must be harmless"
    finally:
        emergency_cleanup(parent)
        emergency_cleanup(unrelated)


def test_cleanup_escalates_when_child_ignores_interrupt_and_terminate():
    process = start("""
import signal
import time
signal.signal(signal.SIGINT, signal.SIG_IGN)
signal.signal(signal.SIGTERM, signal.SIG_IGN)
print("READY", flush=True)
time.sleep(60)
""")
    try:
        ready(process)
        assert stop_group(process)
        assert process.poll() == -signal.SIGKILL
        assert not group_exists(process.pid)
    finally:
        emergency_cleanup(process)
