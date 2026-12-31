"""Read-only synthetic telemetry replay. No rclpy, ROS publish, action, or actuator API."""
from __future__ import annotations
from dataclasses import dataclass
import argparse
import json
from math import atan2, hypot, isfinite, sqrt
from pathlib import Path

NS = 1_000_000_000
TOPICS = {
    "/amcl_pose": ("geometry_msgs/msg/PoseWithCovarianceStamped", "map"),
    "/odometry/filtered": ("nav_msgs/msg/Odometry", "odom"),
}


def finite_number(v):
    try:
        return type(v) in (int, float) and isfinite(v)
    except OverflowError:
        return False


def positive_stamp(v):
    return type(v) is int and v > 0


@dataclass(frozen=True)
class ReplayPolicy:
    source_age_ns: int = 300_000_000
    receipt_age_ns: int = 300_000_000
    clock_stall_ns: int = 250_000_000
    max_xy_variance_m2: float = 0.25
    max_yaw_variance_rad2: float = 0.25
    norm_tolerance: float = 1e-3

    def __post_init__(self):
        if any(not positive_stamp(v) for v in (self.source_age_ns, self.receipt_age_ns, self.clock_stall_ns)):
            raise ValueError("invalid time limits")
        if any(not finite_number(v) or v <= 0 for v in (self.max_xy_variance_m2, self.max_yaw_variance_rad2, self.norm_tolerance)):
            raise ValueError("invalid pose limits")


def decode_pose(data: dict, topic: str, policy: ReplayPolicy) -> tuple[dict | None, str]:
    """Validate explicit message skeleton and planar pose/covariance only."""
    schema, frame = TOPICS[topic]
    if data.get("message_type") != schema:
        return None, "message_type_mismatch"
    if data.get("frame_id") != frame:
        return None, "frame_mismatch"
    if topic == "/odometry/filtered" and data.get("child_frame_id") != "base_link":
        return None, "child_frame_mismatch"
    pos, quat, cov = data.get("position"), data.get("quaternion"), data.get("covariance")
    if not isinstance(pos, list) or len(pos) != 3 or not all(finite_number(v) for v in pos):
        return None, "invalid_position"
    if not isinstance(quat, list) or len(quat) != 4 or not all(finite_number(v) for v in quat):
        return None, "invalid_quaternion"
    norm = sqrt(sum(v*v for v in quat))
    if not isfinite(norm) or abs(norm - 1.0) > policy.norm_tolerance:
        return None, "quaternion_not_unit"
    x, y, z, w = (v/norm for v in quat)
    yaw = atan2(2*(w*z + x*y), 1-2*(y*y+z*z))
    if not isinstance(cov, list) or len(cov) != 36 or not all(finite_number(v) for v in cov):
        return None, "invalid_covariance"
    # Validate only the reported planar XY block + yaw variance. A full six-axis
    # PSD/correlation review is not claimed by this adapter.
    xx, xy, yx, yy, yaw_var = cov[0], cov[1], cov[6], cov[7], cov[35]
    if min(xx, yy, yaw_var) < 0 or abs(xy-yx) > 1e-10:
        return None, "invalid_planar_covariance"
    # Stable eigenvalues of symmetric 2x2 covariance, with roundoff tolerance.
    trace_half = (xx + yy)/2
    radius = hypot((xx-yy)/2, (xy+yx)/2)
    max_var, min_var = trace_half + radius, trace_half - radius
    if not isfinite(max_var) or not isfinite(min_var) or min_var < -1e-10:
        return None, "invalid_planar_covariance"
    if max_var > policy.max_xy_variance_m2 or yaw_var > policy.max_yaw_variance_rad2:
        return None, "pose_uncertain"
    return {"frame_id": frame, "x_m": pos[0], "y_m": pos[1], "yaw_rad": yaw,
            "max_xy_variance_m2": max_var, "yaw_variance_rad2": yaw_var}, "accepted"


class ReadOnlyTelemetryReplay:
    """Dual-clock validation and stream separation. Never calls the mission supervisor."""
    def __init__(self, policy: ReplayPolicy = ReplayPolicy()):
        self.policy = policy
        self.epoch: int | None = None
        self.ros_ns: int | None = None
        self.steady_ns: int | None = None
        self.last_advance_steady_ns: int | None = None
        self.clock_fault: str | None = None
        self.latest: dict[str, dict] = {}
        self.highwater: dict[str, int] = {}
        self.rejected: dict[str, str] = {}
        self.events: list[dict] = []

    def _invalidate(self, reason):
        self.clock_fault = reason
        self.latest.clear()
        self.rejected.clear()

    def _clock_status(self):
        if self.clock_fault:
            return self.clock_fault
        if self.ros_ns is None or self.last_advance_steady_ns is None:
            return "clock_unready"
        if self.steady_ns - self.last_advance_steady_ns > self.policy.clock_stall_ns:
            return "clock_stalled"
        return "clock_ok"

    def _stream_status(self, topic: str) -> dict:
        clock = self._clock_status()
        if clock != "clock_ok":
            return {"status": clock, "pose": None}
        record = self.latest.get(topic)
        if record is None:
            return {"status": self.rejected.get(topic, "no_sample"), "pose": None}
        age = self.ros_ns - record["source_ros_ns"]
        receipt_age = self.steady_ns - record["receipt_steady_ns"]
        if age > self.policy.source_age_ns:
            return {"status": "source_stale", "pose": None}
        if receipt_age > self.policy.receipt_age_ns:
            return {"status": "receipt_stale", "pose": None}
        return {"status": "eligible_map_pose" if topic == "/amcl_pose" else "diagnostic_odom_only",
                "pose": {**record, "source_age_ns": age, "receipt_age_ns": receipt_age}}

    def _clock(self, e, reset=False):
        epoch, ros = e.get("epoch"), e.get("ros_ns")
        if type(epoch) is not int or epoch < 0 or not positive_stamp(ros):
            self._invalidate("invalid_clock")
            return "rejected", "invalid_clock"
        if reset:
            if self.clock_fault == "steady_clock_not_increasing":
                return "rejected", "new_replay_required"
            if self.epoch is None or epoch != self.epoch + 1:
                self._invalidate("invalid_clock_reset_epoch")
                return "rejected", "invalid_clock_reset_epoch"
            self.epoch, self.ros_ns = epoch, ros
            self.last_advance_steady_ns = self.steady_ns
            self.clock_fault = None
            self.latest.clear(); self.highwater.clear(); self.rejected.clear()
            return "accepted", "clock_reset_cache_cleared"
        if self.clock_fault:
            return "rejected", "clock_reset_required"
        if self.epoch is None:
            if epoch != 0:
                self._invalidate("initial_epoch_not_zero")
                return "rejected", "initial_epoch_not_zero"
            self.epoch = epoch
        elif epoch != self.epoch:
            self._invalidate("clock_epoch_mismatch")
            return "rejected", "clock_epoch_mismatch"
        if self.ros_ns is not None and ros < self.ros_ns:
            self._invalidate("clock_regressed")
            return "rejected", "clock_regressed"
        if self.ros_ns is None or ros > self.ros_ns:
            # Following a paused clock, clear cached samples before accepting
            # fresh samples so old timestamps cannot become newly eligible.
            if self._clock_status() == "clock_stalled":
                self.latest.clear()
                self.rejected.clear()
            self.last_advance_steady_ns = self.steady_ns
        self.ros_ns = ros
        return "accepted", "clock_observed"

    def _sample(self, e):
        topic = e.get("topic")
        if not isinstance(topic, str) or topic not in TOPICS:
            return "rejected", "unknown_topic"
        def reject(reason):
            # Fail closed on a bad sample from this stream; never conceal it
            # behind an earlier good sample. Keep highwater across bad samples.
            self.latest.pop(topic, None)
            self.rejected[topic] = reason
            return "rejected", reason
        clock = self._clock_status()
        if clock != "clock_ok": return reject(clock)
        if e.get("valid") is not True: return reject("sample_invalid")
        if type(e.get("epoch")) is not int or e["epoch"] != self.epoch:
            return reject("sample_epoch_mismatch")
        stamp = e.get("source_ros_ns")
        if not positive_stamp(stamp): return reject("invalid_source_stamp")
        if stamp > self.ros_ns: return reject("source_future")
        if self.ros_ns - stamp > self.policy.source_age_ns: return reject("source_stale")
        high = self.highwater.get(topic)
        if high is not None and stamp <= high:
            return reject("source_duplicate" if stamp == high else "source_out_of_order")
        decoded, reason = decode_pose(e, topic, self.policy)
        if decoded is None: return reject(reason)
        self.highwater[topic] = stamp
        self.latest[topic] = {"source_ros_ns": stamp, "receipt_steady_ns": self.steady_ns,
                              "epoch": self.epoch, "source_topic": topic, **decoded}
        self.rejected.pop(topic, None)
        return "accepted", "map_pose_buffered" if topic == "/amcl_pose" else "odom_diagnostic_buffered"

    def apply(self, event: dict) -> dict:
        """Handle one synthetic event. Strict time order; snapshots remain read-only."""
        if not isinstance(event, dict):
            raise ValueError("fixture event must be an object")
        now = event.get("steady_ns")
        if type(now) is not int or now < 0 or (self.steady_ns is not None and now <= self.steady_ns):
            result, reason = "rejected", "steady_clock_not_increasing"
            # Cannot recover a monotonic clock discontinuity within this replay.
            self._invalidate(reason)
        else:
            self.steady_ns = now
            kind = event.get("kind")
            if kind == "clock": result, reason = self._clock(event)
            elif kind == "clock_reset": result, reason = self._clock(event, reset=True)
            elif kind == "pose": result, reason = self._sample(event)
            elif kind == "snapshot": result, reason = "observed", "snapshot"
            else: result, reason = "rejected", "unknown_event"
        row = {"index": len(self.events), "kind": event.get("kind"),
               "result": result, "reason": reason,
               "clock": {"epoch": self.epoch, "ros_ns": self.ros_ns,
                         "steady_ns": self.steady_ns, "status": self._clock_status()},
               "map": self._stream_status("/amcl_pose"),
               "odom": self._stream_status("/odometry/filtered")}
        self.events.append(row)
        return row


def replay_fixture(data: dict) -> dict:
    if not isinstance(data, dict) or data.get("schema_version") != 1 or data.get("provenance") != "synthetic_fixture_not_robot_data":
        raise ValueError("only explicitly synthetic schema-v1 fixtures are accepted")
    if not isinstance(data.get("episodes"), list) or not data["episodes"]:
        raise ValueError("fixture must contain episodes")
    names = set(); reports = []
    for episode in data["episodes"]:
        name = episode["name"]
        if not isinstance(name, str) or not name or name in names:
            raise ValueError("episode name must be unique")
        names.add(name)
        adapter = ReadOnlyTelemetryReplay()
        if not isinstance(episode.get("events"), list) or not episode["events"]:
            raise ValueError("episodes must contain events")
        checks = 0; passed = 0
        for source in episode["events"]:
            row = adapter.apply(source)
            expected = source.get("expect")
            if not isinstance(expected, dict) or not expected or not set(expected) <= {"reason", "map_status", "odom_status", "clock_status"}:
                raise ValueError("every event requires declared expectations")
            actual = {"reason": row["reason"], "map_status": row["map"]["status"],
                      "odom_status": row["odom"]["status"], "clock_status": row["clock"]["status"]}
            mismatches = [key for key, value in expected.items() if actual[key] != value]
            row["expectation"] = {"expected": expected, "matched": not mismatches, "mismatches": mismatches}
            checks += 1; passed += not mismatches
        reports.append({"episode":name,"event_count":checks,"expectations_met":passed,"events":adapter.events})
    return {"schema_version":1,"execution_mode":"synthetic_read_only_replay",
            "episode_count":len(reports),"event_count":sum(r["event_count"] for r in reports),
            "expectations_met":sum(r["expectations_met"] for r in reports),"reports":reports}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixture", type=Path, default=Path(__file__).resolve().parents[1]/"fixtures"/"synthetic_telemetry_v1.json")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    try:
        data = json.loads(args.fixture.read_text(encoding="utf-8"),
                          parse_constant=lambda v: (_ for _ in ()).throw(ValueError(f"invalid JSON numeric constant: {v}")))
        report = replay_fixture(data)
        rendered = json.dumps(report, indent=2, allow_nan=False) + "\n"
    except (OSError, ValueError, TypeError, KeyError, OverflowError) as e:
        print(f"Replay input rejected: {e}", file=__import__("sys").stderr)
        return 2
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered, encoding="utf-8")
        print(f"{report['expectations_met']}/{report['event_count']} synthetic event expectations met; {args.output}")
    else: print(rendered, end="")
    return 0 if report["event_count"] == report["expectations_met"] else 1


if __name__ == "__main__": raise SystemExit(main())
