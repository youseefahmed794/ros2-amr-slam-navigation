"""Score synthetic waypoint proposals offline. No ROS, model, I/O or actuation."""
import json
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Scene:
    """Synthetic scene in metres, with one clock in integer milliseconds."""
    observation_id: str = "scene-01"
    captured_ms: int = 1000
    now_ms: int = 1100
    # A stationary point at (0, 0), facing east at now_ms.
    # Discs already include the chosen clearance and footprint allowance.
    discs: tuple = ((0.75, 0.0, 0.2),)


def _object_once(items):
    result = {}
    for key, value in items:
        if key in result:
            raise ValueError("duplicate key")
        result[key] = value
    return result


def _number(v):
    # Avoid coercing bools, strings and arbitrarily large JSON integers.
    return type(v) in (float, int) and -1e6 <= v <= 1e6 and math.isfinite(v)


def _time(v):
    return type(v) is int and 0 <= v <= 2**53 - 1


def _touches_disc(a, b, disc):
    x, y, radius = disc
    dx, dy = b[0]-a[0], b[1]-a[1]
    d2 = dx*dx + dy*dy
    projection = ((x-a[0])*dx + (y-a[1])*dy) / d2 if d2 else 0.0
    u = max(0.0, min(1.0, projection))
    return math.hypot(x-a[0]-u*dx, y-a[1]-u*dy) <= radius + 1e-12


def review(raw, scene):
    """Return a review label, never a command. Any other label means abstain."""
    if (not isinstance(scene, Scene) or not isinstance(scene.observation_id, str)
            or not scene.observation_id or not _time(scene.captured_ms)
            or not _time(scene.now_ms) or scene.now_ms < scene.captured_ms
            or not isinstance(scene.discs, tuple)
            or any(not isinstance(d, tuple) or len(d) != 3
                   or not all(_number(v) for v in d) or d[2] <= 0 for d in scene.discs)):
        return "invalid_scene"
    if scene.now_ms - scene.captured_ms > 250:
        return "stale_observation"
    if not isinstance(raw, str) or len(raw) > 4096:
        return "bad_payload"
    try:
        obj = json.loads(raw, object_pairs_hook=_object_once)
    except (ValueError, RecursionError):
        return "bad_payload"
    if not isinstance(obj, dict) or set(obj) != {"observation_id", "frame", "points"}:
        return "bad_schema"
    if obj["observation_id"] != scene.observation_id:
        return "wrong_observation"
    if obj["frame"] != "map":
        return "wrong_frame"
    points = obj["points"]
    if type(points) is not list or not 1 <= len(points) <= 8:
        return "bad_count"
    pose = (0.0, 0.0, 0.0)
    previous_ms = scene.now_ms
    for point in points:
        if type(point) is not dict or set(point) != {"x_m", "y_m", "yaw_rad", "at_ms"}:
            return "bad_point"
        x, y, yaw, at = (point[key] for key in ("x_m", "y_m", "yaw_rad", "at_ms"))
        if not all(_number(v) for v in (x, y, yaw)) or not _time(at):
            return "bad_number"
        if at <= previous_ms or at > scene.captured_ms + 3000:
            return "bad_time"
        if abs(x) > 2 or abs(y) > 2 or abs(yaw) > math.pi:
            return "outside_fixture"
        # The first segment only has the remaining time after inference.
        dt = (at - previous_ms) / 1000
        angle = math.atan2(math.sin(yaw-pose[2]), math.cos(yaw-pose[2]))
        if math.hypot(x-pose[0], y-pose[1]) > dt + 1e-12:
            return "translation_limit"
        if abs(angle) > 1.5*dt + 1e-12:
            return "rotation_limit"
        if any(_touches_disc(pose, (x, y), d) for d in scene.discs):
            return "blocked_segment"
        pose, previous_ms = (x, y, yaw), at
    return "review_only"
