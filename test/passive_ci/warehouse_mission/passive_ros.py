"""Passive ROS-shaped input adapter: no actuator interface or ROS publishers."""
from __future__ import annotations
from .telemetry_replay import NS, TOPICS, ReadOnlyTelemetryReplay

def stamp_ns(stamp):
    sec, ns = stamp.sec, stamp.nanosec
    if type(sec) is not int or type(ns) is not int or not 0 <= ns < NS:
        return None
    return sec * NS + ns

def fields(msg, topic):
    pose = msg.pose.pose
    p, q = pose.position, pose.orientation
    return dict(message_type=TOPICS[topic][0], frame_id=msg.header.frame_id,
                child_frame_id=getattr(msg, "child_frame_id", None),
                source_ros_ns=stamp_ns(msg.header.stamp),
                position=[p.x,p.y,p.z], quaternion=[q.x,q.y,q.z,q.w],
                # ROS2 fixed-size float64 arrays can yield NumPy float64
                # scalars; normalize only float subtypes, not strings/bools
                # or other objects. The replay retains strict length, finite
                # number and covariance checks.
                covariance=[float(v) if isinstance(v, float) else v
                            for v in msg.pose.covariance], valid=True)

class PassiveAdapter:
    """Receives callbacks serially, with caller-supplied ROS and steady time.
    Clock discontinuities latch closed; construct a fresh adapter only after a
    controlled session reset. Never silently assign queued data to a new epoch.
    """
    def __init__(self):
        self.boundary = ReadOnlyTelemetryReplay()
        self.count = 0

    def _event(self, event):
        row = self.boundary.apply(event)
        # The replay object retains all rows for finite fixtures; live wrapper
        # retains no history. A monotonic sequence is assigned separately.
        self.boundary.events.clear()
        row["index"] = self.count
        self.count += 1
        return row

    def observe(self, ros_ns, steady_ns):
        return self._event(dict(kind="clock", epoch=0, ros_ns=ros_ns,
                                steady_ns=steady_ns))

    def receive(self, topic, msg, ros_ns, steady_ns):
        # Two ordered logical events at one receipt timestamp. Reserve the
        # immediately preceding ns for clock observation; reject if the
        # actual elapsed monotonic reading cannot support both events.
        if topic not in TOPICS:
            raise ValueError("unsupported telemetry topic")
        clock = self.observe(ros_ns, steady_ns-1)
        try:
            payload = fields(msg, topic)
        except (AttributeError, TypeError, ValueError, OverflowError):
            payload = {"valid":False}
        return self._event(dict(kind="pose",topic=topic,epoch=0,
                                steady_ns=steady_ns, **payload))

    def snapshot(self, ros_ns, steady_ns):
        return self.observe(ros_ns, steady_ns)

def create_node(adapter, *, namespace="/warehouse_readonly", node_name="telemetry_observer",
                use_sim_time=False):
    """Only subscribers and a timer. Explicit relative topic names in namespace."""
    import time
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rclpy.parameter import Parameter
    if not isinstance(namespace,str) or namespace == "/" or not namespace.startswith("/"):
        raise ValueError("explicit non-root namespace required")
    node = Node(node_name, namespace=namespace, parameter_overrides=[
        Parameter("use_sim_time", Parameter.Type.BOOL, use_sim_time)])
    qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    node.latest_snapshot = None
    node.recent_inputs = {}  # at most two last callback results
    def receive(topic,msg):
        row = adapter.receive(topic,msg,node.get_clock().now().nanoseconds,time.monotonic_ns())
        node.latest_snapshot = row
        node.recent_inputs[topic] = row
    node.create_subscription(PoseWithCovarianceStamped,"amcl_pose",
                             lambda msg:receive("/amcl_pose",msg),qos)
    node.create_subscription(Odometry,"odometry/filtered",
                             lambda msg:receive("/odometry/filtered",msg),qos)
    from rclpy.clock import Clock,ClockType
    # Steady timer detects stopped simulated ROS clocks rather than waiting on them.
    node.create_timer(0.1,lambda:setattr(node,"latest_snapshot",
        adapter.snapshot(node.get_clock().now().nanoseconds,time.monotonic_ns())),
        clock=Clock(clock_type=ClockType.STEADY_TIME))
    return node
