"""Synthetic localhost-only message smoke; never publish motion or call actions."""
import os
import time
import json
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from warehouse_mission.passive_ros import PassiveAdapter, create_node

def main():
    if (os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
            or os.environ.get("ROS_DOMAIN_ID") != "107"
            or any(os.environ.get(v) for v in ("ROS_STATIC_PEERS","ROS_DISCOVERY_SERVER",
                "CYCLONEDDS_URI","FASTRTPS_DEFAULT_PROFILES_FILE","FASTDDS_DEFAULT_PROFILES_FILE"))):
        raise RuntimeError("required isolated DDS configuration not present")
    rclpy.init(args=["--ros-args","--disable-rosout-logs","--disable-external-lib-logs"])
    ns="/warehouse_ci_synthetic"
    observer=pub=None
    try:
        observer=create_node(PassiveAdapter(),namespace=ns)
        for _ in range(10):
            rclpy.spin_once(observer,timeout_sec=.05)
        assert set(observer.get_node_names_and_namespaces()) == {("telemetry_observer",ns)}, "unexpected participant: stop"
        pub=Node("synthetic_fixture",namespace=ns,enable_rosout=False)
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
        p=pub.create_publisher(PoseWithCovarianceStamped,"amcl_pose",qos)
        o=pub.create_publisher(Odometry,"odometry/filtered",qos)
        for _ in range(40):
            rclpy.spin_once(observer,timeout_sec=.05)
            if p.get_subscription_count()==1 and o.get_subscription_count()==1:
                break
        assert p.get_subscription_count()==1 and o.get_subscription_count()==1, "DDS match failure"
        expected_nodes={("telemetry_observer",ns),("synthetic_fixture",ns)}
        assert set(observer.get_node_names_and_namespaces())==expected_nodes
        def sample(cls,frame,delta=0,child="base_link"):
            m=cls()
            m.header.frame_id=frame
            now=pub.get_clock().now().nanoseconds+delta
            m.header.stamp.sec=now//10**9
            m.header.stamp.nanosec=now%10**9
            m.pose.pose.orientation.w=1.
            m.pose.pose.position.x=1.
            cov=[0.]*36
            for i in (0,7,35): cov[i]=.01
            m.pose.covariance=cov
            if cls is Odometry: m.child_frame_id=child
            return m
        def check(publisher,m,key,reason,status):
            assert set(observer.get_node_names_and_namespaces())==expected_nodes
            prior=observer.recent_inputs.get(key)
            publisher.publish(m)
            for _ in range(20):
                rclpy.spin_once(observer,timeout_sec=.05)
                row=observer.recent_inputs.get(key)
                if row is not None and row is not prior:
                    assert row["reason"]==reason,(row["reason"],reason)
                    stream="map" if key=="/amcl_pose" else "odom"
                    assert row[stream]["status"]==status,(row[stream]["status"],status)
                    print(json.dumps({"source":"synthetic_fixture","topic":key,
                        "reason":row["reason"],"map":row["map"]["status"],
                        "odom":row["odom"]["status"]}),flush=True)
                    return row
            raise RuntimeError("no callback for synthetic message")
        row=check(p,sample(PoseWithCovarianceStamped,"map"),"/amcl_pose","map_pose_buffered","eligible_map_pose")
        assert row["map"]["pose"]["x_m"]==1.
        row=check(o,sample(Odometry,"odom"),"/odometry/filtered","odom_diagnostic_buffered","diagnostic_odom_only")
        assert row["odom"]["pose"]["frame_id"]=="odom"
        check(p,sample(PoseWithCovarianceStamped,"odom"),"/amcl_pose","frame_mismatch","frame_mismatch")
        check(p,sample(PoseWithCovarianceStamped,"map",1_000_000_000),"/amcl_pose","source_future","source_future")
        check(o,sample(Odometry,"odom",child="wrong"),"/odometry/filtered","child_frame_mismatch","child_frame_mismatch")
        assert set(observer.get_node_names_and_namespaces())==expected_nodes
        print("PASS: actual ROS2 typed callbacks 5/5; synthetic inputs only; observed 2 isolated graph nodes",flush=True)
    finally:
        if pub:pub.destroy_node()
        if observer:observer.destroy_node()
        rclpy.shutdown()

if __name__=="__main__": main()
