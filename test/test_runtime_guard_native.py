"""Real Jazzy message serialization and observer adapters; no ROS node.

Dedicated workflow requires imports; ordinary CI may skip when Nav2 messages
are unavailable. This never initializes rclpy, sends a goal, or starts Gazebo.
"""
import os
import unittest
import importlib.util
from pathlib import Path
from amr_slam_navigation.runtime_guard_adapter import (
    Witness, source_ns, goal_id, matched_ack, matched_result,
)
from amr_slam_navigation.runtime_guard_contract import (
    SECOND, LIFECYCLE, cancellation, normal_terminal,
)
from amr_slam_navigation.runtime_validation import LIMITS

class NativeContracts(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            import rclpy
            from rclpy.serialization import serialize_message, deserialize_message
            from builtin_interfaces.msg import Time
            from rosgraph_msgs.msg import Clock
            from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
            from nav_msgs.msg import Odometry
            from sensor_msgs.msg import LaserScan, Imu
            from lifecycle_msgs.msg import State
            from lifecycle_msgs.srv import GetState
            from unique_identifier_msgs.msg import UUID
            from action_msgs.msg import GoalInfo, GoalStatus
            from action_msgs.srv import CancelGoal
            from nav2_msgs.action import NavigateToPose
        except ImportError as exc:
            if os.environ.get("REQUIRE_RUNTIME_NATIVE")=="1":
                raise RuntimeError("Jazzy native message imports required") from exc
            raise unittest.SkipTest("Jazzy/Nav2 native messages unavailable; dedicated CI requires them")
        cls.rclpy=rclpy
        cls.serialize=staticmethod(serialize_message)
        cls.deserialize=staticmethod(deserialize_message)
        cls.Time=Time;cls.Clock=Clock;cls.PoseWithCovarianceStamped=PoseWithCovarianceStamped
        cls.Twist=Twist;cls.Odometry=Odometry;cls.LaserScan=LaserScan;cls.Imu=Imu
        cls.State=State;cls.GetState=GetState;cls.UUID=UUID;cls.GoalInfo=GoalInfo
        cls.GoalStatus=GoalStatus;cls.CancelGoal=CancelGoal;cls.NavigateToPose=NavigateToPose
        cls.expected=bytes(range(1,17));cls.other=bytes(range(2,18))
        if rclpy.ok():raise RuntimeError("Unexpected initialized ROS context")
    def tearDown(self):
        self.assertFalse(self.rclpy.ok(),"Native checks must not initialize a ROS graph")
    def roundtrip(self,msg):
        return self.deserialize(self.serialize(msg),type(msg))
    def time(self,n):
        return self.Time(sec=n//SECOND,nanosec=n%SECOND)
    def uuid(self,value):
        return self.UUID(uuid=list(value))
    def ack(self,value,code):
        return self.roundtrip(self.CancelGoal.Response(
            return_code=code,goals_canceling=[self.GoalInfo(goal_id=self.uuid(value))]))
    def result(self,status,error):
        return self.roundtrip(self.NavigateToPose.Impl.GetResultService.Response(
            status=status,result=self.NavigateToPose.Result(error_code=error,error_msg="")))
    def test_native_clock_and_stamp_boundaries(self):
        a=self.roundtrip(self.Clock(clock=self.time(2*SECOND+17)))
        w=Witness();w.clock_sample(source_ns(a.clock),SECOND)
        b=self.roundtrip(self.Clock(clock=self.time(2*SECOND+18)))
        w.clock_sample(source_ns(b.clock),SECOND+10)
        self.assertEqual(w.clock.source,2*SECOND+18)
        self.assertTrue(w.current_streams(SECOND+10,()))
        w.clock_sample(source_ns(b.clock),3*SECOND)
        self.assertEqual(w.clock.receipt,SECOND+10)
        invalid=self.roundtrip(self.Clock(clock=self.Time(sec=3,nanosec=SECOND)))
        self.assertIsNone(source_ns(invalid.clock))
    def test_native_stamped_sensor_and_amcl_messages(self):
        w=Witness()
        for name,kind in [("scan",self.LaserScan),("wheel_odom",self.Odometry),
                          ("ground_truth",self.Odometry),("imu",self.Imu),
                          ("amcl_pose",self.PoseWithCovarianceStamped)]:
            msg=kind();msg.header.frame_id="map";msg.header.stamp=self.time(5*SECOND+123)
            restored=self.roundtrip(msg)
            self.assertEqual(source_ns(restored.header),5*SECOND+123)
            w.sample(name,source_ns(restored.header),SECOND,True)
        self.assertEqual(len(w.streams),5)
        self.assertEqual(len(self.roundtrip(self.PoseWithCovarianceStamped()).pose.covariance),36)
    def test_native_amcl_covariance_predicate_exact_boundary(self):
        import numpy
        path=Path(__file__).parent/"stationary_ci"/"guard_readiness_probe.py"
        spec=importlib.util.spec_from_file_location("native_amcl_guard_probe",path)
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        msg=self.PoseWithCovarianceStamped()
        msg.header.frame_id="map";msg.header.stamp=self.time(5*SECOND)
        msg.pose.pose.orientation.w=1.
        msg.pose.covariance=[.01]*36
        restored=self.roundtrip(msg)
        original=module.stationary_amcl_predicate(restored)
        print("AMCL_PREDICATE_NATIVE",type(restored.pose.covariance).__name__,type(original).__name__,bool(original))
        self.assertIsInstance(original,numpy.bool_)
        self.assertTrue(bool(original))
        old=Witness();old.sample("amcl_pose",source_ns(restored.header),SECOND,original)
        self.assertIn("amcl_pose",old.stream_faults)
        self.assertNotIn("amcl_pose",old.streams)
        probe=module.GuardReadinessProbe();probe.amcl_seen(restored,SECOND)
        self.assertNotIn("amcl_pose",probe.witness.stream_faults)
        self.assertEqual(probe.witness.streams["amcl_pose"].source,5*SECOND)
        for failure in ("negative","nan","wrong_frame","bad_quaternion"):
            m=self.roundtrip(msg)
            if failure=="negative":m.pose.covariance[0]=-.01
            if failure=="nan":m.pose.covariance[7]=float("nan")
            if failure=="wrong_frame":m.header.frame_id="odom"
            if failure=="bad_quaternion":m.pose.pose.orientation.w=0.
            fresh_probe=module.GuardReadinessProbe();fresh_probe.amcl_seen(self.roundtrip(m),SECOND)
            self.assertIn("amcl_pose",fresh_probe.witness.stream_faults)
            self.assertNotIn("amcl_pose",fresh_probe.witness.streams)
    def test_native_lifecycle_response(self):
        w=Witness();active=self.roundtrip(self.GetState.Response(
            current_state=self.State(id=self.State.PRIMARY_STATE_ACTIVE,label="active")))
        for name in LIFECYCLE:w.lifecycle_reply(name,active.current_state.id,active.current_state.label,10,11)
        self.assertTrue(w.lifecycle_current(12,LIFECYCLE))
        self.assertFalse(w.lifecycle_current(SECOND+11,LIFECYCLE))
    def test_native_uuid_roundtrip_and_zero_invalid(self):
        self.assertEqual(goal_id(self.roundtrip(self.uuid(self.expected))),self.expected)
        self.assertIsNone(goal_id(self.roundtrip(self.uuid(bytes(16)))))
        import numpy
        from types import SimpleNamespace
        self.assertEqual(goal_id(SimpleNamespace(uuid=numpy.asarray(list(self.expected),dtype=numpy.uint8))),self.expected)
        for bad in (numpy.ones(16,dtype=numpy.bool_),numpy.ones(16,dtype=numpy.float64),
                    numpy.full(16,256,dtype=numpy.int64),numpy.ones(15,dtype=numpy.uint8)):
            self.assertIsNone(goal_id(SimpleNamespace(uuid=bad)))
    def test_native_ack_and_terminal_are_separate(self):
        n=SECOND
        ack=matched_ack(self.ack(self.expected,self.CancelGoal.Response.ERROR_NONE),n+1)
        self.assertTrue(cancellation(self.expected,n,n+10,ack,None)["ack_accepted_for_goal"])
        self.assertFalse(cancellation(self.expected,n,n+10,ack,None)["cancel_verified"])
        terminal=matched_result(self.result(self.GoalStatus.STATUS_CANCELED,0),self.expected,n+2)
        self.assertTrue(cancellation(self.expected,n,n+10,ack,terminal)["cancel_verified"])
    def test_native_wrong_id_or_rejected_ack(self):
        n=SECOND
        terminal=matched_result(self.result(self.GoalStatus.STATUS_CANCELED,0),self.expected,n+2)
        for identifier,code in [(self.other,self.CancelGoal.Response.ERROR_NONE),
                                (self.expected,self.CancelGoal.Response.ERROR_REJECTED)]:
            ack=matched_ack(self.ack(identifier,code),n+1)
            self.assertFalse(cancellation(self.expected,n,n+10,ack,terminal)["cancel_verified"])
    def test_native_succeeded_status_nonzero_error_not_success(self):
        n=SECOND
        for code,expected in [(0,True),(1,False)]:
            result=matched_result(self.result(self.GoalStatus.STATUS_SUCCEEDED,code),self.expected,n+1)
            self.assertEqual(normal_terminal(self.expected,n,n+10,result,False),expected)
    def test_native_unstamped_twist_not_relabelled(self):
        w=Witness();w.record_stop=True
        for i in range(5):
            n=SECOND+i*SECOND//2
            w.clock_sample(n,n)
            command=self.roundtrip(self.Twist())
            truth=self.Odometry();truth.header.stamp=self.time(n);truth=self.roundtrip(truth)
            self.assertIsNone(source_ns(command))
            w.collect_command(n,(command.linear.x,command.angular.z))
            w.collect_truth(source_ns(truth.header),n,(truth.twist.twist.linear.x,truth.twist.twist.angular.z))
        report=w.stop_report(SECOND,3*SECOND,LIMITS)
        self.assertTrue(report["observed_stop"])
        self.assertFalse(report["command_source_timestamp_available"])

if __name__=="__main__":unittest.main(verbosity=2)
