"""Offline contract and safety-guard tests; no ROS node, action or simulator."""
import math,os,unittest,importlib.util
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch
spec=importlib.util.spec_from_file_location("stationary_prior",Path(__file__).parent/"stationary.py")
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
def fixture():
    return S(header=S(frame_id="",stamp=S(sec=0,nanosec=0)),
             pose=S(pose=S(position=S(x=0.,y=0.,z=0.),orientation=S(x=0.,y=0.,z=0.,w=0.)),covariance=[0.]*36))
CONFIG="""amcl:
  ros__parameters:
    use_sim_time: true
    global_frame_id: map
    odom_frame_id: odom
    base_frame_id: base_footprint
    set_initial_pose: true
    initial_pose:
      x: 1.5
      y: 0.0
      z: 0.0
      yaw: 0.0
    max_particles: 2000
"""
def endpoint(name="amcl",ns="/",typ="geometry_msgs/msg/PoseWithCovarianceStamped"):
    return S(node_name=name,node_namespace=ns,topic_type=typ)
class Publisher:
    def __init__(self):self.messages=[];self.match=1;self.fail=False
    def get_subscription_count(self):return self.match
    def publish(self,msg):
        if self.fail:raise RuntimeError("test-only")
        self.messages.append(msg)
class Node:
    def __init__(self):
        self.subs=[endpoint()];self.pubs=[];self.pub=Publisher();self.created=0
    def get_subscriptions_info_by_topic(self,topic):
        assert topic=="/initialpose";return self.subs
    def get_publishers_info_by_topic(self,topic):
        assert topic=="/initialpose";return self.pubs
    def create_publisher(self,factory,topic,qos):
        assert topic=="/initialpose";self.created+=1;self.pubs=[endpoint("warehouse_stationary_observer")];return self.pub
class PriorTests(unittest.TestCase):
    def test_contract(self):
        x=m.prior_message(fixture,2_100_000_050)
        self.assertEqual((x.header.frame_id,x.header.stamp.sec,x.header.stamp.nanosec),("map",2,100000050))
        self.assertEqual((x.pose.pose.position.x,x.pose.pose.position.y,x.pose.pose.position.z),(1.5,0.,0.))
        q=x.pose.pose.orientation;self.assertEqual((q.x,q.y,q.z,q.w),(0.,0.,0.,1.))
        self.assertEqual(len(x.pose.covariance),36)
        self.assertEqual([x.pose.covariance[i] for i in (0,7,35)],[.08,.08,.05])
        self.assertTrue(all(v==0 for i,v in enumerate(x.pose.covariance) if i not in (0,7,35)))
    def test_timestamp(self):
        for t in (0,-1,True,.5,2**31*10**9):
            with self.assertRaises(ValueError):m.prior_message(fixture,t)
    def test_stage_only_parameter(self):
        self.assertEqual(m.staged_prior_text(CONFIG),CONFIG.replace("set_initial_pose: true","set_initial_pose: false"))
        for bad in (CONFIG.replace("1.5","1.6"),CONFIG.replace("set_initial_pose: true","set_initial_pose: false"),CONFIG.replace("use_sim_time: true","use_sim_time: false")):
            with self.assertRaises(RuntimeError):m.staged_prior_text(bad)
    def setup_experiment(self):
        p=m.PositivePriorExperiment();n=Node()
        p.clock_ns=2_000_000_000;p.scan_ns=1_900_000_000;p.scan_frame="laser"
        p.clock_receipt_ns=p.scan_receipt_ns=10_000_000_000
        return p,n
    def tick(self,p,n,checks=None,existing=0,tf=True):
        with patch.object(m,"verify_prior_environment"),patch.object(m.time,"monotonic_ns",return_value=10_000_010_000):
            p.maybe_initialize(n,fixture,None,checks if checks is not None else {"active":True},existing,tf)
    def test_every_precondition_required(self):
        p,n=self.setup_experiment()
        self.tick(p,n,{"active":False});self.tick(p,n,tf=False)
        self.assertEqual(n.created,0);self.assertFalse(p.attempted)
    def test_one_publish_after_match(self):
        p,n=self.setup_experiment();self.tick(p,n);self.assertEqual(n.created,1);self.assertFalse(p.attempted)
        n.pub.match=0;self.tick(p,n);self.assertFalse(p.published)
        n.pub.match=1;self.tick(p,n);self.assertTrue(p.published)
        self.tick(p,n);self.assertEqual(len(n.pub.messages),1);self.assertEqual(p.publish_stamp_ns,2_000_000_000)
    def test_discovery_missing_or_bad(self):
        p,n=self.setup_experiment();n.subs=[];self.tick(p,n);self.assertIsNone(p.blocker)
        n.subs=[endpoint("other")];self.tick(p,n);self.assertEqual(p.blocker,"unexpected_initialpose_subscriber")
        n.subs=[endpoint()];self.tick(p,n);self.assertEqual(n.created,0)
    def test_extra_publisher_refused(self):
        p,n=self.setup_experiment();n.pubs=[endpoint("other")];self.tick(p,n)
        self.assertEqual(p.blocker,"unexpected_initialpose_publisher")
        self.assertEqual(n.created,0)
    def test_preexisting_pose_refused(self):
        p,n=self.setup_experiment();self.tick(p,n,existing=1)
        self.assertEqual(p.blocker,"unexpected_AMCL_pose_before_initialization")
        self.assertFalse(p.attempted)
    def test_freshness_and_clock(self):
        p,n=self.setup_experiment();self.assertTrue(p.fresh(10_000_010_000))
        self.assertFalse(p.fresh(11_000_000_001));p.scan_ns=2_000_000_001;self.assertFalse(p.fresh(10_000_010_000))
        p.clock_seen(S(clock=S(sec=1,nanosec=0)));self.assertTrue(p.clock_fault)
        self.tick(p,n);self.assertEqual(p.blocker,"clock_regression_or_invalid")
    def test_publish_failure_never_retry(self):
        p,n=self.setup_experiment();self.tick(p,n);n.pub.fail=True;self.tick(p,n)
        self.assertTrue(p.attempted);self.assertFalse(p.published);self.assertIsNotNone(p.blocker)
        n.pub.fail=False;self.tick(p,n);self.assertEqual(n.pub.messages,[])
    def test_post_pose_must_be_after_publish(self):
        p,n=self.setup_experiment();self.tick(p,n);self.tick(p,n)
        p.pose_seen(m.prior_message(fixture,1_900_000_000),True)
        p.pose_seen(m.prior_message(fixture,2_000_000_000),False)
        self.assertFalse(p.report()["experiment_observation_ok"])
        p.pose_seen(m.prior_message(fixture,2_000_000_000),True)
        self.assertTrue(p.report()["experiment_observation_ok"])
        self.assertTrue(p.report()["actual_AMCL_receipt_requires_launch_log_confirmation"])
    def test_actual_geometry_message_serialization(self):
        try:
            from geometry_msgs.msg import PoseWithCovarianceStamped
            from rclpy.serialization import serialize_message,deserialize_message
        except ImportError:
            if os.environ.get("REQUIRE_TYPED_PRIOR_TEST")=="1":self.fail("native ROS message contract required")
            self.skipTest("ROS native message unavailable in offline host; required in CI")
        x=m.prior_message(PoseWithCovarianceStamped,2_100_000_050)
        y=deserialize_message(serialize_message(x),PoseWithCovarianceStamped)
        self.assertEqual((y.header.frame_id,y.header.stamp.sec,y.header.stamp.nanosec),("map",2,100000050))
        self.assertEqual((y.pose.pose.position.x,y.pose.pose.position.y,y.pose.pose.position.z),(1.5,0.,0.))
        self.assertEqual(y.pose.pose.orientation.w,1.)
        self.assertEqual([y.pose.covariance[i] for i in (0,7,35)],[.08,.08,.05])
        self.assertEqual(len(y.pose.covariance),36)
if __name__=="__main__":unittest.main(verbosity=2)
