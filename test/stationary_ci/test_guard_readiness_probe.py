"""Synthetic guard-readiness tests; no ROS or simulator."""
import importlib.util
import os
import unittest
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch
from amr_slam_navigation.runtime_guard_contract import LIFECYCLE, STREAMS, SECOND

spec=importlib.util.spec_from_file_location("guard_readiness_probe",Path(__file__).parent/"guard_readiness_probe.py")
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
sspec=importlib.util.spec_from_file_location("stationary_guard_flag",Path(__file__).parent/"stationary.py")
stationary=importlib.util.module_from_spec(sspec);sspec.loader.exec_module(stationary)
NOW=10*SECOND;SIM=5*SECOND

class Node:
    def __init__(self):self.nodes=[("bt_navigator","/"),("planner_server","/")];self.subs=[]
    def get_node_names_and_namespaces(self):return self.nodes
    def get_subscriptions_info_by_topic(self,name):return self.subs

def query(node,name,ns):
    return [("/navigate_to_pose",["nav2_msgs/action/NavigateToPose"])] if name=="bt_navigator" else [("/compute_path_to_pose",["nav2_msgs/action/ComputePathToPose"])]

def setup():
    p=m.GuardReadinessProbe()
    p.witness.clock_sample(SIM-10,NOW-10);p.witness.clock_sample(SIM,NOW)
    for name in STREAMS:p.witness.sample(name,SIM-10,NOW-5,True)
    poller=S(last={n:{"state_id":3,"state":"active","request_ns":NOW-20,"processed_ns":NOW-10}
                    for n in LIFECYCLE},pending={})
    return p,Node(),poller

def step(p,node,poller,now=NOW,ready=True,tf=True,pose=True):
    p.step(node,query,poller,{"stationary":ready},tf,pose,lambda:None,now)

class Tests(unittest.TestCase):
    def test_valid_all_eleven_states_and_streams(self):
        p,n,z=setup();step(p,n,z)
        self.assertTrue(p.report["passed"])
        self.assertEqual(len(p.report["last_snapshot"]["lifecycle"]),11)
        self.assertEqual(len(p.report["last_snapshot"]["streams"]),5)
    def test_pending_can_confirm_without_resending_requests(self):
        p,n,z=setup();z.pending={"planner_server":{}}
        step(p,n,z)
        self.assertFalse(p.report["passed"]);self.assertFalse(p.report["first_snapshot"]["checks"]["lifecycle:planner_server"])
        z.pending={}
        step(p,n,z,NOW+1)
        self.assertTrue(p.report["passed"])
    def test_timeout_does_not_accept_late_good_snapshot(self):
        p,n,z=setup();z.pending={"planner_server":{}}
        step(p,n,z);z.pending={}
        step(p,n,z,NOW+m.MAX_WAIT_NS+1)
        self.assertFalse(p.report["passed"]);self.assertEqual(p.report["blocker"],"snapshot_confirmation_timeout")
    def test_missing_id_not_inferred_from_label(self):
        p,n,z=setup();del z.last["planner_server"]["state_id"]
        step(p,n,z);self.assertFalse(p.report["last_snapshot"]["checks"]["lifecycle:planner_server"])
    def test_bridge_subscription_or_invalid_stream_fails(self):
        p,n,z=setup();n.subs=[S(node_name="ros_gz_bridge")]
        step(p,n,z);self.assertEqual(p.phase,"failed")
        p,n,z=setup();p.witness.stream_faults.add("imu")
        step(p,n,z);self.assertEqual(p.phase,"failed")
    def test_endpoint_duplicate_or_original_gate_lost(self):
        p,n,z=setup();n.nodes.append(("planner_server","/"))
        step(p,n,z);self.assertFalse(p.report["last_snapshot"]["checks"]["endpoint_attributed"])
        p,n,z=setup();step(p,n,z,pose=False)
        self.assertEqual(p.report["blocker"],"original_stationary_freshness_gate_lost")
    def test_amcl_predicate_boundary_preserves_rejections(self):
        def msg():
            return S(header=S(frame_id="map",stamp=S(sec=5,nanosec=0)),
                     pose=S(pose=S(position=S(x=1.,y=0.,z=0.),orientation=S(x=0.,y=0.,z=0.,w=1.)),
                            covariance=[.01]*36))
        a=msg();p=m.GuardReadinessProbe();p.amcl_seen(a,NOW)
        self.assertIn("amcl_pose",p.witness.streams)
        for failure in ("negative","nan","frame","quaternion","shape"):
            a=msg()
            if failure=="negative":a.pose.covariance[0]=-.01
            if failure=="nan":a.pose.covariance[7]=float("nan")
            if failure=="frame":a.header.frame_id="odom"
            if failure=="quaternion":a.pose.pose.orientation.w=0.
            if failure=="shape":a.pose.covariance=[]
            p=m.GuardReadinessProbe();p.amcl_seen(a,NOW)
            self.assertIn("amcl_pose",p.witness.stream_faults)
            self.assertNotIn("amcl_pose",p.witness.streams)
    def test_no_planning_flag_and_ci_only(self):
        with patch.dict(os.environ,{"WAREHOUSE_GUARD_READINESS":"1"},clear=True):
            with self.assertRaises(RuntimeError):stationary.guard_readiness_enabled()
        with patch.dict(os.environ,{"WAREHOUSE_GUARD_READINESS":"1","GITHUB_ACTIONS":"true","WAREHOUSE_PLAN_ONLY":"1"},clear=True):
            with self.assertRaises(RuntimeError):stationary.guard_readiness_enabled()
        with patch.dict(os.environ,{"WAREHOUSE_GUARD_READINESS":"1","GITHUB_ACTIONS":"true","WAREHOUSE_PLAN_ONLY":"0"},clear=True):
            self.assertTrue(stationary.guard_readiness_enabled())
        with patch.dict(os.environ,{},clear=True):self.assertFalse(stationary.guard_readiness_enabled())
if __name__=="__main__":unittest.main(verbosity=2)
