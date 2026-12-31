"""Bounded planning-only path and action contracts, with native typed checks in CI."""
import importlib.util, os, unittest
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch
spec=importlib.util.spec_from_file_location("planning_probe",Path(__file__).parent/"planning_probe.py")
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
sspec=importlib.util.spec_from_file_location("stationary_plan_flag",Path(__file__).parent/"stationary.py")
stationary=importlib.util.module_from_spec(sspec);sspec.loader.exec_module(stationary)
def header(t=2_100_000_000,frame="map"):
    return S(frame_id=frame,stamp=S(sec=t//10**9,nanosec=t%10**9))
def point(x,y):
    return S(header=header(),pose=S(position=S(x=x,y=y,z=0.),orientation=S(x=0.,y=0.,z=0.,w=1.)))
def path():
    return S(header=header(),poses=[point(1.5,0.),point(2.,0.),point(2.5,0.)])
def grid():
    return S(header=header(),info=S(width=620,height=420,resolution=.05,origin=S(position=S(x=-15.5,y=-10.5),orientation=S(x=0.,y=0.,z=0.,w=1.))),data=[0]*(620*420))
class Action:
    class Goal:
        def __init__(self):
            self.goal=point(0.,0.);self.use_start=True;self.planner_id=""
class F:
    def __init__(self,value):self.value=value;self.ready=False
    def done(self):return self.ready
    def result(self):return self.value
class Handle:
    accepted=True
    def __init__(self):self.out=F(S(status=4,result=S(error_code=0,path=path())))
    def get_result_async(self):return self.out
class Client:
    def __init__(self):self.handle=Handle();self.ack=F(self.handle);self.sent=[]
    def server_is_ready(self):return True
    def send_goal_async(self,g):self.sent.append(g);return self.ack
class Node:
    def __init__(self):self.nodes=[("planner_server","/"),("observer","/")];self.client=Client()
    def get_node_names_and_namespaces(self):return self.nodes
def query(node,n,ns):
    return [(m.ACTION_NAME,[m.ACTION_TYPE])] if n=="planner_server" else []
def factory(node,atype,name):
    assert name==m.ACTION_NAME
    return node.client
class PlanningTests(unittest.TestCase):
    def validate(self,p=None,g=None):
        return m.validate_path(p if p is not None else path(),(1.5,0.),g if g is not None else grid(),2_000_000_000,2_200_000_000)
    def test_good_sampled_path(self):
        r=self.validate();self.assertTrue(r["passed"]);self.assertEqual(r["pose_count"],3);self.assertEqual(r["polyline_length_m"],1.)
    def test_bad_frame_and_old_stamp(self):
        p=path();p.poses[1].header.frame_id="odom";self.assertFalse(self.validate(p)["passed"])
        p=path();p.header=header(1_999_999_999);self.assertFalse(self.validate(p)["passed"])
    def test_bad_endpoint_and_nan(self):
        p=path();p.poses[-1].pose.position.x=3.;self.assertFalse(self.validate(p)["passed"])
        p=path();p.poses[1].pose.position.x=float("nan");self.assertFalse(self.validate(p)["passed"])
    def test_grid_occupied_unknown_and_wrong_geometry(self):
        g=grid();g.data=[100]*len(g.data);self.assertFalse(self.validate(g=g)["passed"])
        g=grid();g.data=[-1]*len(g.data);self.assertFalse(self.validate(g=g)["passed"])
        g=grid();g.info.origin.orientation.z=.5;self.assertFalse(self.validate(g=g)["passed"])
    def test_unbounded_and_empty_path(self):
        p=path();p.poses=[];self.assertFalse(self.validate(p)["passed"])
        p.poses=[point(1.5,0)]*4097;self.assertFalse(self.validate(p)["passed"])
    def tick(self,p,n,wall,clock=2_000_000_000,ready=True,fresh=True,pose=True):
        p.step(n,Action,factory,query,lambda:None,clock,(1.5,0.),grid(),{"stationary":ready},fresh,pose,wall)
    def test_single_goal_and_strict_success_hold(self):
        p=m.PlanningProbe();n=Node()
        self.tick(p,n,10_000_000_000);self.tick(p,n,10_010_000_000)
        self.assertEqual(len(n.client.sent),1);self.assertFalse(n.client.sent[0].use_start)
        self.assertEqual(n.client.sent[0].goal.pose.position.x,2.5)
        n.client.ack.ready=True;self.tick(p,n,10_020_000_000)
        n.client.handle.out.ready=True;self.tick(p,n,10_150_000_000,2_200_000_000)
        self.assertEqual(p.phase,"hold");self.assertFalse(p.report["passed"])
        self.tick(p,n,11_150_000_000,3_200_000_000)
        self.assertTrue(p.report["passed"]);self.assertEqual(len(n.client.sent),1)
    def pending_result(self,p=None,clock=2_005_000_000):
        probe=m.PlanningProbe();node=Node()
        if p is not None:node.client.handle.out.value.result.path=p
        self.tick(probe,node,10_000_000_000);self.tick(probe,node,10_010_000_000)
        node.client.ack.ready=True;self.tick(probe,node,10_020_000_000)
        node.client.handle.out.ready=True;self.tick(probe,node,10_025_000_000,clock)
        return probe,node
    def test_clock_lag_requires_observed_clock_confirmation(self):
        probe,node=self.pending_result()
        self.assertEqual(probe.phase,"clock_confirm")
        self.assertEqual(probe.report["clock_confirmation"]["clock_at_result_ns"],2_005_000_000)
        self.assertFalse(probe.report["path"]["checks"]["path_stamp_in_request_epoch"])
        self.tick(probe,node,10_050_000_000,2_099_999_999)
        self.assertEqual(probe.phase,"clock_confirm")
        self.tick(probe,node,10_060_000_000,2_100_000_000)
        self.assertEqual(probe.phase,"hold");self.assertTrue(probe.report["path"]["passed"])
        self.assertEqual(probe.report["clock_confirmation"]["validation_clock_ns"],2_100_000_000)
        self.tick(probe,node,11_060_000_000,3_100_000_000)
        self.assertTrue(probe.report["passed"]);self.assertEqual(len(node.client.sent),1)
    def test_clock_timeout_even_if_late_clock_catches_up(self):
        probe,node=self.pending_result()
        self.tick(probe,node,10_275_000_001,2_200_000_000)
        self.assertEqual(probe.report["blocker"],"path_clock_confirmation_timeout")
        self.assertFalse(probe.report["passed"]);self.assertEqual(len(node.client.sent),1)
    def test_clock_regression_and_lost_gate_rejected(self):
        probe,node=self.pending_result()
        self.tick(probe,node,10_050_000_000,2_004_999_999)
        self.assertEqual(probe.report["blocker"],"clock_regressed_during_confirmation")
        probe,node=self.pending_result()
        self.tick(probe,node,10_050_000_000,2_100_000_000,ready=False)
        self.assertEqual(probe.report["blocker"],"stationary_or_scan_gate_lost")
    def test_stale_or_invalid_future_result_never_deferred(self):
        p=path();p.header=header(1_999_999_999)
        probe,node=self.pending_result(p)
        self.assertEqual(probe.report["blocker"],"path_contract_failed")
        p=path();p.poses[-1].pose.position.x=3.
        probe,node=self.pending_result(p)
        self.assertEqual(probe.report["blocker"],"path_contract_failed")
    def test_endpoint_change_during_clock_confirmation_rejected(self):
        probe,node=self.pending_result()
        node.nodes.append(("planner_server","/"))
        self.tick(probe,node,10_050_000_000,2_100_000_000)
        self.assertEqual(probe.report["blocker"],"planner_endpoint_changed")
    def test_expired_or_lost_gate_has_no_retry(self):
        p=m.PlanningProbe();n=Node();self.tick(p,n,10_000_000_000);self.tick(p,n,10_010_000_000)
        self.tick(p,n,14_010_000_001);self.assertEqual(p.report["blocker"],"planning_wall_deadline_no_retry")
        self.tick(p,n,14_020_000_000);self.assertEqual(len(n.client.sent),1)
        p=m.PlanningProbe();n=Node();self.tick(p,n,10_000_000_000,ready=False)
        self.assertEqual(len(n.client.sent),0)
    def test_wrong_endpoint_and_stale_pose_refused(self):
        p=m.PlanningProbe();n=Node();n.nodes.append(("planner_server","/"))
        self.tick(p,n,10_000_000_000);self.tick(p,n,10_010_000_000)
        self.assertEqual(p.report["blocker"],"planner_endpoint_not_unique")
        self.assertEqual(len(n.client.sent),0)
        p=m.PlanningProbe();n=Node();self.tick(p,n,10_000_000_000,pose=False)
        self.assertEqual(len(n.client.sent),0)
    def test_flags_require_ci(self):
        with patch.dict(os.environ,{"WAREHOUSE_PLAN_ONLY":"0"},clear=True):self.assertFalse(stationary.planning_enabled())
        with patch.dict(os.environ,{"WAREHOUSE_PLAN_ONLY":"1"},clear=True):
            with self.assertRaises(RuntimeError):stationary.planning_enabled()
        with patch.dict(os.environ,{"WAREHOUSE_PLAN_ONLY":"1","GITHUB_ACTIONS":"true"},clear=True):self.assertTrue(stationary.planning_enabled())
        with patch.dict(os.environ,{"WAREHOUSE_PLAN_ONLY":"invalid"},clear=True):
            with self.assertRaises(RuntimeError):stationary.planning_enabled()
    def test_native_action_types(self):
        try:
            from nav2_msgs.action import ComputePathToPose
            from rclpy.serialization import serialize_message,deserialize_message
        except ImportError:
            if os.environ.get("REQUIRE_TYPED_PRIOR_TEST")=="1":self.fail("native planning action required")
            self.skipTest("ROS native action unavailable on offline host; CI requires it")
        goal=ComputePathToPose.Goal();goal.goal.header.frame_id="map"
        goal.goal.pose.position.x=2.5;goal.goal.pose.orientation.w=1.
        goal.planner_id="GridBased";goal.use_start=False
        restored=deserialize_message(serialize_message(goal),ComputePathToPose.Goal)
        self.assertEqual(restored.goal.pose.position.x,2.5);self.assertFalse(restored.use_start)
        res=ComputePathToPose.Result();res.path.header.frame_id="map"
        self.assertEqual(deserialize_message(serialize_message(res),ComputePathToPose.Result).path.header.frame_id,"map")
if __name__=="__main__":unittest.main(verbosity=2)
