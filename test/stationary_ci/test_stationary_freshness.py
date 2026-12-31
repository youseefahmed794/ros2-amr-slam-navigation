"""Offline freshness/epoch guards and native Empty service type contract."""
import os,unittest,importlib.util
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch
spec=importlib.util.spec_from_file_location("stationary_fresh",Path(__file__).parent/"stationary.py")
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
class Empty:
    class Request:pass
    class Response:pass
class Future:
    def __init__(self):self.ack=False
    def done(self):return self.ack
    def result(self):return Empty.Response()
class Client:
    def __init__(self):self.calls=[];self.ready=True
    def service_is_ready(self):return self.ready
    def call_async(self,msg):
        assert isinstance(msg,Empty.Request)
        f=Future();self.calls.append(f);return f
class Node:
    def __init__(self):self.services=1;self.clients=0;self.client=Client();self.correct=True
    def get_publishers_info_by_topic(self,topic):
        return [S(node_name="amcl",node_namespace="/",topic_type="geometry_msgs/msg/PoseWithCovarianceStamped")]
    def count_services(self,service):assert service=="/request_nomotion_update";return self.services
    def get_service_names_and_types_by_node(self,name,ns):
        assert (name,ns)==("amcl","/")
        return [("/request_nomotion_update",["std_srvs/srv/Empty" if self.correct else "wrong"])]
    def count_clients(self,service):return self.clients
    def create_client(self,factory,service):
        assert factory is Empty and service=="/request_nomotion_update";self.clients+=1;return self.client
def msg(stamp):
    return S(header=S(frame_id="map",stamp=S(sec=stamp//10**9,nanosec=stamp%10**9)),pose=S(covariance=[.01]*36))
class FreshTests(unittest.TestCase):
    def pose(self,f,stamp,now,valid=True):
        with patch.object(m.time,"monotonic_ns",return_value=now):f.pose_seen(msg(stamp),valid)
    def tick(self,f,n,sim,wall,clock_fault=False,scan=True,tf=True,ready=None):
        with patch.object(m,"verify_prior_environment"),patch.object(m.time,"monotonic_ns",return_value=wall):
            f.step(n,Empty,sim,clock_fault,scan,tf,ready if ready is not None else {"valid":True},wall)
    def setup_pair(self):
        f=m.StationaryFreshnessExperiment();n=Node()
        self.pose(f,1_000_000_000,10_000_000_000)
        f.scan_seen(msg(1_000_000_000),True)
        return f,n
    def test_duplicate_does_not_refresh_receipt(self):
        f,n=self.setup_pair();self.pose(f,1_000_000_000,11_900_000_000)
        self.assertEqual(f.pose_unique,1);self.assertEqual(f.pose_duplicates,1)
        self.assertEqual(f.latest_pose["receipt_monotonic_ns"],10_000_000_000)
        self.assertFalse(f.fresh(1_000_000_000,11_900_000_000))
    def test_strict_age_and_future(self):
        f,n=self.setup_pair();self.assertTrue(f.fresh(2_000_000_000,11_000_000_000))
        self.assertFalse(f.fresh(2_000_000_001,11_000_000_000));self.assertFalse(f.fresh(999_999_999,10_000_000_000))
        self.assertFalse(f.fresh(1_000_000_000,11_000_000_001))
    def test_source_regression(self):
        f,n=self.setup_pair();f.scan_seen(msg(999_999_999),True)
        self.assertTrue(f.epoch_fault);f.begin_hold(1_000_000_000,10_000_000_000)
        self.assertEqual(f.phase,"failed")
        f,n=self.setup_pair();self.pose(f,999_999_999,10_500_000_000)
        self.assertTrue(f.epoch_fault)
    def test_passive_stale_is_not_gate_failure(self):
        f,n=self.setup_pair();f.begin_hold(1_000_000_000,10_000_000_000)
        for i in range(1,51):f.scan_seen(msg(1_000_000_000+i*100_000_000),True)
        self.tick(f,n,6_000_000_000,15_000_000_000,tf=False)
        self.assertEqual(f.phase,"request_ready");self.assertIsNone(f.blocker)
        self.assertEqual(f.passive["new_unique_scans"],50);self.assertEqual(f.passive["new_unique_poses"],0)
        self.assertIn("not_localization_failure",f.passive["assessment"])
        self.assertEqual(len(n.client.calls),0)
    def test_passive_needs_scan_progression(self):
        f,n=self.setup_pair();f.begin_hold(1_000_000_000,10_000_000_000)
        self.tick(f,n,6_000_000_000,15_000_000_000)
        self.assertEqual(f.blocker,"passive_scan_progression_not_verified")
    def test_passive_fresh_skip_service(self):
        f,n=self.setup_pair();f.begin_hold(1_000_000_000,10_000_000_000)
        for i in range(1,51):
            stamp=1_000_000_000+i*100_000_000;wall=10_000_000_000+i*100_000_000
            f.scan_seen(msg(stamp),True)
            if i%5==0:self.pose(f,stamp,wall)
            self.tick(f,n,stamp,wall)
        self.assertTrue(f.completed);self.assertEqual(f.mode,"passive")
        self.assertEqual(len(n.client.calls),0)
    def test_two_distinct_requested_epochs(self):
        f,n=self.setup_pair();f.phase="request_ready"
        f.scan_seen(msg(2_900_000_000),True)
        self.tick(f,n,3_000_000_000,12_000_000_000);self.assertEqual(n.clients,1)
        self.tick(f,n,3_000_000_000,12_050_000_000);self.assertEqual(len(n.client.calls),1)
        # A retained retry and a delayed source at request time must not count.
        self.pose(f,1_000_000_000,12_060_000_000)
        self.pose(f,3_000_000_000,12_070_000_000)
        n.client.calls[0].ack=True;self.tick(f,n,3_100_000_000,12_100_000_000)
        self.assertEqual(f.phase,"await_epoch")
        f.scan_seen(msg(3_200_000_000),True);self.pose(f,3_200_000_000,12_200_000_000)
        self.tick(f,n,3_200_000_000,12_200_000_000)
        self.assertEqual(f.phase,"between");self.assertTrue(f.epochs[0]["success"])
        f.scan_seen(msg(5_200_000_000),True)
        self.tick(f,n,5_200_000_000,14_200_000_000);self.assertEqual(len(n.client.calls),2)
        n.client.calls[1].ack=True;f.scan_seen(msg(5_300_000_000),True);self.pose(f,5_300_000_000,14_300_000_000)
        self.tick(f,n,5_300_000_000,14_300_000_000)
        self.assertTrue(f.completed);self.assertEqual(f.mode,"two_explicit_nomotion_updates")
        self.assertEqual(f.request_attempts,2);self.assertFalse(f.report()["continuous_freshness_observed_during_sampled_hold"])
    def test_no_ack_timeout_no_retry(self):
        f,n=self.setup_pair();f.phase="request_ready";self.tick(f,n,3_000_000_000,12_000_000_000);self.tick(f,n,3_000_000_000,12_050_000_000)
        f.scan_seen(msg(3_200_000_000),True);self.pose(f,3_200_000_000,12_200_000_000)
        self.tick(f,n,7_100_000_000,16_100_000_000)
        self.assertEqual(f.blocker,"nomotion_epoch_timeout_no_retry")
        self.tick(f,n,7_200_000_000,16_200_000_000);self.assertEqual(len(n.client.calls),1)
    def test_wrong_service_or_extra_client(self):
        f,n=self.setup_pair();f.phase="request_ready";n.correct=False
        self.tick(f,n,3_000_000_000,12_000_000_000);self.assertEqual(f.blocker,"ambiguous_nomotion_service")
        f,n=self.setup_pair();f.phase="request_ready";n.clients=1
        self.tick(f,n,3_000_000_000,12_000_000_000);self.assertEqual(f.blocker,"unexpected_nomotion_client")
    def test_stop_on_gate_or_clock_loss(self):
        f,n=self.setup_pair();f.phase="request_ready"
        self.tick(f,n,3_000_000_000,12_000_000_000,ready={"safe":False})
        self.assertEqual(f.blocker,"original_readiness_gate_lost")
        f,n=self.setup_pair();f.phase="request_ready"
        self.tick(f,n,3_000_000_000,12_000_000_000,clock_fault=True)
        self.assertEqual(f.blocker,"clock_or_source_epoch_fault")
    def test_changed_endpoint_after_ack_refused(self):
        f,n=self.setup_pair();f.phase="request_ready"
        self.tick(f,n,3_000_000_000,12_000_000_000);self.tick(f,n,3_000_000_000,12_050_000_000)
        n.client.calls[0].ack=True;n.services=2
        f.scan_seen(msg(3_100_000_000),True);self.pose(f,3_100_000_000,12_100_000_000)
        self.tick(f,n,3_100_000_000,12_100_000_000)
        self.assertEqual(f.blocker,"epoch_endpoint_identity_not_unique")
    def test_stale_new_receipt_not_accepted(self):
        f,n=self.setup_pair();f.phase="request_ready"
        self.tick(f,n,3_000_000_000,12_000_000_000);self.tick(f,n,3_000_000_000,12_050_000_000)
        n.client.calls[0].ack=True
        f.scan_seen(msg(4_500_000_000),True);self.pose(f,3_100_000_000,12_100_000_000)
        self.tick(f,n,4_500_000_000,13_500_000_000)
        self.assertEqual(f.phase,"await_epoch");self.assertFalse(f.epochs[0]["success"])
    def test_native_empty_service_contract(self):
        try:
            from std_srvs.srv import Empty as ActualEmpty
            from rclpy.serialization import serialize_message,deserialize_message
        except ImportError:
            if os.environ.get("REQUIRE_TYPED_PRIOR_TEST")=="1":self.fail("native Empty contract required")
            self.skipTest("ROS native service unavailable on offline host; required in CI")
        for cls in (ActualEmpty.Request,ActualEmpty.Response):
            self.assertIsInstance(deserialize_message(serialize_message(cls()),cls),cls)
if __name__=="__main__":unittest.main(verbosity=2)
