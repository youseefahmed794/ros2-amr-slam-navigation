"""Pure audit-helper tests; signals are mocked, no ROS or process creation."""
import io,os,signal,unittest,importlib.util
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch,Mock
spec=importlib.util.spec_from_file_location("stationary_lifecycle",Path(__file__).parent/"stationary.py")
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
class TestLifecycleDiagnostic(unittest.TestCase):
    def test_timeline_pending_latency_transition(self):
        with patch.object(m.time,"monotonic_ns",side_effect=[1000,1100,1200,1300,1400,1500,1600]):
            d=m.LifecycleTimeline(["amcl"])
            d.request("amcl")
            self.assertEqual(d.report()["nodes"]["amcl"]["pending_age_ns"],100)
            d.response("amcl","inactive")
            d.request("amcl");d.response("amcl","inactive")
            r=d.report()["nodes"]["amcl"]
        self.assertEqual(r["requests"],2);self.assertEqual(r["responses"],2)
        self.assertEqual(r["max_response_latency_ns"],200)
        self.assertEqual(len(r["transitions"]),1);self.assertEqual(r["last_state"],"inactive")
        self.assertIsNone(r["pending_age_ns"])
    def test_transition_bound(self):
        d=m.LifecycleTimeline(["amcl"])
        for i in range(40):
            d.request("amcl");d.response("amcl",str(i))
        d.request("amcl");d.response("amcl","39")
        r=d.report()["nodes"]["amcl"]
        self.assertEqual(len(r["transitions"]),32);self.assertEqual(r["transition_overflow"],8)
    def test_owned_process_filter_and_zombies(self):
        fake=S(stdout=" 10 1 10 10 Ss leader\n 11 10 10 10 Z helper\n 20 1 20 20 R unrelated\n")
        with patch.object(m.subprocess,"run",return_value=fake):r=m.owned_group_snapshot(10)
        self.assertEqual(r["members_total"],2);self.assertEqual(r["zombie_count"],1)
        self.assertEqual(r["nonzombie_count"],1)
        self.assertEqual([x["pid"] for x in r["members"]],[10,11])
    def test_empty_or_failed_snapshot(self):
        with patch.object(m.subprocess,"run",return_value=S(stdout="20 1 20 20 R other\n")):
            self.assertEqual(m.owned_group_snapshot(10)["members_total"],0)
        with patch.object(m.subprocess,"run",side_effect=RuntimeError("fixture")):
            self.assertEqual(m.owned_group_snapshot(10),{"snapshot_error_type":"RuntimeError"})
    def test_zombie_group_does_not_weaken_stop_gate(self):
        proc=S(pid=1234,poll=lambda:0,returncode=0)
        trace=[]
        with patch.object(m,"group_alive",return_value=True),patch.object(m,"owned_group_snapshot",return_value={"nonzombie_count":0,"zombie_count":1}),patch.object(m.os,"killpg") as kill,patch.object(m.time,"monotonic",side_effect=[0,20,20,40,40,60]):
            self.assertFalse(m.stop_group(proc,trace))
        self.assertEqual([c.args for c in kill.call_args_list],[(1234,signal.SIGINT),(1234,signal.SIGTERM),(1234,signal.SIGKILL)])
        self.assertEqual(trace[-1]["stage"],"final_before_stop_gate")
    def test_group_absent_no_signal(self):
        proc=S(pid=1234,poll=lambda:0,returncode=0)
        trace=[]
        with patch.object(m,"group_alive",return_value=False),patch.object(m,"owned_group_snapshot",return_value={"members_total":0}),patch.object(m.os,"killpg") as kill:
            self.assertTrue(m.stop_group(proc,trace))
        kill.assert_not_called();self.assertEqual(len(trace),1)
    def test_snapshot_small_bytes(self):
        source=b"start\nend\n";f=io.BytesIO(source);f.fileno=lambda:7
        path=S(open=lambda *x:f);dest=Mock()
        with patch.object(m.os,"fstat",return_value=S(st_size=len(source))):
            r=m.snapshot_launch_before_cleanup(path,dest)
        dest.write_bytes.assert_called_once_with(source)
        self.assertEqual(r["gap_bytes"],0);self.assertTrue(r["captured_before_runner_cleanup_signals"])
    def test_snapshot_large_bounds(self):
        source=b"A"*65536+b"B"*100+b"C"*65536
        f=io.BytesIO(source);f.fileno=lambda:7;path=S(open=lambda *x:f);dest=Mock()
        with patch.object(m.os,"fstat",return_value=S(st_size=len(source))):
            r=m.snapshot_launch_before_cleanup(path,dest)
        self.assertEqual(r["head_bytes"],65536);self.assertEqual(r["tail_bytes"],65536)
        self.assertEqual(r["gap_bytes"],100)
        captured=dest.write_bytes.call_args.args[0]
        self.assertEqual(captured,b"A"*65536+b"\n=== bounded gap omitted ===\n"+b"C"*65536)
if __name__=="__main__":unittest.main(verbosity=2)
