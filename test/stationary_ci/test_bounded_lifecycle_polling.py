"""Pure rate/age/one-pending tests with fake monotonic clock and service futures."""
import unittest,importlib.util
from pathlib import Path
from types import SimpleNamespace as S
spec=importlib.util.spec_from_file_location("stationary_poll",Path(__file__).parent/"stationary.py")
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
class Clock:
    def __init__(self):self.ns=0
    def __call__(self):return self.ns
class Future:
    def __init__(self):self.complete=False;self.value=S(current_state=S(label="active"));self.error=None
    def done(self):return self.complete
    def result(self):
        if self.error:raise self.error
        return self.value
class Client:
    def __init__(self,clock):self.clock=clock;self.calls=[];self.ready=True
    def service_is_ready(self):return self.ready
    def call_async(self,request):
        f=Future();self.calls.append((self.clock(),f));return f
class Timeline:
    def __init__(self):self.requests=[];self.responses=[]
    def request(self,name):self.requests.append(name)
    def response(self,name,state):self.responses.append((name,state))
class PollTests(unittest.TestCase):
    def setup_poll(self,names=("amcl",),defer=None):
        clock=Clock();clients={n:Client(clock) for n in names};timeline=Timeline()
        p=m.BoundedLifecyclePoller(clients,lambda:object(),timeline,clock=clock,defer_ns_by_node=defer)
        return p,clients,timeline,clock
    def test_exact_two_hz_and_no_catch_up(self):
        p,cs,t,c=self.setup_poll();client=cs["amcl"]
        p.step();client.calls[-1][1].complete=True
        c.ns=499_999_999;self.assertEqual(p.step(),{"amcl":"active"})
        self.assertEqual(len(client.calls),1)
        c.ns=500_000_000;p.step();self.assertEqual(len(client.calls),2)
        client.calls[-1][1].complete=True
        c.ns=5_000_000_000;p.step()
        self.assertEqual(len(client.calls),3);self.assertEqual([s for s,f in client.calls],[0,500_000_000,5_000_000_000])
    def test_pending_future_never_overlaps_or_retries(self):
        p,cs,t,c=self.setup_poll();client=cs["amcl"];p.step()
        for i in range(1,100):c.ns=i*100_000_000;p.step()
        self.assertEqual(len(client.calls),1);self.assertEqual(len(p.pending),1)
        self.assertEqual(p.report()["pending_age_ns"],{"amcl":9_900_000_000})
    def test_stale_state_removed_while_new_request_pending(self):
        p,cs,t,c=self.setup_poll();client=cs["amcl"];p.step();client.calls[0][1].complete=True
        c.ns=500_000_000;self.assertEqual(p.step(),{"amcl":"active"})
        self.assertEqual(len(client.calls),2)
        c.ns=1_000_000_000;self.assertEqual(p.step(),{"amcl":"active"})
        c.ns=1_000_000_001;self.assertEqual(p.step(),{})
        self.assertEqual(len(client.calls),2);self.assertFalse(p.report()["last_responses"]["amcl"]["current"])
    def test_late_response_not_relabelled_fresh(self):
        p,cs,t,c=self.setup_poll();client=cs["amcl"];p.step();client.calls[0][1].complete=True
        c.ns=2_000_000_000
        self.assertEqual(p.step(),{});self.assertEqual(len(client.calls),2)
        self.assertEqual(p.report()["last_responses"]["amcl"]["request_age_ns"],2_000_000_000)
        client.calls[1][1].complete=True;c.ns+=100_000_000
        self.assertEqual(p.step(),{"amcl":"active"})
    def test_service_absence_no_burst(self):
        p,cs,t,c=self.setup_poll();client=cs["amcl"];client.ready=False
        for i in range(20):c.ns=i*500_000_000;p.step()
        self.assertEqual(len(client.calls),0)
        client.ready=True;p.step();self.assertEqual(len(client.calls),1)
        p.step();self.assertEqual(len(client.calls),1)
    def test_clock_regression_fails(self):
        p,cs,t,c=self.setup_poll();c.ns=100;p.step();c.ns=99
        with self.assertRaises(RuntimeError):p.step()
    def test_unknown_response_is_not_active(self):
        p,cs,t,c=self.setup_poll();client=cs["amcl"];p.step();client.calls[0][1].value=None;client.calls[0][1].complete=True
        c.ns=200_000_000;self.assertEqual(p.step(),{"amcl":"unknown"})
        self.assertFalse(all(p.step().get(n)=="active" for n in cs))
    def test_future_error_fail_closed(self):
        p,cs,t,c=self.setup_poll();client=cs["amcl"];p.step();client.calls[0][1].error=RuntimeError("fixture");client.calls[0][1].complete=True
        c.ns=100_000_000
        with self.assertRaises(RuntimeError):p.step()
        self.assertEqual(len(client.calls),1)
    def test_55_seconds_five_nodes_bounded(self):
        p,cs,t,c=self.setup_poll(("amcl","map_server","planner_server","controller_server","bt_navigator"))
        for i in range(5501):
            c.ns=i*10_000_000
            for client in cs.values():
                if client.calls:client.calls[-1][1].complete=True
            p.step()
        expected=111  # t=0,0.5,...55.0 inclusive
        self.assertEqual(sum(len(x.calls) for x in cs.values()),expected*5)
        for n,client in cs.items():
            self.assertEqual(len(client.calls),expected)
            self.assertTrue(all(b[0]-a[0]>=500_000_000 for a,b in zip(client.calls,client.calls[1:])))
            self.assertEqual(p.report()["requests"][n],expected)
        self.assertEqual(len(p.pending),5)
    def test_navigation_quiet_window_preserves_localization_and_gate(self):
        names=("amcl","map_server","planner_server","controller_server","bt_navigator")
        deferred={n:8_000_000_000 for n in names[2:]}
        p,cs,t,c=self.setup_poll(names,deferred)
        self.assertEqual(p.step(),{})
        for n in names[:2]:
            self.assertEqual(len(cs[n].calls),1)
            cs[n].calls[0][1].complete=True
        c.ns=1
        self.assertEqual(p.step(),{"amcl":"active","map_server":"active"})
        c.ns=7_999_999_999
        self.assertFalse(any(n in p.step() for n in names[2:]))
        self.assertTrue(all(not cs[n].calls for n in names[2:]))
        c.ns=8_000_000_000;p.step()
        for n in names[2:]:
            self.assertEqual([ns for ns,_ in cs[n].calls],[8_000_000_000])
            self.assertEqual(p.report()["first_request_elapsed_ns"][n],8_000_000_000)
        for n in names[:2]:
            self.assertEqual(p.report()["first_request_elapsed_ns"][n],0)
        p.step()
        self.assertTrue(all(len(cs[n].calls)==1 for n in names[2:]))
    def test_delayed_unavailable_service_never_catches_up(self):
        p,cs,t,c=self.setup_poll(("planner_server",),{"planner_server":8_000_000_000})
        p.step();cs["planner_server"].ready=False;c.ns=10_000_000_000;p.step()
        self.assertEqual(cs["planner_server"].calls,[])
        c.ns=30_000_000_000;cs["planner_server"].ready=True;p.step();p.step()
        self.assertEqual(len(cs["planner_server"].calls),1)
        self.assertEqual(p.report()["first_request_elapsed_ns"]["planner_server"],30_000_000_000)
    def test_deferral_rejects_unknown_and_invalid(self):
        for invalid in ({"missing":8},{"amcl":-1},{"amcl":True},{"amcl":1.5}):
            with self.subTest(invalid=invalid),self.assertRaises(ValueError):
                self.setup_poll(defer=invalid)
    def test_ab_condition_is_exact_and_bounded(self):
        self.assertEqual(m.navigation_startup_deferral_ns("0"),0)
        self.assertEqual(m.navigation_startup_deferral_ns("8"),8_000_000_000)
        for value in ("", "1", "08", "8.0", "-1", "9", None, 0, 8):
            with self.subTest(value=value),self.assertRaises(ValueError):
                m.navigation_startup_deferral_ns(value)
    def test_ab_baseline_keeps_all_five_clients_eligible(self):
        names=("amcl","map_server","planner_server","controller_server","bt_navigator")
        p,cs,t,c=self.setup_poll(names,{n:m.navigation_startup_deferral_ns("0") for n in names[2:]})
        p.step()
        self.assertTrue(all(len(cs[n].calls)==1 for n in names))
        self.assertTrue(all(p.report()["first_request_elapsed_ns"][n]==0 for n in names))
if __name__=="__main__":unittest.main(verbosity=2)
