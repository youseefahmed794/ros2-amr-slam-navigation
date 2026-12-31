"""Exercise the installed pure adapter with deterministic fake futures."""
import unittest
from types import SimpleNamespace as S
from amr_slam_navigation.runtime_guard_adapter import Witness, observe_action, goal_id
from amr_slam_navigation.runtime_validation import LIMITS
from amr_slam_navigation.runtime_guard_contract import SECOND, MAX_AGE, LIFECYCLE

GOAL=list(range(1,17))
class Clock:
    def __init__(self):self.t=SECOND
    def now(self):return self.t
    def pump(self):self.t+=SECOND//10
class Future:
    def __init__(self,clock,ready,value):self.clock=clock;self.ready=ready;self.value=value
    def done(self):return self.clock.now()>=self.ready
    def result(self):
        assert self.done()
        return self.value
class Handle:
    def __init__(self,clock,status=4,error=0,cancel_code=0,ids=None,terminal_delay=SECOND,
                 cancel_terminal=True):
        self.clock=clock;self.goal_id=S(uuid=GOAL);self.accepted=True;self.cancels=0
        self.result=Future(clock,clock.now()+terminal_delay,S(status=status,result=S(error_code=error,error_msg="")))
        self.cancel_code=cancel_code;self.ids=[GOAL] if ids is None else ids
        self.cancel_terminal=cancel_terminal
    def get_result_async(self):return self.result
    def cancel_goal_async(self):
        self.cancels+=1
        if self.cancel_terminal:
            self.result.ready=self.clock.now()+SECOND//5
            self.result.value=S(status=5,result=S(error_code=0,error_msg=""))
        return Future(self.clock,self.clock.now()+SECOND//10,S(
            return_code=self.cancel_code,goals_canceling=[S(goal_id=S(uuid=i)) for i in self.ids]))

class Tests(unittest.TestCase):
    def run_case(self, abort_at=None, acceptance_delay=0, goal_timeout=2*SECOND, **kw):
        c=Clock();h=Handle(c,**kw);sent=[]
        def send():
            sent.append(1)
            return Future(c,c.now()+acceptance_delay,h)
        def problem():return "guard lost" if abort_at is not None and c.now()>=abort_at else None
        r=observe_action(send,c.pump,problem,c.now,goal_timeout)
        return r,h,len(sent)
    def test_normal_success(self):
        r,h,n=self.run_case()
        self.assertTrue(r["normal_terminal_verified"]);self.assertEqual(n,1);self.assertEqual(h.cancels,0)
    def test_error_code_blocks_success(self):
        r,h,n=self.run_case(error=1)
        self.assertFalse(r["normal_terminal_verified"])
    def test_guard_before_send(self):
        r,h,n=self.run_case(abort_at=SECOND)
        self.assertEqual(n,0);self.assertFalse(r["request_sent"])
    def test_guard_lost_during_acceptance_cancels_once(self):
        r,h,n=self.run_case(abort_at=SECOND+SECOND//5,acceptance_delay=SECOND//2,terminal_delay=20*SECOND)
        self.assertEqual(n,1);self.assertEqual(h.cancels,1)
        self.assertTrue(r["cancel_verified"]);self.assertFalse(r["normal_terminal_verified"])
    def test_cancel_ack_missing_terminal_never_success(self):
        r,h,n=self.run_case(abort_at=SECOND+SECOND//5,terminal_delay=30*SECOND,cancel_terminal=False)
        self.assertTrue(r["cancel_acknowledged"]);self.assertFalse(r["terminal_canceled"])
        self.assertFalse(r["cancel_verified"]);self.assertEqual(h.cancels,1)
    def test_rejected_or_wrong_id_cancel_never_verified(self):
        for kw in ({"cancel_code":1},{"ids":[list(range(2,18))]}):
            with self.subTest(kw=kw):
                r,h,n=self.run_case(abort_at=SECOND+SECOND//5,terminal_delay=30*SECOND,**kw)
                self.assertFalse(r["cancel_acknowledged"]);self.assertTrue(r["terminal_canceled"])
                self.assertFalse(r["cancel_verified"])
    def test_acceptance_unknown_never_retry(self):
        r,h,n=self.run_case(acceptance_delay=20*SECOND)
        self.assertTrue(r["acceptance_uncertain"]);self.assertEqual(n,1);self.assertEqual(h.cancels,0)
    def test_deadline_cancel(self):
        r,h,n=self.run_case(goal_timeout=SECOND//2,terminal_delay=30*SECOND)
        self.assertTrue(r["cancel_verified"]);self.assertEqual(r["safety_abort"],"navigation deadline exceeded")
    def test_duplicate_clock_does_not_refresh(self):
        w=Witness();w.clock_sample(1,1);w.clock_sample(2,2);w.clock_sample(2,MAX_AGE+3)
        self.assertEqual(w.clock.receipt,2);w.clock_sample(1,MAX_AGE+4);self.assertTrue(w.clock_fault)
    def test_stale_lifecycle_and_samples(self):
        w=Witness();w.clock_sample(1,1);w.clock_sample(2,2)
        for name in LIFECYCLE:w.lifecycle_reply(name,3,"active",1,2)
        w.sample("scan",1,1,True);w.sample("scan",1,MAX_AGE+3,True)
        self.assertFalse(w.current_streams(MAX_AGE+3,["scan"]))
        self.assertFalse(w.lifecycle_current(MAX_AGE+3,LIFECYCLE))
    def test_unstamped_commands_are_receipts_only(self):
        w=Witness();w.record_stop=True
        for i in range(5):
            at=SECOND+i*SECOND//2
            w.clock_sample(at,at);w.collect_command(at,(0.,0.));w.collect_truth(at,at,(0.,0.))
        evidence=w.stop_report(SECOND,3*SECOND,LIMITS)
        self.assertTrue(evidence["observed_stop"]);self.assertFalse(evidence["command_source_timestamp_available"])
        w.commands=[];self.assertFalse(w.stop_report(SECOND,3*SECOND,LIMITS)["observed_stop"])
    def test_nonfinite_or_overflow_stops_not_verified(self):
        w=Witness();w.record_stop=True
        for i in range(5):
            at=SECOND+i*SECOND//2
            w.clock_sample(at,at);w.collect_command(at,(0.,0.));w.collect_truth(at,at,(0.,0.))
        w.commands[2]=(2*SECOND,(float("nan"),0.))
        self.assertFalse(w.stop_report(SECOND,3*SECOND,LIMITS)["observed_stop"])
    def test_uuid_validation(self):
        self.assertEqual(goal_id(S(uuid=GOAL)),bytes(GOAL))
        self.assertIsNone(goal_id(S(uuid=[0]*16)))
        self.assertIsNone(goal_id(S(uuid=[True]*16)))
        self.assertIsNone(goal_id(S(uuid=[1.0]*16)))
        self.assertIsNone(goal_id(S(uuid=[256]*16)))
        self.assertIsNone(goal_id(S(uuid=[-1]*16)))
        self.assertIsNone(goal_id(S(uuid=[1]*15)))
if __name__=="__main__":unittest.main()
