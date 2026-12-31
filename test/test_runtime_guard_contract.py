"""Offline failure-injection fixtures, not live runtime verification."""
from dataclasses import replace
import unittest
from amr_slam_navigation.runtime_validation import LIMITS
from amr_slam_navigation.runtime_guard_contract import (
    SECOND, MAX_AGE, LIFECYCLE, STREAMS, Sample, Lifecycle, Ack, Result,
    readiness, cancellation, normal_terminal, stopped_evidence,
)

NOW = 10 * SECOND
SIM = 7 * SECOND
GOAL = bytes(range(1, 17))
OTHER = bytes(range(2, 18))

def snapshot():
    return dict(now=NOW, previous_clock=Sample(SIM-100, NOW-100),
                clock=Sample(SIM, NOW), lifecycle={
                    name: Lifecycle(3, "active", NOW-100, NOW-50) for name in LIFECYCLE},
                streams={name: Sample(SIM-100, NOW-50) for name in STREAMS},
                endpoint_attributed=True, existing_checks_passed=True)

def parameterize(names, values):
    """Use one independent unittest method per declared synthetic case."""
    def decorate(fn):
        fn._fixture_cases = (names.split(","), values)
        return fn
    return decorate

def test_good_readiness():
    assert all(readiness(**snapshot()).values())

@parameterize("key", ["endpoint_attributed", "existing_checks_passed"])
def test_original_or_endpoint_gate_not_bypassed(key):
    s=snapshot();s[key]=False
    assert not all(readiness(**s).values())

@parameterize("clock", [
    Sample(SIM-100, NOW), Sample(SIM-101, NOW),
    Sample(SIM, NOW+1), Sample(SIM, NOW-MAX_AGE-1),
    Sample(SIM, NOW, False),
])
def test_clock_duplicates_regression_stale_or_future_refused(clock):
    s=snapshot();s["clock"]=clock
    assert not readiness(**s)["observed_clock_advancing"]

@parameterize("state", [
    Lifecycle(2,"inactive",NOW-100,NOW-50),
    Lifecycle(3,"active",NOW-MAX_AGE-1,NOW-50),
    Lifecycle(3,"active",NOW-100,NOW+1),
    Lifecycle(3,"active",NOW-50,NOW-100),
    Lifecycle(3,"active",NOW-100,NOW-50,True),
    Lifecycle(True,"active",NOW-100,NOW-50),
    None,
])
def test_stale_unresolved_or_malformed_lifecycle_refused(state):
    s=snapshot();s["lifecycle"]["planner_server"]=state
    assert not readiness(**s)["lifecycle:planner_server"]

@parameterize("sample", [
    Sample(SIM-MAX_AGE-1,NOW-1), Sample(SIM+1,NOW-1),
    Sample(SIM-1,NOW-MAX_AGE-1), Sample(SIM-1,NOW+1),
    Sample(SIM-1,NOW-1,False), None,
])
def test_amcl_source_and_receipt_age_independent(sample):
    s=snapshot();s["streams"]["amcl_pose"]=sample
    assert not readiness(**s)["fresh:amcl_pose"]

def test_all_streams_required():
    s=snapshot();del s["streams"]["imu"]
    assert not readiness(**s)["fresh:imu"]

def ack(**kwargs):
    return replace(Ack(0,(GOAL,),NOW+5),**kwargs)

def terminal(**kwargs):
    return replace(Result(GOAL,5,0,NOW+10),**kwargs)

@parameterize("a,r", [
    (ack(),None), (None,terminal()),
    (ack(return_code=1),terminal()), (ack(goal_ids=()),terminal()),
    (ack(goal_ids=(OTHER,)),terminal()), (ack(goal_ids=(GOAL,OTHER)),terminal()),
    (ack(goal_ids=(GOAL,GOAL)),terminal()), (ack(receipt=NOW-1),terminal()),
    (ack(receipt=NOW+101),terminal()), (ack(),terminal(goal_id=OTHER)),
    (ack(),terminal(status=3)), (ack(),terminal(status=4)),
    (ack(),terminal(status=6)), (ack(),terminal(receipt=NOW-1)),
    (ack(),terminal(receipt=NOW+101)),
])
def test_cancel_ack_does_not_prove_terminal_cancellation(a,r):
    assert not cancellation(GOAL,NOW,NOW+100,a,r)["cancel_verified"]

def test_ack_and_terminal_are_independent_asynchronous_evidence():
    assert cancellation(GOAL,NOW,NOW+100,ack(),terminal())["cancel_verified"]
    assert cancellation(GOAL,NOW,NOW+100,ack(receipt=NOW+10),
                        terminal(receipt=NOW+5))["cancel_verified"]

def test_invalid_goal_id_rejected():
    empty=bytes(16)
    assert not cancellation(empty,NOW,NOW+100,ack(goal_ids=(empty,)),
                            terminal(goal_id=empty))["cancel_verified"]

@parameterize("r,abort", [
    (terminal(status=4,error_code=1),False),
    (terminal(status=4),True),
    (terminal(status=5),False),
    (terminal(status=4,goal_id=OTHER),False),
    (terminal(status=4,receipt=NOW+101),False),
    (None,False),
])
def test_normal_terminal_requires_correct_id_status_code_and_no_abort(r,abort):
    assert not normal_terminal(GOAL,NOW,NOW+100,r,abort)

def test_good_normal_terminal():
    assert normal_terminal(GOAL,NOW,NOW+100,terminal(status=4),False)

def hold():
    return [(Sample(SIM+i*SECOND//2,NOW+i*SECOND//2),(0.,0.),
             Sample(SIM+i*SECOND//2,NOW+i*SECOND//2),(0.,0.))
            for i in range(5)]

def stopped(rows):
    return stopped_evidence(rows,NOW,NOW+2*SECOND,SIM+2*SECOND,LIMITS)

def test_observed_stop_requires_coverage():
    assert stopped(hold())
    assert not stopped([])
    assert not stopped(hold()[-1:])
    assert not stopped(hold()[1:])

@parameterize("failure", ["cmd","truth","nan","huge_int","bool_value","repeat_cmd","repeat_truth",
                                     "gap","future","preterminal","invalid"])
def test_stop_never_inferred_from_stale_or_unsafe_observation(failure):
    rows=hold()
    c,cv,t,tv=rows[2]
    if failure=="cmd":cv=(.01,0.)
    if failure=="truth":tv=(.03,0.)
    if failure=="nan":tv=(float("nan"),0.)
    if failure=="huge_int":cv=(10**400,0.)
    if failure=="bool_value":cv=(False,0.)
    if failure=="repeat_cmd":c=rows[1][0]
    if failure=="repeat_truth":t=rows[1][2]
    if failure=="future":t=replace(t,source=SIM+3*SECOND)
    if failure=="preterminal":t=replace(t,receipt=NOW-1)
    if failure=="invalid":c=replace(c,valid=False)
    rows[2]=(c,cv,t,tv)
    if failure=="gap":rows=rows[:1]+rows[3:]
    assert not stopped(rows)

def test_freshness_boundary_inclusive_and_not_relabelled():
    s=snapshot();s["streams"]["amcl_pose"]=Sample(SIM-MAX_AGE,NOW-MAX_AGE)
    assert readiness(**s)["fresh:amcl_pose"]
    s["streams"]["amcl_pose"]=Sample(SIM-MAX_AGE-1,NOW)
    assert not readiness(**s)["fresh:amcl_pose"]

def test_stop_limits_at_boundary():
    rows=[(c,(LIMITS["command_abs"],0.),t,(LIMITS["linear_stop_m_s"],LIMITS["angular_stop_rad_s"])) for c,_,t,_ in hold()]
    assert stopped(rows)

# Register test functions as stdlib unittest cases, without external dependencies.
class GuardContracts(unittest.TestCase):
    pass

def _attach(fn, arguments, index=None):
    def check(self):
        fn(*arguments)
    check.__name__ = fn.__name__ if index is None else fn.__name__+"_%02d"%index
    setattr(GuardContracts, check.__name__, check)

for _name,_fn in tuple(globals().items()):
    if _name.startswith("test_") and callable(_fn):
        _cases=getattr(_fn,"_fixture_cases",None)
        if _cases is None:
            _attach(_fn,())
        else:
            _names,_values=_cases
            for _index,_value in enumerate(_values):
                _attach(_fn,(_value,) if len(_names)==1 else tuple(_value),_index)
        del globals()[_name]

if __name__ == "__main__":
    unittest.main(verbosity=2)
