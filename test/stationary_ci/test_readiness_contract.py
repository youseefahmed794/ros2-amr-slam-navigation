"""Offline failure-injection fixtures, not live runtime verification."""
import unittest
from readiness_contract import (SECOND, MAX_AGE, LIFECYCLE, STREAMS, Sample, Lifecycle, readiness)

NOW = 10 * SECOND
SIM = 7 * SECOND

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

def test_freshness_boundary_inclusive_and_not_relabelled():
    s=snapshot();s["streams"]["amcl_pose"]=Sample(SIM-MAX_AGE,NOW-MAX_AGE)
    assert readiness(**s)["fresh:amcl_pose"]
    s["streams"]["amcl_pose"]=Sample(SIM-MAX_AGE-1,NOW)
    assert not readiness(**s)["fresh:amcl_pose"]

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
