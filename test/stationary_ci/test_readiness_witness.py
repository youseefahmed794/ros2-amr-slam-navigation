import unittest
from readiness_witness import Witness
from readiness_contract import MAX_AGE, LIFECYCLE

class WitnessTests(unittest.TestCase):
    def test_duplicate_clock_does_not_refresh(self):
        w=Witness();w.clock_sample(1,1);w.clock_sample(2,2);w.clock_sample(2,MAX_AGE+3)
        self.assertEqual(w.clock.receipt,2);w.clock_sample(1,MAX_AGE+4);self.assertTrue(w.clock_fault)
    def test_stale_lifecycle_and_samples(self):
        w=Witness();w.clock_sample(1,1);w.clock_sample(2,2)
        for name in LIFECYCLE:w.lifecycle_reply(name,3,"active",1,2)
        w.sample("scan",1,1,True);w.sample("scan",1,MAX_AGE+3,True)
        self.assertFalse(w.current_streams(MAX_AGE+3,["scan"]))
        self.assertFalse(w.lifecycle_current(MAX_AGE+3,LIFECYCLE))

if __name__=='__main__':unittest.main(verbosity=2)
