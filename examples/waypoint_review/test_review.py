import json
import math
import unittest
from review import Scene, review


def point(x=0.2, y=0, yaw=0, at=1400):
    return dict(x_m=x, y_m=y, yaw_rad=yaw, at_ms=at)


def proposal(*points, **changes):
    fields = dict(observation_id="scene-01", frame="map", points=list(points))
    return json.dumps({**fields, **changes})


class ProposalChecks(unittest.TestCase):
    def test_plausible_segment(self):
        self.assertEqual(review(proposal(point()), Scene()), "review_only")

    def test_first_budget_starts_at_decision(self):
        raw = proposal(point(0.25, at=1400))
        self.assertEqual(review(raw, Scene(now_ms=1150)), "review_only")
        self.assertEqual(review(raw, Scene(now_ms=1151)), "translation_limit")

    def test_no_clock_reversal_and_age_boundary(self):
        raw = proposal(point(0.1))
        self.assertEqual(review(raw, Scene(now_ms=999)), "invalid_scene")
        self.assertEqual(review(raw, Scene(now_ms=1250)), "review_only")
        self.assertEqual(review(raw, Scene(now_ms=1251)), "stale_observation")

    def test_identity_and_frame(self):
        self.assertEqual(review(proposal(point(), observation_id="old"), Scene()), "wrong_observation")
        self.assertEqual(review(proposal(point(), frame="odom"), Scene()), "wrong_frame")

    def test_strict_shape_and_size(self):
        # Parser recursion limits vary. Either rejection blocks this invalid proposal.
        self.assertIn(review("["*1300 + "]"*1300, Scene()), {"bad_schema", "bad_payload"})
        for raw in ("{", "x"*4097, '{"a":1,"a":2}'):
            self.assertEqual(review(raw, Scene()), "bad_payload")
        self.assertEqual(review(proposal(point(), run=True), Scene()), "bad_schema")
        self.assertEqual(review(proposal({"x": 1}), Scene()), "bad_point")
        for size in (0, 9):
            self.assertEqual(review(proposal(*[point()]*size), Scene()), "bad_count")

    def test_untrusted_numbers(self):
        for x in (False, None, "0.2", math.nan, math.inf, 10**400):
            self.assertEqual(review(proposal(point(x)), Scene()), "bad_number")
        for t in (True, 1400.0, -1):
            self.assertEqual(review(proposal(point(at=t)), Scene()), "bad_number")

    def test_duplicate_or_expired_plan(self):
        for p in ((point(at=1100),), (point(at=4001),), (point(), point())):
            self.assertEqual(review(proposal(*p), Scene()), "bad_time")

    def test_obstacle_between_clear_endpoints(self):
        self.assertEqual(review(proposal(point(1.2, at=2600)), Scene()), "blocked_segment")

    def test_tangency_and_zero_length(self):
        raw = proposal(point(0.3))
        self.assertEqual(review(raw, Scene(discs=((0.2, 0.1, 0.1),))), "blocked_segment")
        self.assertEqual(review(proposal(point(0)), Scene(discs=((0, 0, 0.1),))), "blocked_segment")
        self.assertEqual(review(raw, Scene(discs=((0, 0, -1),))), "invalid_scene")

    def test_shortest_turn_and_high_rotation(self):
        raw = proposal(point(0, yaw=3.12, at=3300), point(0, yaw=-3.12, at=3400))
        self.assertEqual(review(raw, Scene()), "review_only")
        self.assertEqual(review(proposal(point(yaw=1.0)), Scene()), "rotation_limit")
        self.assertEqual(review(proposal(point(yaw=4.0)), Scene()), "outside_fixture")

    def test_second_segment(self):
        raw = proposal(point(), point(0.4, at=1500))
        self.assertEqual(review(raw, Scene()), "translation_limit")

    def test_latency_sweep(self):
        raw = proposal(point(0.25, at=1400))
        for delay in range(301):
            expected = ("review_only" if delay <= 150 else
                        "translation_limit" if delay <= 250 else "stale_observation")
            self.assertEqual(review(raw, Scene(now_ms=1000+delay)), expected, delay)


if __name__ == "__main__":
    unittest.main()
