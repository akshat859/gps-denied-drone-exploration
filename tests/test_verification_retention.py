import tempfile
import unittest
from pathlib import Path

from gazebo.inspect_verification_retention import inspect, observations


class VerificationRetentionTests(unittest.TestCase):
    def setUp(self):
        self.a, self.b = [1, 2, 3], [4, 5, 6]
        self.stop = dict(survey_kind='conflicts', survey_goal_m=[0, 0, 1],
                         survey_target_voxels=[self.a, self.b], survey_review_used=True,
                         free=[], blocked=[self.a, self.b])
        self.arrival = dict(position_m=[0, .03, 1], free=[self.a], blocked=[self.b])
        self.final = dict(free=[self.b], blocked=[self.a])
        self.holds = [dict(handoff=1, completed=True)]

    def test_immediate_and_final_classifications(self):
        a, b = observations([self.stop, self.arrival, self.final], self.holds)
        self.assertEqual((a['status'], a['first_reblocked']), ('lost', 3))
        self.assertTrue(a['review'])
        self.assertEqual(b['status'], 'later_free')
        a, b = observations([self.stop, self.arrival], self.holds)
        self.assertEqual((a['status'], b['status']), ('retained', 'unresolved'))

    def test_sticky_flag_is_not_another_review(self):
        second = dict(self.stop, **self.arrival)
        rows = list(observations([self.stop, second, self.final | dict(position_m=[0, 0, 1])],
                                 self.holds + [dict(handoff=2, completed=True)]))
        self.assertEqual(len(rows), 3)
        self.assertFalse(rows[-1]['review'])
        self.assertEqual(rows[-1]['cell'], tuple(self.b))

    def test_exclude_transit_incomplete_and_missed_goals(self):
        for stop, arrival, holds in [
            (dict(self.stop, survey_transit=True), self.arrival, self.holds),
            (self.stop, self.arrival, [dict(handoff=1, completed=False)]),
            (self.stop, dict(self.arrival, position_m=[1, 1, 1]), self.holds),
        ]:
            self.assertEqual(list(observations([stop, arrival], holds)), [])

    def test_missing_checkpoint_is_not_a_visit(self):
        with tempfile.TemporaryDirectory() as folder:
            flight = Path(folder) / 'flight'
            flight.mkdir()
            (flight / 'handoff_map-02.json').touch()
            with self.assertRaises(ValueError):
                inspect(Path(folder))
