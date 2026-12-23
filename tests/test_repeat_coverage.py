import unittest

from gazebo.repeat_coverage import SEEDS, summarize


class RepeatCoverageTests(unittest.TestCase):
    def setUp(self):
        self.checks = dict.fromkeys(('lifecycle', 'independent_clock_and_pose',
                                     'full_coverage_flight', 'confirmed_cell_floor',
                                     'physical_descent_clearance'), True)
        self.coverage = dict(completed_routes=24, requested_routes=24, reference=1788, final=1771,
                             false_free=[], unsafe_proposals=[], landed_and_disarmed=True, gps_fused=False)
        self.score = dict(qualification_passed=True, coverage=self.coverage, checks=self.checks)

    def test_fixed_series_and_cell_boundary(self):
        self.assertEqual(SEEDS, tuple(range(4101, 4111)))
        self.assertTrue(summarize(self.score)['passed'])
        for changes in (dict(final=1770), dict(reference=1787), dict(completed_routes=23),
                        dict(false_free=[[1, 2, 3]]), dict(unsafe_proposals=[1]),
                        dict(landed_and_disarmed=False), dict(gps_fused=True)):
            with self.subTest(changes=changes):
                modified = dict(self.score, coverage=dict(self.coverage, **changes))
                self.assertFalse(summarize(modified)['passed'])

    def test_absent_or_failed_evidence(self):
        self.assertFalse(summarize({})['passed'])
        self.assertFalse(summarize(dict(self.score, coverage=None))['passed'])
        self.assertFalse(summarize(dict(self.score, qualification_passed=False))['passed'])
        for key in self.checks:
            checks = self.checks.copy()
            del checks[key]
            self.assertFalse(summarize(dict(self.score, checks=checks))['passed'])
            checks[key] = False
            self.assertEqual(summarize(dict(self.score, checks=checks))['failed_checks'], [key])
