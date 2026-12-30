import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from gazebo.repeat_coverage import summarize
from gazebo.report_repeatability import report, trial


def fixture(folder, seed, cells):
    (folder/'score').mkdir(parents=True)
    (folder/'seed.txt').write_text(str(seed))
    (folder/'attempt.json').write_text(json.dumps(dict(seed=seed)))
    score = dict(qualification_passed=cells >= 1771,
                 checks=dict(lifecycle=True, independent_clock_and_pose=True,
                             full_coverage_flight=True, confirmed_cell_floor=cells >= 1771,
                             physical_descent_clearance=True),
                 coverage=dict(completed_routes=24, requested_routes=24, final=cells,
                               reference=1788, false_free=[], unsafe_proposals=[],
                               landed_and_disarmed=True, gps_fused=False))
    (folder/'score/qualification.json').write_text(json.dumps(score))
    (folder/'result.json').write_text(json.dumps(summarize(score)))


class RepeatabilityTests(unittest.TestCase):
    def test_later_pass_cannot_replace_planned_failure(self):
        with TemporaryDirectory() as tmp:
            series = Path(tmp)/'series'
            fixture(series/'1', 1, 1770)
            fixture(series/'2', 2, 1771)
            fixture(Path(tmp)/'retry-audit'/'1', 1, 1775)
            (series/'plan.json').write_text(json.dumps(dict(seeds=[1, 2], required_passes=2)))
            result = report(series)
            baseline = result['series']['totals']
            self.assertEqual((baseline['passed'], baseline['completed']), (1, 2))
            self.assertEqual(baseline['outcomes']['coverage_only'], 1)
            self.assertEqual(result['scored_experiments']['totals']['passed'], 1)

    def test_inconsistent_seed_and_score_are_rejected(self):
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            fixture(folder, 1, 1770)
            with self.assertRaises(ValueError):
                trial(folder, 2)
            (folder/'result.json').write_text('{"passed":true}')
            with self.assertRaises(ValueError):
                trial(folder, 1)
