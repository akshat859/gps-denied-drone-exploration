import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from gazebo.compare_nearby_flights import compare, differences, load_flight, target_status


class FlightComparisonTests(unittest.TestCase):
    def test_equal_counts_do_not_hide_different_cells_or_early_stop(self):
        report = differences([{1, 2}, {2, 3}, {3, 4}], [{2, 3}, {1, 2}])
        self.assertEqual(report['last_checkpoints'], [3, 2])
        self.assertEqual(len(report['shared_checkpoints']), 2)
        self.assertEqual(report['shared_checkpoints'][0], dict(
            checkpoint=1, nearby=2, control=2, nearby_only=1, control_only=1))
        self.assertEqual(report['nearby_only_final'], [3, 4])
        self.assertEqual(report['control_only_final'], [1, 2])

    def test_first_confirmation_is_separate_from_final_status(self):
        self.assertEqual(target_status([1, 2, 3], [{1}, {2}]), [
            dict(cell=1, first_free=1, last_free=False),
            dict(cell=2, first_free=2, last_free=True),
            dict(cell=3, first_free=None, last_free=False)])

    def test_reject_mismatched_seeds_before_reading_results(self):
        with patch('gazebo.compare_nearby_flights.configuration',
                   side_effect=[dict(seed=4105), dict(seed=4106)]):
            with self.assertRaisesRegex(ValueError, 'seed'):
                compare(Path('nearby'), Path('control'))

    def test_load_checks_reference_membership_score_and_continuity(self):
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder / 'flight').mkdir()
            (folder / 'score').mkdir()
            score = folder / 'score/qualification.json'
            last = folder / 'flight/handoff_map-02.json'
            last.write_text(json.dumps(dict(free=[[1, 2, 3], [9, 9, 9]])))
            score.write_text(json.dumps(dict(coverage=dict(checkpoint=last.name, reference=1, final=1))))
            reference = {(1, 2, 3)}
            with self.assertRaisesRegex(ValueError, 'Incomplete'):
                load_flight(folder, reference)
            (folder / 'flight/handoff_map-01.json').write_text('{"free":[]}')
            self.assertEqual(load_flight(folder, reference)[1], [set(), reference])
            last.write_text('{"free":[]}')
            with self.assertRaisesRegex(ValueError, 'disagree'):
                load_flight(folder, reference)
