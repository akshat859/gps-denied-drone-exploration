import json
import tempfile
import unittest
from itertools import product
from pathlib import Path

from unittest.mock import patch

from drone_inspection.conflict_trial import ScanHistory, compare, write_handoff


class ScanHistoryTests(unittest.TestCase):
    def test_later_scans_cannot_supply_free_evidence_at_handoff(self):
        time = 1_000_000_000
        pose = (2.25, 2.25, 1.25)
        observed = set(product(range(1, 8), range(1, 8), range(1, 5)))
        evidence = [(time - 200_000_000, observed, set()), (time - 100_000_000, observed, set()),
                    (time + 100_000_000, observed, set())]
        with tempfile.TemporaryDirectory() as directory, \
             patch("drone_inspection.conflict_trial.combined_evidence", return_value=iter(evidence)), \
             patch("drone_inspection.conflict_trial.read_room", return_value=((5, 5, 3), ())), \
             patch("drone_inspection.conflict_trial.read_trajectory", return_value=[(time, pose)]):
            output = Path(directory)
            compare(Path("beams.csv"), Path("poses.jsonl"), Path("room.sdf"), output, handoff_ns=time)
            result = json.loads((output / "handoff.json").read_text())
        self.assertFalse(result["passed"])
        self.assertEqual(result["outcome"], "insufficient_start_clearance")
        self.assertEqual(result["reference_free_observed"], 0)

    def test_handoff_uses_prior_pose_and_rejects_stale_scans(self):
        now = 1_000_000_000
        past_pose = (2.25, 2.25, 1.25)
        trajectory = [(now - 10_000_000, past_pose), (now + 1_000_000, (0.25, 0.25, 0.25))]
        free = set(product(range(1, 8), range(1, 8), range(1, 5)))
        history = ScanHistory()
        for _ in range(3):
            history.update(free, set())
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            self.assertTrue(write_handoff(output, now, now - 100_000_000, trajectory,
                                          history, (5, 5, 3), (), free, set()))
            result = json.loads((output / "handoff.json").read_text())
            self.assertEqual(result["pose_m"], list(past_pose))
            self.assertFalse(write_handoff(output, now, now - 300_000_000, trajectory,
                                           history, (5, 5, 3), (), free, set()))
            result = json.loads((output / "handoff.json").read_text())
            self.assertEqual(result["outcome"], "stale_scan")

    def test_only_later_free_scans_can_clear_a_single_return(self):
        voxel = (1, 2, 3)
        history = ScanHistory()
        for _ in range(5):
            history.update({voxel}, set())
        history.update({voxel}, {voxel})
        self.assertEqual(history.classify(3), (set(), {voxel}))
        for _ in range(3):
            history.update({voxel}, set())
        self.assertEqual(history.classify(3), ({voxel}, set()))
        self.assertEqual(history.classify(5), (set(), {voxel}))
        self.assertEqual(history.classify(0), (set(), {voxel}))

    def test_second_return_blocks_the_voxel_even_with_more_free_scans(self):
        voxel = (1, 2, 3)
        history = ScanHistory()
        history.update(set(), {voxel})
        for _ in range(5):
            history.update({voxel}, set())
        self.assertEqual(history.classify(5), ({voxel}, set()))
        history.update(set(), {voxel})
        for _ in range(5):
            history.update({voxel}, set())
        self.assertEqual(history.classify(3), (set(), {voxel}))

    def test_free_scan_minimum_keeps_weakly_observed_voxel_unknown(self):
        voxel = (1, 2, 3)
        history = ScanHistory()
        history.update({voxel}, set())
        self.assertEqual(history.classify(3, minimum_free=3), (set(), set()))
