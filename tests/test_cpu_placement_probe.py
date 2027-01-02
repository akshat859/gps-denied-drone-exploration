import unittest

from gazebo.capture_without_cpu0 import partition
from gazebo.coverage_cpu_partition import coverage_cpu_partition
from gazebo.inspect_cpu_placement import summarize


class PlacementProbeTests(unittest.TestCase):
    def test_only_gazebo_group_changes(self):
        original = coverage_cpu_partition(range(8), dual_supervisor=True)
        reduced = partition(range(8), dual_supervisor=True)
        self.assertEqual(original.pop('gazebo'), [0, 1, 2])
        self.assertEqual(reduced.pop('gazebo'), [1, 2])
        self.assertEqual(original, reduced)
        self.assertRaises(ValueError, partition, range(8))
        self.assertRaises(ValueError, partition, range(1, 9), dual_supervisor=True)
        self.assertRaises(ValueError, partition, range(8), dual_supervisor=True, isolate_bulk=True)

    def test_overlap_excludes_unrelated_intervals_and_clips_to_peak(self):
        ms = 1_000_000
        rows = [dict(cpu=cpu, start_ns=a*ms, end_ns=b*ms, ms=b-a)
                for cpu, a, b in [(0, 0, 90), (0, 120, 200), (1, 220, 280)]]
        result = summarize(rows, 100*ms, 160*ms)
        self.assertEqual(result[0], dict(longest_ms=90, count_80ms=2, max_overlap_ms=40))
        self.assertEqual(result[1], dict(longest_ms=60, count_80ms=0, max_overlap_ms=0))
        self.assertRaises(ValueError, summarize, rows, 0, 0)
