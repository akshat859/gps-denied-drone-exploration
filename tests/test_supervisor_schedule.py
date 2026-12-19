import tempfile
import unittest
from pathlib import Path

from gazebo.sample_supervisor_schedule import targets
from gazebo.analyze_supervisor_schedule import summarize


def sample(t, wait, tid=15, role='owner'):
    return dict(before_ns=t, after_ns=t+1, tid=tid, role=role,
                cpu_ns=t//2, wait_ns=wait, slices=t//10)


class SupervisorScheduleTests(unittest.TestCase):
    def test_window_excludes_partial_reads_and_separates_native_threads(self):
        rows = [sample(0, 0), sample(10, 2), sample(15, 4, 12, 'native'),
                sample(18, 1, 13, 'native'), sample(30, 9), sample(40, 11),
                sample(50, 12)]
        threads = summarize(rows, dict(owner=15), 1, 50)['threads']
        self.assertEqual([r['samples'] for r in threads], [1, 1, 3])
        self.assertNotIn('wait_ms', threads[0])
        self.assertEqual(threads[-1]['wait_ms'], 9e-6)
        self.assertEqual(threads[-1]['peak_wait_delta_ms'], 7e-6)
        self.assertEqual(threads[-1]['peak_sample_gap_ms'], 20e-6)

    def test_reject_invalid_evidence(self):
        for rows in ([], [sample(10, 1, 16)], [sample(10, 2), sample(20, 1)],
                     [sample(20, 1), sample(10, 2)]):
            with self.subTest(rows=rows), self.assertRaises(ValueError):
                summarize(rows, dict(owner=15), 0, 50)

    def test_only_declared_children_and_threads(self):
        with tempfile.TemporaryDirectory() as folder:
            parent = Path(folder)/'11'
            leader = parent/'task'/'11'
            leader.mkdir(parents=True)
            (leader/'children').write_text('12 14')
            native = Path(folder)/'12'/'task'/'13'
            native.mkdir(parents=True)
            sender = Path(folder)/'14'/'task'/'17'
            sender.mkdir(parents=True)
            (sender/'comm').write_text('mavlink_if0\n')
            ids = dict(pid=11,owner=15,reader=16,native=12,px4=14)
            self.assertEqual(targets(parent,ids), {
                parent/'task'/'15'/'schedstat':'owner',
                parent/'task'/'16'/'schedstat':'reader',
                native/'schedstat':'native',sender/'schedstat':'mavlink_if0'})
            self.assertEqual(targets(parent,dict(ids,native=99)),{})
            with self.assertRaises(ValueError):
                targets(parent,dict(ids,pid=10))
