import tempfile
import unittest
from pathlib import Path

from gazebo.sample_supervisor_schedule import targets
from gazebo.analyze_supervisor_schedule import queue_window, summarize
from gazebo.sample_queue_schedule import targets as queue_targets


def sample(t, wait, tid=15, role='owner'):
    return dict(before_ns=t, after_ns=t+1, tid=tid, role=role,
                cpu_ns=t//2, wait_ns=wait, slices=t//10)


class SupervisorScheduleTests(unittest.TestCase):
    def test_queue_counters_bracket_gap_and_states_exclude_edges(self):
        rows = [dict(sample(t, t, role='wq:INS0'), state=state)
                for t, state in zip((0, 10, 20, 30, 40, 50), 'SSRRSS')]
        stats, = queue_window(rows, 11, 40)
        self.assertEqual(stats['states_inside'], {'R': 2})
        self.assertEqual(stats['samples'], 4)
        self.assertAlmostEqual(stats['wait_ms'], 30e-6)
        self.assertEqual(queue_window([sample(10, 4)], 11, 40), [])

    def test_same_name_different_threads_and_missing_bracket(self):
        rows = [sample(t, t, tid, 'wq:manager') for tid, t in [(1, 2), (2, 4), (1, 30)]]
        a, b = queue_window(rows, 8, 15)
        self.assertTrue(a['bracketed'])
        self.assertFalse(b['bracketed'])
        self.assertNotIn('wait_ms', b)
        with self.assertRaises(ValueError):
            queue_window(reversed(rows), 8, 15)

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
            for tid, name in enumerate(('wq:manager', 'wq:manager', 'wq:INS0',
                                        'wq:rate_ctrl', 'wq:other'), 18):
                task = sender.parent / str(tid)
                task.mkdir()
                (task/'comm').write_text(name + '\n')
            queues = queue_targets(parent, ids)
            self.assertEqual(sorted(k.parent.name for k,v in queues.items() if v.startswith('wq:')),
                             ['18', '19', '20', '21'])
            self.assertEqual(queue_targets(parent, dict(ids, px4=99)), {})
            with self.assertRaises(ValueError):
                targets(parent,dict(ids,pid=10))
