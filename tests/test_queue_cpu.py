import io
import unittest

from gazebo.analyze_supervisor_schedule import cpu_window, queue_window
from gazebo.inspect_cpu_timing import attach_supervisor, plateaus
from gazebo.inspect_voter_pauses import attach_cpu_ticks
from gazebo.sample_queue_schedule import STATE_ROLES, cpu_ticks, task_state


def row(t, cpu=5, busy=10, idle=30):
    return dict(before_ns=t*1000000, after_ns=t*1000000+100,
                hz=100, cpu=cpu, busy=busy, idle=idle, iowait=1, steal=0)


class QueueCpuTests(unittest.TestCase):
    def test_native_threads_do_not_share_counters(self):
        self.assertIn('native', STATE_ROLES)
        rows = [dict(row(t), tid=tid, role='native', last_cpu=cpu, state='R',
                     cpu_ns=t, wait_ns=t*cpu, slices=t)
                for t in (1, 15, 30) for tid, cpu in [(41, 3), (42, 7)]]
        gap = dict(start_ns=10000000, end_ns=20000000)
        totals = attach_supervisor(rows, {}, 0, 40000000, [gap])
        self.assertEqual(totals['native-41'], {3: 3})
        a, b = gap['supervisor']['native']
        self.assertEqual(a['last_cpu_by_state'], {'R': {3: 1}})
        self.assertEqual(b['last_cpu_by_state'], {'R': {7: 1}})
        self.assertLess(a['wait_ms'], b['wait_ms'])

    def test_supervisor_nested_events_keep_distinct_samples(self):
        ids = dict(reader=41, owner=42)
        self.assertTrue(set(ids) <= STATE_ROLES)
        rows = [dict(row(t), tid=tid, role=role, last_cpu=cpu, state=state,
                     cpu_ns=t, wait_ns=t, slices=t)
                for t, cpu, state in [(1, 7, 'S'), (15, 7, 'R'), (30, 3, 'S'),
                                      (45, 3, 'S'), (70, 7, 'R'), (101, 7, 'S')]
                for role, tid in ids.items()]
        outer = dict(start_ns=10000000, end_ns=100000000)
        inner = dict(start_ns=20000000, end_ns=40000000)
        totals = attach_supervisor(rows, ids, 10000000, 100000000, [inner, outer])
        self.assertEqual(totals['reader'], {7: 2, 3: 2})
        self.assertEqual(inner['supervisor']['owner']['last_cpu_by_state'], {'S': {3: 1}})
        self.assertEqual(outer['supervisor']['reader']['last_cpu_by_state'],
                         {'R': {7: 2}, 'S': {3: 2}})

    def test_legacy_supervisor_samples_do_not_imply_placement(self):
        rows = [dict(row(t), tid=41, role='reader', last_cpu='', state='',
                     cpu_ns=t, wait_ns=t, slices=t) for t in (1, 15, 30)]
        gap = dict(start_ns=10000000, end_ns=20000000)
        totals = attach_supervisor(rows, dict(reader=41), 0, 40000000, [gap])
        self.assertEqual(totals['reader'], {'unknown': 3})
        self.assertNotIn('last_cpu_by_state', gap['supervisor']['reader'])
        self.assertIsNone(gap['supervisor']['owner'])
        with self.assertRaises(ValueError):
            attach_supervisor(rows, dict(reader=42), 0, 40000000, [gap])

    def test_separate_processors_and_extend_only_unchanged_samples(self):
        rows = [row(t, cpu, busy=10 if cpu == 7 else t)
                for t in range(0, 70, 10) for cpu in (3, 7)]
        result, = plateaus(rows, [3, 7], 0, 80_000_000, 40_000_000)
        self.assertEqual(result['cpu'], 7)
        self.assertEqual(result['samples'], 7)
        self.assertAlmostEqual(result['ms'], 59.9999)

    def test_sampler_pause_does_not_count_as_flat_cpu(self):
        rows = [row(t) for t in (0, 10, 70, 80)]
        self.assertEqual(plateaus(rows, [5], 0, 90_000_000, 40_000_000), [])
        with self.assertRaises(ValueError):
            plateaus(rows, [5, 6], 0, 90_000_000, 40_000_000)

    def test_processor_follows_parenthesized_name(self):
        line = '100 (wq:worker ) x) S ' + '0 ' * 35 + '6 7 8'
        self.assertEqual(task_state(line), ('S', 6))

    def test_skip_total_and_do_not_double_count_guest(self):
        stat = io.StringIO('cpu  90 0 30 10 0 0 0 0 0 0\n'
                           'cpu5 20 5 4 3 2 1 6 7 15 2\nintr 19\n')
        self.assertEqual(list(cpu_ticks(stat)), [(5, 36, 3, 2, 7)])
        self.assertEqual(list(cpu_ticks(stat)), [(5, 36, 3, 2, 7)])

    def test_counter_brackets_exclude_partial_reads(self):
        samples = [row(5), row(10, busy=11), row(25, busy=12), row(50, busy=13, idle=31)]
        result = cpu_window(samples, 10000000, 45000000)
        self.assertEqual(result['busy_fraction_of_ticks'], .75)
        self.assertEqual(result['accounted_ms'], 40)
        self.assertEqual(result['ticks']['busy'], 3)
        self.assertEqual(result['leading_ms'], 5)
        self.assertAlmostEqual(result['trailing_ms'], 5.0001)
        self.assertFalse(cpu_window(samples[1:], 10000000, 45000000)['bracketed'])

    def test_only_declared_cpus_and_no_invented_usage(self):
        gaps = [dict(start_host_ns=10000000, end_host_ns=50000000)]
        attach_cpu_ticks(gaps, [row(5), row(55), row(55, cpu=3)], [5, 6])
        activity = gaps[0]['cpu_activity']
        self.assertEqual(set(activity), {5, 6})
        self.assertIsNone(activity[5]['busy_fraction_of_ticks'])
        self.assertAlmostEqual(activity[5]['unchanged_ms'], 49.9999)
        self.assertFalse(activity[6]['bracketed'])

    def test_invalid_samples_rejected(self):
        for last in (row(3), row(60, cpu=6), row(60, idle=2), dict(row(60), hz=1000)):
            with self.assertRaises(ValueError):
                cpu_window([row(5), last], 10000000, 50000000)

    def test_last_processor_separated_by_state(self):
        rows = [dict(row(t), tid=22, role='wq:INS0', last_cpu=cpu, state=state,
                     cpu_ns=t, wait_ns=t, slices=t)
                for t, cpu, state in [(1, 5, 'R'), (15, 6, 'R'), (30, 5, 'S'), (55, 6, 'S')]]
        thread, = queue_window(rows, 10000000, 50000000)
        self.assertEqual(thread['last_cpu_by_state'], {'R': {6: 1}, 'S': {5: 1}})
