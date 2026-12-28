import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from gazebo.trace_clock_delivery import mission_queues, reader_window, trace


def sample(step, native, delay=0):
    return dict(simulation_ns=step * 4_000_000, native_received_host_ns=native * 1_000_000,
                host_ns=(native + delay) * 1_000_000, suppressed=False)


class ClockDeliveryTests(unittest.TestCase):
    def test_separate_mission_peaks_have_independent_queue_samples(self):
        with TemporaryDirectory() as directory:
            run = Path(directory)
            (run/'live-events.jsonl').write_text(
                '{"kind":"measured_clock_gate_open","observed_host_ns":5000000}\n'
                '{"kind":"command_api_completed","command":21,"observed_host_ns":155000000}\n')
            (run/'px4.log').write_text(''.join(
                f'SUPERVISOR,{kind},{t*1000000},{t*1000},0\n'
                for kind, times in [('V', [0, 10, 100, 160]), ('P', [0, 60, 150, 160])]
                for t in times))
            schedule = run/'supervisor-schedule.csv'
            header = 'before_ns,after_ns,tid,role,cpu_ns,wait_ns,slices,state\n'
            schedule.write_text(header)
            with self.assertRaises(ValueError):
                mission_queues(run)
            schedule.write_text(header + ''.join(
                f'{t*1000000},{t*1000000+1},22,wq:INS0,{t},0,{t},S\n'
                for t in (1, 25, 50, 110, 130, 140, 155)))
            report = mission_queues(run)
            self.assertEqual(report['voter']['queues'][0]['states_inside'], {'S': 2})
            self.assertEqual(report['packet']['queues'][0]['states_inside'], {'S': 3})

    def test_python_pause_can_precede_longest_native_interval(self):
        rows = [sample(1, 10), sample(2, 18, 80), sample(3, 90, 9), sample(4, 100)]
        result = reader_window(rows, 12_000_000, 99_000_000)
        self.assertEqual(result['native_gap_ms'], 72)
        self.assertEqual(result['python_gap_ms'], 1)
        gap = result['longest_python_gap']
        self.assertEqual((gap['gap_ms'], gap['overlap_ms'], gap['native_gap_ms']), (88, 86, 8))

    def test_overlap_clips_at_both_sends_and_counts_only_interior_callbacks(self):
        rows = [sample(1, 1), sample(2, 100), sample(3, 130, 6), sample(4, 200)]
        px4 = dict(voter=dict(start_host_ns=100_000_000, end_host_ns=180_000_000),
                   packet=None)
        result = reader_window(rows, 90_000_000, 140_000_000, px4)
        self.assertEqual(result['native_gap_ms'], 30)
        self.assertEqual(result['python_gap_ms'], 36)
        self.assertEqual(result['callbacks_inside_px4_gaps'], dict(voter=1, packet=None))

    def test_incomplete_steps_and_invalid_times_fail_closed(self):
        a, b = sample(1, 10), sample(2, 30)
        for rows in ([a], [b], [a, sample(3, 30)], [a, dict(b, suppressed=True)],
                     [a, sample(2, 30, -1)], [sample(1, 10, 25), b], [a, sample(2, 9)]):
            with self.subTest(rows=rows), self.assertRaises(ValueError):
                reader_window(rows, 12_000_000, 25_000_000)

    def test_match_source_by_simulation_time_and_scheduler_by_host_time(self):
        with TemporaryDirectory() as directory:
            run = Path(directory)
            peer = [sample(1, 100), sample(2, 222, 6)]
            source = [dict(sim=dict(nsec=i * 4_000_000), real=dict(sec=123, nsec=i * 16_000_000))
                      for i in (1, 2)]
            for name, rows in [('peer-clock.jsonl', peer), ('gazebo-clock.log', source)]:
                (run / name).write_text(''.join(json.dumps(r) + '\n' for r in rows))
            report = dict(native=dict(start_send_ns=110_000_000, end_send_ns=220_000_000),
                          px4_window=dict(voter=dict(start_host_ns=105_000_000, end_host_ns=210_000_000)))
            result = trace(run, report)
            self.assertIsNone(result['schedule'])
            self.assertEqual(result['reader']['gap_growth_ms'], 106)
            self.assertEqual(result['shared_silence_ms']['voter'], 100)
            (run / 'supervisor-tasks.json').write_text('{"reader": 7}')
            (run / 'supervisor-schedule.csv').write_text(
                'before_ns,after_ns,tid,role,cpu_ns,wait_ns,slices\n'
                '90000000,90000001,7,reader,10,20,1\n'
                '240000000,240000001,7,reader,11,1000020,2\n')
            self.assertEqual(trace(run, report)['schedule']['threads'][0]['wait_ms'], 1)
            (run / 'gazebo-clock.log').write_text(json.dumps(source[0]))
            with self.assertRaises(ValueError):
                trace(run, report)
