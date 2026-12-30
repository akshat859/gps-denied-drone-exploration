import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from gazebo.inspect_voter_pauses import attach_queues, inspect, pauses


def voter(*times):
    return [f'SUPERVISOR,V,{t*1000000},{t*1000},0' for t in times]


class VoterPauseTests(unittest.TestCase):
    def test_landing_does_not_hide_terminal_pause(self):
        count, gaps = pauses(voter(0, 50, 60, 110, 200), 20_000_000, 90_000_000, 50_000_000)
        self.assertEqual(count, 3)
        self.assertEqual(len(gaps), 2)
        self.assertTrue(gaps[0]['crosses_open'])
        self.assertTrue(gaps[1]['crosses_land'])
        self.assertEqual(gaps[1]['mission_overlap_ms'], 30)
        self.assertEqual(gaps[1]['wall_ms'], 50)

    def test_incomplete_or_unordered_intervals(self):
        for times in ((), (25, 100), (0, 50), (0, 50, 30, 100)):
            with self.subTest(times=times), self.assertRaises(ValueError):
                pauses(voter(*times), 20_000_000, 90_000_000, 40_000_000)

    def test_overlapping_sample_windows_and_missing_counters(self):
        _, gaps = pauses(voter(10, 55, 100, 150), 10_000_000, 150_000_000, 40_000_000)
        rows = [dict(role='wq:INS0', tid=1, before_ns=t*1000000, after_ns=t*1000000+1,
                     cpu_ns=0, wait_ns=t*1000, slices=t, state='S')
                for t in (5, 50, 60, 105)]
        attach_queues(gaps, rows)
        self.assertEqual([g['max_observed_wait_ms'] for g in gaps], [.055, .055, None])
        self.assertFalse(gaps[-1]['queues'][0]['bracketed'])

    def test_delayed_reads_and_legacy_schedule(self):
        with TemporaryDirectory() as tmp:
            run = Path(tmp)

            def write(name, rows):
                (run/name).write_text(''.join(json.dumps(r)+'\n' for r in rows))

            write('live-events.jsonl', [
                dict(kind='measured_clock_gate_open', observed_host_ns=10_000_000),
                dict(kind='command_api_completed', command=21, observed_host_ns=55_000_000)])
            (run/'px4.log').write_text('\n'.join(voter(10, 55)))
            (run/'supervisor-schedule.csv').write_text('role,tid\nowner,1\n')
            write('peer-clock.jsonl', [
                dict(native_received_host_ns=t*1000000, host_ns=h*1000000,
                     simulation_ns=i*4000000, suppressed=False)
                for i, (t,h) in enumerate([(1,2), (9,12), (20,21), (60,61)])])
            ticks = [dict(sim=dict(nsec=i*4000000), real=dict(nsec=i*8000000)) for i in (2,3)]
            write('gazebo-clock.log', ticks)
            gap, = inspect(run)['gaps']
            self.assertIsNone(gap['max_observed_wait_ms'])
            self.assertEqual(gap['callbacks'], 1)
            self.assertEqual(gap['source_step_ms'], 8)
            self.assertEqual(gap['longest_silence_inside_ms'], 35)
            for invalid in (ticks[:1], ticks+ticks):
                write('gazebo-clock.log', invalid)
                with self.assertRaises(ValueError):
                    inspect(run)
