import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from gazebo.analyze_gazebo_step_timing import audit


class StepTimingTests(unittest.TestCase):
    def test_recent_slow_step_can_make_native_stale_after_gazebo_resumes(self):
        with TemporaryDirectory() as directory:
            path = Path(directory)
            def write(name, records):
                (path / name).write_text(''.join(json.dumps(r) + '\n' for r in records))
            write('gazebo-clock.log', [
                dict(sim=dict(nsec=s), real=dict(nsec=t))
                for s, t in [(0, 0), (4_000_000, 98_000_000), (12_000_000, 230_000_000)]])
            write('peer-clock.jsonl', [dict(simulation_ns=0, host_ns=3_000_000),
                                       dict(simulation_ns=4_000_000, host_ns=101_000_000)])
            write('live-events.jsonl', [
                dict(kind='vehicle_heartbeat', armed=True, received_host_ns=1),
                dict(kind='clock_admission_rejected', name='route_entry', checked_host_ns=106_000_000,
                     observed_host_ns=106_000_500, native=dict(sent_ns=4_000_000),
                     source=dict(advance_host_ns=101_000_000, peer_host_ns=4_000_000))])
            result = audit(path)
            self.assertEqual(result['consecutive_4ms_steps'], 1)
            event, = result['armed_admission_events']
            self.assertEqual(event['age_ms']['native_confirmation'], 102)
            self.assertEqual(event['overlapping_steps'], [])
            self.assertEqual(event['steps_overlapping_native_age'], [4_000_000])
