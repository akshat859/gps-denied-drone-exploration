import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

from gazebo.capture_clocked_coverage import REPLAY_RUNS, SECTIONS, verify_preflight
from gazebo.capture_supervised_lifecycle import sha
from gazebo.clocked_timesync_exchange import EXCHANGE_PROTOCOL


class ClockedCoveragePreflightTests(unittest.TestCase):
    def test_requires_passing_motion_and_both_complete_safe_replays(self):
        with TemporaryDirectory() as directory:
            folder = Path(directory)
            args = SimpleNamespace(brake_capture=folder, brake_audit=folder / 'audit.json',
                                   heading_audit=folder / 'heading.json', map_replay=folder / 'replay.jsonl')
            config = dict(px4_binary_sha256='qualified')
            (folder / 'capture-events.json').write_text(json.dumps(dict(config, motion_probe=True, simulation_only=True)))
            (folder / 'declared-protocol.json').write_text(json.dumps(EXCHANGE_PROTOCOL))
            clock_source = Path('gazebo/clocked_timesync_exchange.py')
            (folder / 'source-hashes.json').write_text(json.dumps({clock_source.as_posix(): sha(clock_source)}))
            score = folder / 'qualification.json'
            score.write_text(json.dumps({'qualification_passed': True}))
            console = folder / 'px4.log'
            console.write_text('native markers')
            args.brake_audit.write_text(json.dumps(dict(case='diagnostic_silence', landing_brake_qualified=True,
                input_sha256={'console': sha(console), 'score': sha(score)})))
            args.heading_audit.write_text(json.dumps(dict(case='diagnostic_silence', heading_startup_qualified=True,
                candidate_binary_sha256=config['px4_binary_sha256'],
                input_sha256={'motion': sha(score), 'brake': sha(args.brake_audit)})))
            rows = [dict(run=run, checkpoint=checkpoint, map_clear=True, clearance_m=.150, goal_within_budget=True)
                    for run in REPLAY_RUNS for checkpoint in range(1, SECTIONS + 2)]

            def store_replay(records):
                args.map_replay.write_text(''.join(json.dumps(row) + '\n' for row in records))

            store_replay(rows[:-1])
            with self.assertRaisesRegex(RuntimeError, 'complete map replays'):
                verify_preflight(args, config)
            store_replay(rows)
            self.assertEqual(verify_preflight(args, config)[str(args.map_replay)], sha(args.map_replay))
            rows[0]['clearance_m'] = .149
            store_replay(rows)
            with self.assertRaisesRegex(RuntimeError, 'unsafe route'):
                verify_preflight(args, config)
            console.write_text('changed console')
            with self.assertRaisesRegex(RuntimeError, 'qualified moving-stop'):
                verify_preflight(args, config)
