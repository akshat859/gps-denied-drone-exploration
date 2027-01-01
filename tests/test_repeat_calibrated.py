from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from gazebo import repeat_calibrated as runner


class CalibratedSeriesTests(unittest.TestCase):
    def test_freeze_requires_qualified_pilot_and_rejects_drift(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            pilot = root/'pilot'
            (pilot/'flight').mkdir(parents=True)
            (pilot/'score').mkdir()
            runner.record(pilot/'plan.json', dict(command=['--calibrated-corners'], pins={}))
            runner.record(pilot/'flight/declared-protocol.json',
                          dict(simulation_only=True, calibrated_corners=True))
            runner.record(pilot/'score/qualification.json', {})
            runner.record(root/'build-metadata.json', {})
            with (patch.object(runner, 'PILOT', pilot), patch.object(runner, 'BUILD', root),
                  patch.object(runner, 'OUTPUT', root/'series'),
                  patch.object(runner, 'validate', return_value=False) as validate):
                with self.assertRaisesRegex(RuntimeError, 'did not qualify'):
                    runner.freeze()
                self.assertFalse((root/'series').exists())
                validate.return_value = True
                plan = runner.freeze()
                self.assertEqual(plan['seeds'], list(range(4101, 4111)))
                self.assertEqual(plan['required_passes'], 10)
                self.assertEqual(runner.freeze(), plan)
                (root/'build-metadata.json').write_text('{"changed": true}')
                with self.assertRaisesRegex(RuntimeError, 'definition changed'):
                    runner.freeze()
                self.assertEqual(runner.read(root/'series/plan.json'), plan)

    def test_resume_rejects_protocol_or_process_mismatch(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder/'flight').mkdir()
            runner.record(folder/'flight/declared-protocol.json', dict(calibrated_corners=True))
            runner.record(folder/'flight/source-hashes.json', {})
            runner.record(folder/'process.json', dict(returncode=1))
            runner.record(folder/'result.json', dict(passed=True))
            for active in (False, True):
                plan = dict(protocol=dict(calibrated_corners=active), sources={})
                with self.assertRaisesRegex(RuntimeError, 'Unexpected capture'):
                    runner.validate(folder, 4101, plan)
