from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from gazebo import repeat_shortcut as runner


class ShortcutSeriesTests(unittest.TestCase):
    def test_command_preserves_sensor_and_clock_flags(self):
        original = ['python3', '-u', 'gazebo/capture_clocked_coverage.py',
                    '--native-clock-reader', 'reader', '--shared-verification',
                    '--brake-capture', 'old', '--brake-audit', 'old', '--heading-audit', 'old',
                    '--build', 'old', '--output', 'old']
        with patch.object(runner, 'read', return_value=dict(seed=4101, command=original)):
            with self.assertRaises(ValueError):
                runner.command(4102, 'build', 'run')
            cmd = runner.command(4101, 'build', 'run')
        self.assertNotIn('old', cmd)
        self.assertIn('--retained-shortcut', cmd)
        self.assertIn('--short-switch', cmd)
        self.assertIn('--shared-verification', cmd)
        self.assertEqual(cmd[cmd.index('--native-clock-reader')+1], 'reader')
        self.assertEqual(cmd[-4:], ['--build', 'build', '--output', 'run'])

    def test_plan_refuses_changes_before_another_launch(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            manifest = root/'manifest.json'
            runner.record(manifest, dict(source_sha256={}, configuration={}))
            runner.record(root/'sources.json', {})
            runner.record(root/'build-metadata.json', {})
            with (patch.object(runner, 'OUTPUT', root/'series'),
                  patch.object(runner, 'MANIFEST', manifest),
                  patch.object(runner, 'REPLAY', root),
                  patch.object(runner, 'BUILD', root),
                  patch.object(runner, 'preflight', return_value={}),
                  patch.object(runner, 'command', return_value=['capture']) as command):
                first = runner.freeze()
                self.assertEqual(first['seeds'], list(range(4101, 4111)))
                self.assertEqual(first['required_passes'], 10)
                self.assertEqual(runner.freeze(), first)
                command.return_value = ['changed']
                with self.assertRaisesRegex(RuntimeError, 'definition changed'):
                    runner.freeze()
                self.assertEqual(runner.read(root/'series/plan.json'), first)
