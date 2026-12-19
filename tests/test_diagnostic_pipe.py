import os
import sys
import time
import unittest

from gazebo.analyze_diagnostic_pipe import summarize
from gazebo.capture_diagnostic_pipe import ObservedPipe, queued_bytes


class DiagnosticPipeTests(unittest.TestCase):
    def test_distinguishes_slow_reader_with_queued_data_from_empty_read_wait(self):
        trace = dict(capacity_bytes=4096, sample_error=None, limit_reached=False,
            lines=[[1, None, 1, 10_000_000, None],
                   [2, 10_000_000, 90_000_000, 91_000_000, ['SUPERVISOR', 'P', '20000000']],
                   [3, 91_000_000, 92_000_000, 150_000_000, None]],
            samples=[[20_000_000, 20_000_010, 4096], [100_000_000, 100_000_010, 0]])
        receipts = {('SUPERVISOR', 'P', 20_000_000): (92_000_000, 94_000_000)}
        result = summarize(trace, receipts, 0, 160_000_000)
        gap, wait = result['slow_reader_intervals']
        self.assertEqual((gap['stage'], gap['occupancy']['full']), ('between_line_reads', 1))
        self.assertEqual((wait['stage'], wait['occupancy']['nonempty']), ('reading_line', 0))
        self.assertEqual(result['streams']['SUPERVISOR']['peaks']['end_to_end_ms']['end_to_end_ms'], 74)

    def test_pairs_late_diagnostic_with_its_original_emission_window(self):
        trace = dict(capacity_bytes=4096, sample_error=None, limit_reached=True,
            lines=[[1, None, 0, 20, ['CLOCKSYNC', 'S', '5']],
                   [2, 20, 22, 45, ['SUPERVISOR', 'P', '10']]], samples=[[4, 5, 0]])
        result = summarize(trace, {('CLOCKSYNC', 'S', 5): (21, None)}, 0, 15)
        self.assertFalse(result['trace_complete'])
        self.assertEqual(result['streams']['CLOCKSYNC']['matched'], 1)
        self.assertIsNone(result['streams']['CLOCKSYNC']['peaks']['observer_to_processing_ms'])
        self.assertEqual(result['streams']['SUPERVISOR']['tap_lines_without_receipt'], [2])

    @unittest.skipUnless(sys.platform.startswith('linux'), 'uses Linux pipe occupancy')
    def test_real_pipe_sampler_sees_full_pipe_without_consuming_bytes(self):
        read_fd, write_fd = os.pipe()
        tap = ObservedPipe(os.fdopen(read_fd))
        try:
            os.write(write_fd, b'start\n')
            lines = iter(tap)
            self.assertEqual(next(lines), 'start\n')
            size = tap.capacity_bytes
            os.write(write_fd, (b'x' * (size - 1)) + b'\n')
            deadline = time.monotonic() + 1
            while not any(row[2] == size for row in tap.samples) and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertTrue(any(row[2] == size for row in tap.samples))
            self.assertEqual(queued_bytes(read_fd), size)
            self.assertEqual(len(next(lines)), size)
            lines.close()
        finally:
            tap.close()
            os.close(write_fd)
        self.assertIsNone(tap.sample_error)
