import csv
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from drone_inspection import lidar_heading, replay, voxel_coverage
from gazebo.beam_buffer import buffered_beams
from gazebo.check_beam_buffer import check


class BeamBufferTests(unittest.TestCase):
    def test_raw_block_boundary_preserves_timestamp_order(self):
        with buffered_beams(Path('.')) as scratch:
            table = scratch / 'handoff_beams.csv'
            table.writerow(('scan_time_ns', 'hit'))
            stamps = range(2**55, 2**55 + 1025)
            for stamp in stamps:
                table.writerow((stamp, 0))
            for _ in range(2):
                self.assertEqual([r['scan_time_ns'] for r in table], list(stamps))

    def test_corrected_batches_are_independent(self):
        with buffered_beams(Path('.')) as scratch:
            table = scratch / 'handoff_heading_beams.csv'
            writer = lidar_heading.csv.DictWriter(table, fieldnames=['endpoint_z_m'])
            writer.writeheader()
            writer.writerows([])
            row = {'endpoint_z_m': -0.125}
            writer.writerows([row])
            row['endpoint_z_m'] = 0.5
            writer.writerows([row])
            next(iter(table))['endpoint_z_m'] = 9
            self.assertEqual([r['endpoint_z_m'] for r in table], [-0.125, 0.5])

    def test_projected_rows_can_be_read_again_after_heading_changes(self):
        with buffered_beams(Path('.')) as scratch:
            raw = scratch / 'handoff_beams.csv'
            with raw.open('w') as stream:
                writer = replay.csv.writer(stream)
                writer.writerow(('hit', 'endpoint_x_m'))
                writer.writerow((1, 1.23456789012345))
            row = next(iter(lidar_heading.csv.DictReader(raw)))
            self.assertEqual(row['hit'], '1')
            row['endpoint_x_m'] = 0
            self.assertEqual(next(iter(raw))['endpoint_x_m'], 1.23456789012345)

    def test_zero_axis_and_zero_range_are_present(self):
        with buffered_beams(Path('.')) as scratch:
            registered = scratch / 'handoff_registered_beams.csv'
            with registered.open('w') as stream:
                writer = voxel_coverage.csv.DictWriter(stream, fieldnames=['surface_axis', 'free_range_m'])
                writer.writeheader()
                writer.writerows([dict(surface_axis=0, free_range_m=0.0), {}])
            first, second = voxel_coverage.csv.DictReader(registered)
            self.assertEqual(first, dict(surface_axis='0', free_range_m='0.0'))
            self.assertFalse(second.get('surface_axis'))

    def test_exception_restores_csv(self):
        with self.assertRaises(RuntimeError):
            with buffered_beams(Path('.')) as scratch:
                self.assertEqual(scratch / 'other.csv', Path('other.csv'))
                raise RuntimeError
        self.assertIs(replay.csv, csv)
        self.assertIs(voxel_coverage.csv, csv)

    @patch('gazebo.check_beam_buffer.build_snapshot')
    def test_rejects_route_change_even_when_coverage_matches(self, build):
        with TemporaryDirectory() as directory:
            run = Path(directory)
            (run / 'handoff_map-01.json').write_text('{"free": [], "path_m": []}')
            build.return_value = dict(free=[], path_m=[(1, 2, 3)])
            with self.assertRaisesRegex(ValueError, 'path_m'):
                check(run, 1)
