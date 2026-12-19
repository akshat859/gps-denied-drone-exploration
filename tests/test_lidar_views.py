import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from itertools import product

from drone_inspection.frontier_3d import visible_frontiers
from drone_inspection.lidar_views import SampledLidarView, recent_ray_channels


class SampledLidarViewTests(unittest.TestCase):
    def test_recent_channels_use_accepted_scans_and_allow_intermittently_usable_rays(self):
        with TemporaryDirectory() as directory:
            beams = Path(directory) / "beams.csv"
            beams.write_text("scan_time_ns,elevation_deg,bearing_deg\n"
                             "1,-15,165\n1,0,-180\n"
                             "2,0,180\n3,0,-180\n4,0,180\n"
                             "5,-15,165\n", encoding="utf-8")
            self.assertIsNone(recent_ray_channels(beams, {1, 2}))
            # A channel available in even one recent accepted scan is retained.
            self.assertEqual(recent_ray_channels(beams, {1, 2, 3}), {(-1, 115), (0, 0)})
            # The older observation and a later unaccepted one cannot restore it.
            self.assertEqual(recent_ray_channels(beams, {1, 2, 3, 4}), {(0, 0)})

    def test_measured_blind_channels_remove_the_recorded_false_verification_view(self):
        target = (13, 0, 2)
        # The south wall blocks adjacent rays beyond y=0, as in the capture.
        free = set(product(range(10, 20), range(0, 6), range(0, 6))) - {target}
        position = (9.25, 1.75, 1.75)
        recorded_heading = .7398563454621948
        nominal = SampledLidarView(recorded_heading, .08)
        usable = set(product(range(-5, 6), range(120))) - {(-1, 115), (-1, 116)}
        masked = SampledLidarView(recorded_heading, .08, available_channels=usable)
        self.assertEqual(nominal.verification_visible(position, {target}, free, 5, .315), {target})
        self.assertFalse(masked.verification_visible(position, {target}, free, 5, .315))
        self.assertIsNone(masked.direction(-1, -5))

    def test_available_channel_filter_preserves_a_usable_view(self):
        target = (8, 0, 1)
        free = set(product(range(-2, 12), range(-3, 4), range(-2, 5))) - {target}
        position = (.13, .15, .75)
        usable = SampledLidarView(0, .08, available_channels={(0, 60)})
        empty = SampledLidarView(0, .08, available_channels=set())
        self.assertEqual(usable.verification_visible(position, {target}, free, 5, 0), {target})
        self.assertFalse(empty.visible(position, {target}, free, 5, 0))

    def test_verification_requires_clear_adjacent_bearings(self):
        target = (8, 0, 1)
        free = set(product(range(-2, 12), range(-3, 4), range(-2, 5))) - {target}
        model = SampledLidarView(0, .08)
        position = (.13, .15, .75)
        self.assertEqual(model.verification_visible(position, {target}, free, 5, 0), {target})
        occluded_neighbors = free - {(5, -1, 1), (7, 1, 1)}
        self.assertEqual(model.visible(position, {target}, occluded_neighbors, 5, 0), {target})
        self.assertEqual(model.verification_visible(position, {target}, occluded_neighbors, 5, 0), set())

    def test_a_voxel_between_elevation_rows_becomes_visible_after_a_height_change(self):
        target = (8, 0, 1)
        free = set(product(range(-2, 12), range(-3, 4), range(-2, 5))) - {target}
        low, high = (0.13, 0.25, 0.25), (0.13, 0.25, 0.75)
        model = SampledLidarView(0, 0.08)
        self.assertEqual(visible_frontiers(low, {target}, free, 5, 0), {target})
        self.assertEqual(model.visible(low, {target}, free, 5, 0), set())
        self.assertEqual(model.visible(high, {target}, free, 5, 0), {target})
        self.assertEqual(model.visible(high, {target}, free - {(4, 0, 1)}, 5, 0), set())
        self.assertEqual(model.visible(high, {target}, free, 3.5, 0), set())

    def test_omits_the_same_cubemap_seam_channels_as_the_mapper(self):
        model = SampledLidarView(0, 0.08)
        self.assertIsNone(model.direction(0, 15))
        self.assertIsNotNone(model.direction(0, 60))
