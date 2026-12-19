import math
import unittest

from drone_inspection.replay import ogre2_pixel_ray
from gazebo.rear_seam import pixel_ray, seam_wall


class RearSeamTest(unittest.TestCase):
    def test_duplicate_direction_matches_calibrated_first_column(self):
        for pitch in (math.radians(60), math.radians(-60)):
            x, z = -math.cos(pitch), math.sin(pitch)
            y = math.cos(pitch)*math.sin(math.pi)
            expected = ogre2_pixel_ray((x,-y,z),128)
            self.assertEqual(expected, pixel_ray((x,y,z),128))
            self.assertEqual(expected, pixel_ray((x,-y,z),128))
            self.assertNotEqual(expected, ogre2_pixel_ray((x,y,z),128))

    def test_other_channels_unchanged(self):
        for deg in range(-177,180,3):
            yaw = math.radians(deg)
            ray = (.5*math.cos(yaw),.5*math.sin(yaw),-math.sqrt(.75))
            self.assertEqual(pixel_ray(ray,128), ogre2_pixel_ray(ray,128))

    def setUp(self):
        self.points = {(-4,-60): (.008,3.536,.026), (-4,60): (.009,3.537,.025),
                       (-4,59): (.007,3.620,.125), (-4,58): (.007,3.697,.217),
                       (-4,57): (.006,3.767,.300)}

    def test_measured_segment_both_directions(self):
        self.assertEqual(seam_wall(self.points,-4),0)
        reverse = {(4,-col):(y,x,z) for (_,col),(x,y,z) in self.points.items()}
        self.assertEqual(seam_wall(reverse,4),1)

    def test_reject_missing_duplicate_or_neighbor(self):
        for key in self.points:
            incomplete = self.points.copy()
            del incomplete[key]
            self.assertIsNone(seam_wall(incomplete,-4))

    def test_height_tolerance_is_per_endpoint_with_both_rays_required(self):
        points = {(-4,-60):(6.50728,1.53359,.02851), (-4,60):(6.50855,1.53481,.03162),
                  (-4,59):(6.50743,1.61671,.12785), (-4,58):(6.50637,1.69111,.21524),
                  (-4,57):(6.50572,1.75925,.29569)}
        self.assertEqual(seam_wall(points,-4,endpoint=-60),0)
        self.assertIsNone(seam_wall(points,-4,endpoint=60))
        del points[-4,60]
        self.assertIsNone(seam_wall(points,-4,endpoint=-60))

    def test_reject_disagreement_depth_jump_or_nonplanar_segment(self):
        for col, point in ((60,(.01,3.536,.01)),(58,(.008,3.680,.460)),
                           (57,(.022,3.767,.300)),(58,(.007,3.550,.217))):
            self.assertIsNone(seam_wall({**self.points,(-4,col):point},-4))

    def test_reject_competing_planes(self):
        points = {key:(x,y-.020,z) for key,(x,y,z) in self.points.items()}
        for i in range(1,4):
            points[-4,-60+i] = (.008+i*.075,3.516,.026+i*.08)
        self.assertEqual(seam_wall({k:v for k,v in points.items() if k[1]!=59},-4),1)
        self.assertIsNone(seam_wall(points,-4))
