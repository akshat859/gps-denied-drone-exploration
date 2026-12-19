import json
import math
import unittest
from itertools import product
from pathlib import Path

from drone_inspection.frontier_3d import center, plan, plan_survey
from drone_inspection.verification_views import CombinedVerificationView


class CombinedVerificationTests(unittest.TestCase):
    def test_recorded_combination_failure_is_removed_before_scoring(self):
        fixture = json.loads((Path(__file__).parent / "fixtures/combined-view-corner.json").read_text())
        free = set(map(tuple, fixture["free"]))
        targets = set(map(tuple, fixture["targets"]))
        model = CombinedVerificationView(fixture["heading_rad"], .08,
                                         available_channels=fixture["available_channels"])
        self.assertEqual(model.quick_visible(fixture["goal_m"], targets, free, 5, .315), targets)
        self.assertEqual(model.verification_visible(fixture["goal_m"], targets, free, 5, .315),
                         targets - {(8,2,1)})
        calls = model.refined_poses
        self.assertEqual(model.verification_visible(fixture["goal_m"], {(8,2,1)}, free, 5, .315), set())
        self.assertEqual(model.refined_poses, calls)
        # A changed map must invalidate the visibility cache.
        self.assertEqual(model.verification_visible(fixture["goal_m"], targets, set(), 5, .315), set())

    def test_refined_winner_matches_exhaustive_refinement(self):
        free = set(product(range(-2, 10), range(-3, 4), range(6)))
        start = center((0,0,2))
        targets = {(20,0,2), (20,1,2)}
        def quick(point, cells, *args):
            return cells if point[0] >= .75 else set()
        def refined(point, cells, *args):
            return cells if point[0] >= 2.25 else set()
        def score(point, cells, distance):
            return len(cells)/(6*distance+4), 0
        options = dict(view_range_m=5, observation_targets=targets, observation_score=score, revisit_visible=True)
        exact = plan(start, free, set(), 3, .1, view_model=refined, **options)
        shortlisted = plan(start, free, set(), 3, .1, view_model=quick, observation_refine=refined, **options)
        self.assertEqual(shortlisted, exact)

    def exploration_setup(self):
        free = set(product(range(-2,14), range(-3,4), range(6)))
        hits = set(product(range(-3,15), range(-4,5), range(-1,7))) - free
        start, goal, local = center((0,0,2)), center((8,0,2)), center((0,1,2))
        unknown, disputed = (20,0,2), (20,1,2)
        def explore(point, targets, *args):
            return targets & {unknown} if point == goal else set()
        def verify(point, targets, *args):
            return targets & {disputed} if point == local else set()
        def score(point, targets, distance):
            return len(targets)/(6*distance+4), 0
        options = dict(view_range_m=5, sensor_height_m=0, view_model=explore,
                       verification_view_model=verify, verification_refine=verify,
                       verification_score=score, early_verification=True, reobserve={disputed},
                       max_goal_distance_m=10)
        previous = dict(survey_goal_m=goal, survey_kind="unknown", survey_target_voxels=[unknown], free=[disputed])
        return free, hits, start, goal, local, disputed, previous, options

    def test_early_detour_resumes_after_failed_confirmation_and_stays_capped(self):
        free,hits,start,goal,local,disputed,previous,options = self.exploration_setup()
        _, path, detour = plan_survey(start, free, hits, 1, .1, previous=previous, **options)
        self.assertEqual(path[-1], local)
        self.assertEqual(detour["survey_kind"], "conflicts")
        self.assertTrue(detour["survey_exploration_detour"])
        self.assertEqual(detour["survey_resume"]["survey_goal_m"], goal)
        # While en route, retain this detour instead of nesting another.
        _, _, retained = plan_survey(start, free, hits, 1, .1, previous=detour, **options)
        self.assertEqual(retained["survey_goal_m"], local)
        self.assertEqual(retained["survey_resume"], detour["survey_resume"])
        # Arrival supplies no invented observations; the cell is still disputed.
        _, _, resumed = plan_survey(local, free, hits, 1, .1, previous=detour, **options)
        self.assertEqual(resumed["survey_goal_m"], goal)
        self.assertEqual(resumed["survey_kind"], "unknown")
        self.assertNotIn("survey_resume", resumed)
        self.assertIn(goal, map(tuple, resumed["survey_exploration_detours"]))
        # A new conflict on the same exploration goal cannot earn another stop.
        resumed["free"] = [disputed]
        _, _, capped = plan_survey(start, free, hits, 1, .1, previous=resumed, **options)
        self.assertEqual(capped["survey_goal_m"], goal)
        self.assertNotIn("survey_resume", capped)
        _, empty, stopped = plan_survey(start, free, hits, 1, .1, previous=resumed,
                                        **dict(options, max_goal_distance_m=0))
        self.assertFalse(empty)
        self.assertIn(goal, map(tuple, stopped["survey_exploration_detours"]))

    def test_unviewable_or_blocked_detour_releases_to_original_goal(self):
        free,hits,start,goal,local,disputed,previous,options = self.exploration_setup()
        _, _, detour = plan_survey(start, free, hits, 1, .1, previous=previous, **options)
        for available, overrides in ((free, dict(verification_refine=lambda *args: set())),
                                      (free-{(0,1,0)}, {}),
                                      (free, dict(max_goal_distance_m=4.5))):
            _, _, resumed = plan_survey(start, available, hits, 1, .1, previous=detour, **dict(options, **overrides))
            self.assertEqual(resumed["survey_goal_m"], goal)
            self.assertNotIn("survey_resume", resumed)
            self.assertIn(goal, map(tuple, resumed["survey_exploration_detours"]))

    def test_early_detour_needs_whole_section_reserve_and_positive_confirmations(self):
        free,hits,start,goal,local,disputed,previous,options = self.exploration_setup()
        for overrides in (dict(early_verification=False), dict(max_goal_distance_m=4.5),
                          dict(verification_score=lambda *args: (0,1)),
                          dict(verification_refine=lambda *args:set())):
            _, _, survey = plan_survey(start, free, hits, 1, .1, previous=previous, **dict(options, **overrides))
            self.assertEqual(survey["survey_goal_m"], goal)
            self.assertNotIn("survey_resume", survey)
