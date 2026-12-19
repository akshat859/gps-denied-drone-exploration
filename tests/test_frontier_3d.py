import csv
import json
import math
import tempfile
import unittest
from itertools import pairwise, product
from pathlib import Path

from drone_inspection.frontier_3d import (
    center, landing_cells, plan, plan_survey, replay_plans, remaining_route_budget,
    swept_cells, visible_frontiers, visible_top_faces,
)
from drone_inspection.replay import MODEL


class Frontier3DTests(unittest.TestCase):
    def test_incomplete_verification_gets_one_bounded_second_view_then_exploration(self):
        free = set(product(range(-2, 14), range(-3, 4), range(6)))
        hits = set(product(range(-3, 15), range(-4, 5), range(-1, 7))) - free
        hits = {c for c in hits if c[0] < 14 or abs(c[1]) == 4 or c[2] in (-1, 6)}
        target = (20, 0, 2)
        start, local, another = center((0, 0, 2)), center((0, 1, 2)), center((0, 2, 2))
        def exploration(point, targets, traversable, distance, height):
            return targets if point[0] >= .75 else set()
        def verification(point, targets, traversable, distance, height):
            return targets if point in (local, another) else set()
        def rate(point, targets, distance):
            return len(targets) / (6 * distance + 4), 0
        options = dict(view_range_m=5, sensor_height_m=0, view_model=exploration,
                       verification_view_model=verification, verification_score=rate,
                       reobserve={target}, prefer_conflicts=True, max_goal_distance_m=10)
        previous = dict(survey_goal_m=start, survey_kind="conflicts", survey_target_voxels=[target])
        _, path, second = plan_survey(start, free, hits, 1, .1, previous=previous, **options)
        self.assertEqual(second["survey_kind"], "conflicts")
        self.assertTrue(second["survey_followup"])
        self.assertFalse(second["survey_transit"])
        self.assertEqual(path[-1], local)
        self.assertEqual(second["survey_target_voxels"], [target])
        for a, b in pairwise(path):
            self.assertLessEqual(swept_cells(a, b, .1) | landing_cells(a, b, .1), free)
        # Keep a feasible second view while approaching it, without chaining
        # another detour or exceeding its one-section allowance.
        _, _, retained = plan_survey(start, free, hits, 1, .1, previous=second, **options)
        self.assertTrue(retained["survey_followup"])
        self.assertTrue(retained["survey_goal_retained"])
        _, _, no_longer_achievable = plan_survey(start, free, hits, 1, .1, previous=second,
                                                **dict(options, verification_score=lambda *args: (0, 1)))
        self.assertEqual(no_longer_achievable["survey_kind"], "unknown")
        self.assertNotIn("survey_followup", no_longer_achievable)
        _, _, resumed_exploration = plan_survey(local, free, hits, 1, .1, previous=second, **options)
        self.assertEqual(resumed_exploration["survey_kind"], "unknown")
        self.assertNotIn("survey_followup", resumed_exploration)
        # A delayed followup that is now more than one section away is released.
        _, _, too_far = plan_survey(center((8, 0, 2)), free, hits, 1, .1, previous=second, **options)
        self.assertEqual(too_far["survey_kind"], "unknown")
        self.assertNotIn("survey_followup", too_far)
        for overrides, available in ((dict(reobserve=set()), free),
                                     (dict(verification_score=lambda *args: (0, 1)), free),
                                     (dict(excluded_goals={local, another}), free),
                                     ({}, free - {(0, 1, 0)})):
            _, _, fallback = plan_survey(start, available, hits, 1, .1, previous=previous,
                                         **dict(options, **overrides))
            self.assertEqual(fallback["survey_kind"], "unknown")
            self.assertNotIn("survey_followup", fallback)
        outcome, empty, _ = plan_survey(start, free, hits, 1, .1, previous=previous,
                                       **dict(options, max_goal_distance_m=0))
        self.assertEqual(outcome, "no_frontier_within_budget")
        self.assertFalse(empty)

    def test_new_conflict_detour_preserves_goal_and_remaining_clear_route(self):
        free = set(product(range(-2, 14), range(-3, 4), range(6)))
        hits = set(product(range(-3, 15), range(-4, 5), range(-1, 7))) - free
        old, new = (20, 0, 2), (20, 1, 2)
        start, distant, local = center((0, 0, 2)), center((8, 0, 2)), center((0, 1, 2))
        def views(point, targets, traversable, range_m, height):
            visible = {old} if point == distant else {new} if point == local else set()
            return targets & visible
        def score(point, targets, distance):
            return len(targets) / (6 * distance + 4), 0
        previous = dict(survey_goal_m=distant, survey_kind="conflicts",
                        survey_target_voxels=[old], free=[new])
        options = dict(view_range_m=5, sensor_height_m=0, view_model=views,
                       verification_view_model=views, verification_score=score,
                       reobserve={old, new}, max_goal_distance_m=10)
        outcome, path, detour = plan_survey(start, free, hits, 1, .1, previous=previous, **options)
        self.assertEqual(outcome, "route_proposed")
        self.assertEqual(path[-1], local)
        self.assertFalse(detour["survey_transit"])
        self.assertEqual(detour["survey_resume"]["survey_goal_m"], distant)
        for a, b in pairwise(path):
            self.assertLessEqual(swept_cells(a, b, .1) | landing_cells(a, b, .1), free)
        _, _, resumed = plan_survey(local, free, hits, 1, .1, previous=detour, **options)
        self.assertEqual(resumed["survey_goal_m"], distant)
        self.assertTrue(resumed["survey_goal_retained"])
        self.assertNotIn("survey_resume", resumed)
        for prev, available, budget in ((dict(previous, free=[]), free, 10),
                                       (previous, free, 4.5),
                                       (previous, free - {(0, 1, 0)}, 10)):
            _, _, unchanged = plan_survey(start, available, hits, 1, .1, previous=prev,
                                          **dict(options, max_goal_distance_m=budget))
            self.assertEqual(unchanged["survey_goal_m"], distant)
            self.assertNotIn("survey_resume", unchanged)
        # If a detour becomes unviewable or its descent gets blocked, recheck
        # the suspended goal rather than committing to the obsolete detour.
        _, _, cancelled = plan_survey(start, free - {(0, 1, 0)}, hits, 1, .1,
                                      previous=detour, **options)
        self.assertEqual(cancelled["survey_goal_m"], distant)
        self.assertNotIn("survey_resume", cancelled)
        # A later handoff can still reach the original goal even when the
        # extra trip through the detour no longer fits the remaining mission.
        _, _, shortened = plan_survey(start, free, hits, 1, .1, previous=detour,
                                      **dict(options, max_goal_distance_m=4.5))
        self.assertEqual(shortened["survey_goal_m"], distant)
        self.assertTrue(shortened["survey_goal_retained"])
        self.assertNotIn("survey_resume", shortened)

    def test_verification_rate_can_prefer_a_shorter_useful_goal(self):
        free = set(product(range(-2, 14), range(-3, 4), range(6)))
        hits = set(product(range(-3, 15), range(-4, 5), range(-1, 7))) - free
        targets = {(20, i, 2) for i in range(3)}
        def views(point, cells, traversable, range_m, height):
            return cells if point[0] >= 4.25 else cells & {(20, 0, 2)} if point[0] >= .75 else set()
        options = dict(view_range_m=5, sensor_height_m=0, view_model=views,
                       reobserve=targets, prefer_conflicts=True)
        position = center((0, 0, 2))
        _, _, largest = plan_survey(position, free, hits, 3, .1, **options)
        self.assertEqual(largest["survey_goal_m"][0], 4.25)
        def rate(point, cells, distance):
            return len(cells) / (6 * distance + 4), 0
        outcome, path, efficient = plan_survey(position, free, hits, 3, .1,
                                              verification_score=rate, **options)
        self.assertEqual(outcome, "route_proposed")
        self.assertEqual(efficient["survey_goal_m"][0], .75)
        self.assertFalse(efficient["survey_transit"])
        self.assertEqual(efficient["survey_target_voxels"], [(20, 0, 2)])
        for a, b in pairwise(path):
            self.assertLessEqual(swept_cells(a, b, .1), free)
            self.assertLessEqual(landing_cells(a, b, .1), free)

    def test_current_connector_is_included_without_spending_an_extra_grid_step(self):
        free = set(product(range(-2, 14), range(-3, 4), range(6)))
        hits = set(product(range(-3, 15), range(-4, 5), range(-1, 7))) - free
        position, target = (.256, .25, 1.25), (20, 0, 2)

        def distant_view(point, targets, traversable, range_m, height):
            return targets if point[0] >= 5.25 else set()

        options = dict(view_range_m=5, sensor_height_m=0, view_model=distant_view,
                       reobserve={target}, prefer_conflicts=True)
        self.assertEqual(plan_survey(position, free, hits, 3, .1,
                                    max_goal_distance_m=5, **options)[0], "no_frontier_within_budget")
        budget = remaining_route_budget(position, 2, 3)
        self.assertAlmostEqual(budget, 5.006)
        outcome, first, survey = plan_survey(position, free, hits, 3, .1,
                                            max_goal_distance_m=budget, **options)
        self.assertEqual(outcome, "route_proposed")
        self.assertLessEqual(sum(math.dist(a, b) for a, b in pairwise(first)), 3)
        self.assertTrue(survey["survey_transit"])
        outcome, second, completed = plan_survey(first[-1], free, hits, 3, .1, previous=survey,
                                                max_goal_distance_m=remaining_route_budget(first[-1], 1, 3), **options)
        self.assertEqual(outcome, "route_proposed")
        self.assertFalse(completed["survey_transit"])
        self.assertEqual(second[-1], survey["survey_goal_m"])
        self.assertLessEqual(sum(math.dist(a, b) for a, b in pairwise(second)), 3)
        self.assertEqual(remaining_route_budget(position, 0, 3), 0)
        self.assertLessEqual(remaining_route_budget((.499, .499, 1.499), 1, 3), 3)
        for a, b in pairwise(first + second[1:]):
            self.assertLessEqual(swept_cells(a, b, .1), free)
            self.assertLessEqual(landing_cells(a, b, .1), free)

    def test_remaining_mission_distance_replaces_an_unfinishable_distant_goal(self):
        free = set(product(range(-2, 14), range(-3, 4), range(6)))
        hits = set(product(range(-3, 15), range(-4, 5), range(-1, 7))) - free
        near, far = (20, 0, 2), (20, 1, 2)

        def views(point, targets, traversable, range_m, height):
            visible = {near, far} if point[0] >= 4.25 else {near} if point[0] >= 1.25 else set()
            return visible & targets

        options = dict(view_range_m=5, sensor_height_m=0, view_model=views,
                       reobserve={near, far}, prefer_conflicts=True)
        position = center((0, 0, 2))
        outcome, path, survey = plan_survey(position, free, hits, 1.5, .1, **options)
        self.assertEqual(outcome, "route_proposed")
        self.assertGreater(survey["survey_full_route_distance_m"], 2)
        self.assertTrue(survey["survey_transit"])
        outcome, bounded, update = plan_survey(position, free, hits, 1.5, .1, previous=survey,
                                              max_goal_distance_m=2, **options)
        self.assertEqual(outcome, "route_proposed")
        self.assertFalse(update["survey_goal_retained"])
        self.assertEqual(update["survey_goal_m"][0], 1.25)
        self.assertLessEqual(update["survey_full_route_distance_m"], 2)
        self.assertEqual(update["survey_goal_budget_m"], 2)
        self.assertLessEqual(sum(math.dist(a, b) for a, b in pairwise(bounded)), 1.5)
        for a, b in pairwise(bounded):
            self.assertLessEqual(swept_cells(a, b, .1), free)
            self.assertLessEqual(landing_cells(a, b, .1), free)
        outcome, stopped, _ = plan_survey(position, free, hits, 1.5, .1, max_goal_distance_m=0, **options)
        self.assertEqual(outcome, "no_frontier_within_budget")
        self.assertFalse(stopped)

    def test_verification_phase_selects_conflicts_before_unknown_frontiers(self):
        free = set(product(range(-2, 14), range(-3, 4), range(6)))
        hits = set(product(range(-3, 15), range(-4, 5), range(-1, 7))) - free
        hits = {c for c in hits if c[0] < 14 or abs(c[1]) == 4 or c[2] in (-1, 6)}
        target = (3, 0, 2)
        free.remove(target)
        hits.add(target)
        outcome, path, survey = plan_survey(
            center((0, 0, 2)), free, hits, 1, .1, view_range_m=5, sensor_height_m=0,
            view_model=visible_frontiers, reobserve={target}, prefer_conflicts=True)
        self.assertEqual(outcome, "route_proposed")
        self.assertEqual(survey["survey_kind"], "conflicts")
        self.assertEqual(survey["survey_target_voxels"], [target])
        for a, b in pairwise(path):
            self.assertLessEqual(swept_cells(a, b, .1), free)
            self.assertLessEqual(landing_cells(a, b, .1), free)

        # Reaching a verification goal gives unseen cells the next selection.
        goal = tuple(survey["survey_goal_m"])
        outcome, exploration, next_survey = plan_survey(
            goal, free, hits, 1, .1, view_range_m=5, sensor_height_m=0,
            view_model=visible_frontiers, reobserve={target}, prefer_conflicts=True, previous=survey)
        self.assertEqual(outcome, "route_proposed")
        self.assertEqual(next_survey["survey_kind"], "unknown")
        self.assertNotIn(target, next_survey["survey_target_voxels"])
        for a, b in pairwise(exploration):
            self.assertLessEqual(swept_cells(a, b, .1), free)
            self.assertLessEqual(landing_cells(a, b, .1), free)

        # A retained verification goal keeps its target until reached.
        outcome, _, retained = plan_survey(
            center((0, 0, 2)), free, hits, .5, .1, view_range_m=5, sensor_height_m=0,
            view_model=visible_frontiers, reobserve={target}, prefer_conflicts=True, previous=survey)
        self.assertEqual(outcome, "route_proposed")
        self.assertTrue(retained["survey_goal_retained"])
        self.assertEqual(retained["survey_kind"], "conflicts")

        # Once that exploration goal is reached, verification gets a turn again.
        outcome, _, verification = plan_survey(
            tuple(next_survey["survey_goal_m"]), free, hits, 1, .1,
            view_range_m=5, sensor_height_m=0, view_model=visible_frontiers,
            reobserve={target}, prefer_conflicts=True, previous=next_survey)
        self.assertEqual(outcome, "route_proposed")
        self.assertEqual(verification["survey_kind"], "conflicts")

        enclosed = hits | (set(product(range(-3, 15), range(-4, 5), range(-1, 7))) - free)
        outcome, _, fallback = plan_survey(
            goal, free, enclosed, 1, .1, view_range_m=5, sensor_height_m=0,
            view_model=visible_frontiers, reobserve={target}, prefer_conflicts=True, previous=survey)
        self.assertEqual(outcome, "route_proposed")
        self.assertEqual(fallback["survey_kind"], "conflicts")

    def test_distant_survey_goal_is_retained_across_short_clear_route_sections(self):
        free = set(product(range(-2, 14), range(-3, 4), range(6)))
        hits = set(product(range(-3, 15), range(-4, 5), range(-1, 7))) - free
        hits = {c for c in hits if c[0] < 14 or abs(c[1]) == 4 or c[2] in (-1, 6)}
        start = center((0, 0, 2))
        options = dict(view_range_m=1.5, sensor_height_m=0, view_model=visible_frontiers)
        self.assertEqual(plan(start, free, hits, 1, .1, view_range_m=1.5)[0], "no_frontier_within_budget")
        outcome, path, survey = plan_survey(start, free, hits, 1, .1, **options)
        self.assertEqual(outcome, "route_proposed")
        self.assertTrue(survey["survey_transit"])
        self.assertGreater(math.dist(start, survey["survey_goal_m"]), 1)
        self.assertLessEqual(sum(math.dist(a, b) for a, b in pairwise(path)), 1)
        for a, b in pairwise(path):
            self.assertLessEqual(swept_cells(a, b, .1), free)
            self.assertLessEqual(landing_cells(a, b, .1), free)
        outcome, onward, update = plan_survey(path[-1], free, hits, 1, .1, previous=survey, **options)
        self.assertEqual(outcome, "route_proposed")
        self.assertTrue(update["survey_goal_retained"])
        self.assertEqual(update["survey_goal_m"], survey["survey_goal_m"])
        self.assertLess(math.dist(onward[-1], update["survey_goal_m"]),
                        math.dist(path[-1], update["survey_goal_m"]))
        observed = set(survey["survey_target_voxels"])
        outcome, _, released = plan_survey(path[-1], free, hits | observed, 1, .1, previous=survey, **options)
        self.assertFalse(released.get("survey_goal_retained", False))
        self.assertTrue(observed.isdisjoint(released.get("survey_target_voxels", ())))
        barrier = set(product((6,), range(-3, 4), range(6)))
        outcome, blocked_path, _ = plan_survey(path[-1], free - barrier, hits | barrier, 1, .1,
                                              previous=survey, **options)
        self.assertEqual(outcome, "no_frontier_within_budget")
        self.assertEqual(blocked_path, ())

    def test_vertical_trial_cannot_take_a_clear_horizontal_detour(self):
        free = set(product(range(-3, 5), range(-3, 4), (0, 1, 2)))
        start = center((0, 0, 1))
        self.assertEqual(plan(start, free, set(), 3, 0.65, vertical_only=True),
                         ("no_frontier_within_budget", ()))
        self.assertEqual(plan(start, free, set(), 3, 0.65)[0], "route_proposed")

    def test_view_requires_clear_sight_to_the_unknown_cell(self):
        start, frontier = center((0, 0, 0)), (3, 0, 0)
        clear = {(0, 0, 0), (1, 0, 0), (2, 0, 0)}
        self.assertEqual(visible_frontiers(start, {frontier}, clear, 2, 0), {frontier})
        self.assertEqual(visible_frontiers(start, {frontier}, clear - {(1, 0, 0)}, 2, 0), set())
        self.assertEqual(visible_frontiers(start, {frontier}, clear, 1, 0), set())

    def test_view_proposal_reaches_new_unknown_without_entering_it(self):
        free = set(product(range(-2, 9), range(-3, 4), range(-3, 4)))
        # Bound the corridor with observed obstacles on five sides. Its far end is unknown.
        hits = set(product(range(-3, 10), range(-4, 5), range(-4, 5))) - free
        hits = {cell for cell in hits if cell[0] < 9 or abs(cell[1]) == 4 or abs(cell[2]) == 4}
        start = center((4, 0, 0))
        self.assertEqual(plan(start, free, hits, 0.5)[0], "no_frontier_within_budget")
        outcome, path = plan(start, free, hits, 0.5, view_range_m=2.25)
        self.assertEqual(outcome, "route_proposed")
        self.assertEqual(path, (start, center((5, 0, 0))))
        self.assertLessEqual(swept_cells(*path, 0.5), free)

    def test_reobservation_proposes_a_view_of_a_cell_that_remains_blocked(self):
        free = set(product(range(-2, 9), range(-3, 4), range(-3, 4)))
        hits = set(product(range(-3, 10), range(-4, 5), range(-4, 5))) - free
        start, target = center((4, 0, 0)), (9, 0, 0)
        self.assertEqual(plan(start, free, hits, 0.5, view_range_m=2.25), ("no_frontier_within_budget", ()))
        outcome, path = plan(start, free, hits, 0.5, view_range_m=2.25, reobserve={target})
        self.assertEqual(outcome, "route_proposed")
        self.assertEqual(path, (start, center((5, 0, 0))))
        self.assertTrue(swept_cells(*path, 0.5).isdisjoint(hits))

    def test_top_face_reobservation_prefers_a_steep_clear_view(self):
        free = set(product(range(-2, 6), range(-2, 3), range(5)))
        target = (4, 0, 1)
        free.remove(target)
        start = center((2, 0, 1))
        high = center((2, 0, 2))
        self.assertEqual(visible_top_faces(start, {target}, free, 2, 0), set())
        self.assertEqual(visible_top_faces(high, {target}, free, 2, 0), {target})
        self.assertEqual(visible_top_faces(high, {target}, free - {(3, 0, 1)}, 2, 0), set())
        self.assertEqual(plan(start, free, {target}, 0.5, 0.1, view_range_m=2, require_clear_descent=True,
                              reobserve={target}, surface_targets={target}), ("route_proposed", (start, high)))

    def test_flat_scan_cannot_clear_the_airframe_above_and_below(self):
        free = set(product(range(-4, 5), range(-4, 5), (0,)))
        self.assertEqual(plan(center((0, 0, 0)), free, set(), 3),
                         ("insufficient_start_clearance", ()))

    def test_envelope_includes_corners_and_the_whole_leg(self):
        start = center((0, 0, 0))
        end = center((1, 0, 0))
        cells = swept_cells(start, end, 0.5)
        self.assertIn((2, 1, 0), cells)
        self.assertIn((0, 1, 1), cells)
        self.assertNotIn((0, 2, 0), cells)

    def test_vertical_frontier_requires_clearance_and_distance_budget(self):
        free = set(product(range(-3, 4), range(-3, 4), range(-2, 3)))
        start = center((0, 0, 0))
        result, path = plan(start, free, set(), 0.5)
        self.assertEqual(result, "route_proposed")
        self.assertEqual(path, (start, center((0, 0, 1))))
        self.assertEqual(sum(math.dist(a, b) for a, b in pairwise(path)), 0.5)
        self.assertTrue(swept_cells(*path, 0.5) <= free)
        self.assertEqual(plan(start, free, {(0, 0, 2)}, 0.5)[1], (start, center((0, 0, -1))))
        self.assertEqual(plan(start, free, set(), 0.49), ("no_frontier_within_budget", ()))

    def test_replay_emits_decision_and_empty_waypoint_table_for_sparse_map(self):
        timestamp = 1_000_000_000
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            beams = root / "beams.csv"
            poses = root / "poses.jsonl"
            beams.write_text("scan_time_ns,sensor_x_m,sensor_y_m,sensor_z_m,"
                             "endpoint_x_m,endpoint_y_m,endpoint_z_m,hit\n"
                             f"{timestamp},1.25,1.25,1.25,3.25,1.25,1.25,0\n", encoding="utf-8")
            poses.write_text(json.dumps({"header": {"stamp": {"sec": "1"}}, "pose": [
                {"name": MODEL, "position": {"x": 1.25, "y": 1.25, "z": 1.25}},
            ]}) + "\n", encoding="utf-8")
            output = root / "plan"
            self.assertEqual(replay_plans(beams, poses, output, 3), {"insufficient_start_clearance": 1})
            with (output / "decisions.csv").open(encoding="utf-8", newline="") as file:
                decision, = csv.DictReader(file)
            self.assertEqual(int(decision["pose_time_ns"]), timestamp)
            with (output / "proposals.csv").open(encoding="utf-8", newline="") as file:
                self.assertEqual(list(csv.DictReader(file)), [])
