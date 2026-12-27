"""Boundary cases of the planner, and the medium-size load-test map."""

import json
import math
import random
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from helpers import CONFIGS, FAB, ROBOTS, ROOT, oracle_time, small_map
from planner.algorithms import ALGORITHMS, make_planner
from planner.constraints import explain_shortest
from planner.decision import CONTINUE, DETOUR, SAFE_HOLD, WAIT, decide
from planner.graph import PlanningGraph
from planner.map_loader import load_map
from planner.models import INSUFFICIENT_AISLE_WIDTH, KEEP_OUT_ZONE, SWEPT_TURN_VIOLATION, Blockage

MEDIUM_PATH = CONFIGS / "maps" / "medium_fab.json"
MEDIUM = load_map(MEDIUM_PATH)


def plans(graph, start, goal, arrived_from=None):
    return [make_planner(name, graph, start, goal, arrived_from).plan() for name in ALGORITHMS]


class StartEqualsGoalTest(unittest.TestCase):
    def test_zero_cost_even_with_a_heading_or_in_a_keep_out_zone(self):
        for fab, node, arrived_from in ((FAB, "A2", "A1"), (FAB, "A2", None), (MEDIUM, "D07", None)):
            for result in plans(PlanningGraph(fab, ROBOTS["class_b"]), node, node, arrived_from):
                self.assertEqual((result.path, result.travel_time_s, result.distance_m), ((node,), 0, 0))

    def test_blockages_do_not_matter(self):
        graph = PlanningGraph(FAB, ROBOTS["class_b"])
        for name in ALGORITHMS:
            result = decide(graph, "A2", "A2", [Blockage("A2", "A3"), Blockage("A1", "A2", 5)], algorithm=name)
            self.assertEqual((result.action, result.eta_s), (CONTINUE, 0))

    def test_shortest_path_is_the_node_itself(self):
        report = explain_shortest(FAB, ROBOTS["class_c"], "S1", "S1")
        self.assertEqual((report.path, report.distance_m, report.rejected), (("S1",), 0, False))


class InvalidNodeTest(unittest.TestCase):
    def test_unknown_nodes(self):
        graph = PlanningGraph(FAB, ROBOTS["class_b"])
        for name in ALGORITHMS:
            for start, goal in (("nope", "G1"), ("S1", "nope"), ("", "G1"), ("s1", "G1"), ("nope", "nope")):
                with self.subTest(name, start=start, goal=goal), self.assertRaisesRegex(ValueError, "unknown node"):
                    decide(graph, start, goal, [], algorithm=name)

    def test_unknown_blockage_or_heading(self):
        graph = PlanningGraph(FAB, ROBOTS["class_b"])
        before = list(graph.time)
        for kwargs in (
            {"blockages": [Blockage("A2", "A3", 5), Blockage("S1", "G1", 5)]},
            {"blockages": [Blockage("A2", "nope")]},
            {"blockages": [], "arrived_from": "G4"},
        ):
            with self.assertRaisesRegex(ValueError, "no edge between"):
                decide(graph, "A2", "G1", **kwargs)
        self.assertEqual(graph.time, before)


class UnreachableEndpointTest(unittest.TestCase):
    def assert_no_route(self, fab, start, goal):
        graph = PlanningGraph(fab, ROBOTS["class_a"])
        for name in ALGORITHMS:
            result = make_planner(name, graph, start, goal).plan()
            self.assertEqual((result.path, result.travel_time_s), ((), math.inf))
            held = decide(graph, start, goal, [Blockage(fab.edges[0].u, fab.edges[0].v, 5)], algorithm=name)
            self.assertEqual((held.action, held.route, held.hold_node), (SAFE_HOLD, None, start))

    def test_endpoint_inside_a_keep_out_zone(self):
        for start, goal in (("D07", "A01"), ("A01", "D07")):
            self.assert_no_route(MEDIUM, start, goal)
            report = explain_shortest(MEDIUM, ROBOTS["class_a"], start, goal)
            self.assertIn(KEEP_OUT_ZONE, {v.code for v in report.violations})

    def test_node_without_aisles_and_separate_island(self):
        nodes = {"A": (0, 0), "B": (10, 0), "LONE": (0, 20), "I1": (50, 0), "I2": (60, 0)}
        fab = small_map(nodes, [("A", "B", 4), ("I1", "I2", 4)])
        for start, goal in (("A", "LONE"), ("LONE", "A"), ("A", "I2"), ("I2", "A")):
            with self.subTest(start=start, goal=goal):
                self.assert_no_route(fab, start, goal)
                self.assertIsNone(explain_shortest(fab, ROBOTS["class_a"], start, goal))


class CriticalClearingTimeTest(unittest.TestCase):
    def test_exact_threshold_and_its_neighbours(self):
        """20 s to drive on, 40 s to detour: both are exact floats, so T_clear* is exactly 20."""
        graph = PlanningGraph(FAB, ROBOTS["class_b"])
        cases = (
            (0, WAIT), (math.nextafter(20, 0), WAIT), (20, WAIT), (20 + 1e-9, DETOUR), (1e300, DETOUR), (None, DETOUR),
        )
        for name in ALGORITHMS:
            for clearing, action in cases:
                with self.subTest(name, clearing=clearing):
                    result = decide(graph, "A2", "G1", [Blockage("A2", "A3", clearing)], "A1", name)
                    self.assertEqual((result.action, result.critical_clearing_time_s), (action, 20))

    def test_thresholds_across_the_medium_map(self):
        """Just below T_clear* wait, just above it detour.

        Exactly at a T_clear* that is not a round number, decide() may land on either side:
        T_direct + (T_detour - T_direct) can exceed T_detour by one rounding step. The two
        ETAs are then equal for any practical purpose, and that is what is checked.
        """
        rng = random.Random(4)
        graph = PlanningGraph(MEDIUM, ROBOTS["class_b"])
        checked = 0
        while checked < 40:
            start, goal = rng.sample(list(MEDIUM.nodes), 2)
            path = make_planner("astar", graph, start, goal).plan().path
            if not path or not MEDIUM.nodes[start].safe_hold:
                continue

            def at(clearing):
                return decide(graph, start, goal, [Blockage(path[0], path[1], clearing)])

            critical = at(None).critical_clearing_time_s
            if critical is None or critical < 1e-3:  # no detour, or an equally fast one
                continue
            self.assertEqual(at(critical - 1e-6).action, WAIT)
            self.assertEqual(at(critical + 1e-6).action, DETOUR)
            tie = at(critical)
            self.assertIn(tie.action, (WAIT, DETOUR))
            self.assertAlmostEqual(tie.t_wait_s, tie.t_detour_s, places=9)
            checked += 1


class RepeatedChangeTest(unittest.TestCase):
    def test_blockages_pile_up_and_clear_again(self):
        """Block the current route again and again until nothing is left, then reopen in reverse."""
        graph = PlanningGraph(FAB, ROBOTS["class_b"])
        mapped = list(graph.time)
        planners = [make_planner(name, graph, "S1", "G1") for name in ALGORITHMS]
        results = [p.plan() for p in planners]
        history = [results[0].travel_time_s]
        blocked = []
        while results[0].feasible:
            path = results[0].path
            middle = len(path) // 2
            blocked.append((path[middle - 1], path[middle]))
            changed = [graph.block(*blocked[-1])]
            results = [p.replan(changed) for p in planners]
            expected = oracle_time(FAB, graph.robot, "S1", "G1", times=dict(enumerate(graph.time)))
            for result in results:
                self.assertAlmostEqual(min(result.travel_time_s, 1e9), min(expected, 1e9))
            history.append(results[0].travel_time_s)
        self.assertGreaterEqual(len(blocked), 3)
        self.assertEqual(history, sorted(history))

        while blocked:
            changed = [graph.unblock(*blocked.pop())]
            history.pop()
            for planner in planners:
                self.assertAlmostEqual(planner.replan(changed).travel_time_s, history[-1])
        self.assertEqual(graph.time, mapped)

    def test_same_aisle_blocked_and_reopened_many_times(self):
        graph = PlanningGraph(MEDIUM, ROBOTS["class_a"])
        planner = make_planner("dstar_lite", graph, "STK1", "STK2")
        first = planner.plan()
        for _ in range(50):
            detour = planner.replan([graph.block("C06", "C07"), graph.block("C06", "C07")])
            self.assertGreater(detour.travel_time_s, first.travel_time_s)
            self.assertEqual(planner.replan([graph.unblock("C06", "C07")]).travel_time_s, first.travel_time_s)

    def test_duplicate_blockage_uses_the_longest_time(self):
        graph = PlanningGraph(FAB, ROBOTS["class_b"])
        result = decide(graph, "A2", "G1", [Blockage("A2", "A3", 8), Blockage("A3", "A2", 45)])
        self.assertEqual(result.action, DETOUR)


class MediumMapTest(unittest.TestCase):
    def test_scale_and_variety(self):
        self.assertTrue(80 <= len(MEDIUM.nodes) <= 120)
        widths = {e.aisle_width_m for e in MEDIUM.edges}
        self.assertTrue({1.35, 2.4, 3.6} <= widths)
        self.assertTrue(MEDIUM.keep_out_zones)
        self.assertTrue(any(e.keep_out for e in MEDIUM.edges))

    def test_every_rejection_reason_occurs(self):
        cases = (
            ("class_b", "B01", "B12", None),
            ("class_c", "B01", "B12", INSUFFICIENT_AISLE_WIDTH),
            ("class_c", "C12", "T11BC", SWEPT_TURN_VIOLATION),
            ("class_a", "D08", "C09", KEEP_OUT_ZONE),
        )
        for robot, start, goal, code in cases:
            with self.subTest(robot, start=start, goal=goal):
                report = explain_shortest(MEDIUM, ROBOTS[robot], start, goal)
                self.assertEqual({v.code for v in report.violations}, {code} if code else set())
                self.assertTrue(plans(PlanningGraph(MEDIUM, ROBOTS[robot]), start, goal)[0].feasible)

    def test_algorithms_match_the_oracle(self):
        rng = random.Random(6)
        for robot in ROBOTS.values():
            graph = PlanningGraph(MEDIUM, robot)
            for _ in range(6):
                start, goal = rng.sample(list(MEDIUM.nodes), 2)
                expected = oracle_time(MEDIUM, robot, start, goal)
                for result in plans(graph, start, goal):
                    self.assertAlmostEqual(min(result.travel_time_s, 1e9), min(expected, 1e9))
                    if result.feasible:
                        self.assertEqual(graph.validator.check_path(result.path), [])

    def test_benchmark_accepts_a_map(self):
        with tempfile.TemporaryDirectory() as folder:
            target = Path(folder) / "medium.csv"
            command = [sys.executable, "-m", "benchmarks.run_all", "--runs", "3", "--export", str(target), "--map"]
            done = subprocess.run([*command, str(MEDIUM_PATH)], cwd=ROOT, capture_output=True, encoding="utf-8")
            self.assertEqual(done.returncode, 0, done.stderr)
            report = json.loads(target.with_suffix(".json").read_text(encoding="utf-8"))
            self.assertEqual([m["name"] for m in report["maps"]], ["medium_fab"])
            self.assertIn("--map", target.with_suffix(".md").read_text(encoding="utf-8"))
            bad = subprocess.run([*command, "missing.json"], cwd=ROOT, capture_output=True, encoding="utf-8")
            self.assertEqual(bad.returncode, 2)
            self.assertNotIn("Traceback", bad.stderr)


if __name__ == "__main__":
    unittest.main()
