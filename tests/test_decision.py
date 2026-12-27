import math
import random
import unittest

from helpers import CONFIGS, FAB, ROBOTS, small_map
from planner.algorithms import ALGORITHMS
from planner.decision import CONTINUE, DETOUR, SAFE_HOLD, WAIT, decide
from planner.graph import PlanningGraph
from planner.map_loader import load_scenarios
from planner.models import Blockage


class DecisionTest(unittest.TestCase):
    def setUp(self):
        self.graph = PlanningGraph(FAB, ROBOTS["class_b"])

    def decide(self, *blockages, start="A2", goal="G1", algorithm="astar", graph=None, **kwargs):
        return decide(graph or self.graph, start, goal, [Blockage(*b) for b in blockages], algorithm=algorithm, **kwargs)

    def test_official_scenario_file(self):
        fab, robots, cases = load_scenarios(CONFIGS / "scenarios" / "wait_vs_detour.json")
        for case in cases:
            for algorithm in ALGORITHMS:
                with self.subTest(case["id"], algorithm=algorithm):
                    graph = PlanningGraph(fab, robots[case["robot"]])
                    result = decide(
                        graph, case["start"], case["goal"], case["blockages"], case["arrived_from"], algorithm
                    )
                    self.assertEqual(result.action, case["expected"]["action"])
                    if "path" in case["expected"]:
                        self.assertEqual(list(result.route.path), case["expected"]["path"])

    def test_formula_and_break_even(self):
        for algorithm in ALGORITHMS:
            result = self.decide(("A2", "A3", 8), algorithm=algorithm)
            self.assertAlmostEqual(result.t_direct_remaining_s, 20)
            self.assertAlmostEqual(result.t_wait_s, 28)
            self.assertAlmostEqual(result.t_detour_s, 40)
            critical = result.critical_clearing_time_s
            self.assertAlmostEqual(critical, 20)
            for clearing, action in ((critical - 0.01, WAIT), (critical, WAIT), (critical + 0.01, DETOUR)):
                self.assertEqual(self.decide(("A2", "A3", clearing), algorithm=algorithm).action, action)

    def test_unknown_clearing_time(self):
        result = self.decide(("A2", "A3"))
        self.assertEqual((result.action, result.t_wait_s), (DETOUR, math.inf))

    def test_all_blocked(self):
        cut = [("A2", "A3"), ("P1", "P2"), ("M2", "M3"), ("N2", "N3")]
        held = self.decide(*cut)
        self.assertEqual((held.action, held.hold_node, held.route), (SAFE_HOLD, "A2", None))
        # One aisle with a known clearing time turns the hold into a wait.
        waiting = self.decide(*cut[:3], ("N2", "N3", 60))
        self.assertEqual(waiting.action, WAIT)
        self.assertIn("N2", waiting.route.path)

    def test_waits_for_the_aisle_that_gives_the_earliest_arrival(self):
        # The direct aisle clears after 100 s, the bypass after 10 s.
        result = self.decide(("A2", "A3", 100), ("P1", "P2", 10), ("M2", "M3"), ("N2", "N3"))
        self.assertEqual((result.action, result.t_clear_s), (WAIT, 10))
        self.assertAlmostEqual(result.eta_s, 50)
        self.assertIn("P1", result.route.path)

    def test_blockage_elsewhere(self):
        result = self.decide(("S2", "N1", 5))
        self.assertEqual((result.action, result.route), (CONTINUE, result.original))

    def test_no_waiting_where_parking_is_unsafe(self):
        result = self.decide(("M3", "M4", 0.5), start="M3", goal="G2")
        self.assertEqual((result.action, result.t_wait_s), (DETOUR, math.inf))
        # With no detour either, hold at the nearest safe node instead.
        fab = small_map({"A": (0, 0), "B": (10, 0), "C": (20, 0)}, [("A", "B", 4), ("B", "C", 4)])
        nodes = {**fab.nodes, "B": type(fab.nodes["B"])("B", 10, 0, safe_hold=False)}
        fab = type(fab)("line", nodes, fab.edges)
        graph = PlanningGraph(fab, ROBOTS["class_b"])
        result = self.decide(("B", "C", 5), start="B", goal="C", graph=graph)
        self.assertEqual((result.action, result.hold_node), (SAFE_HOLD, "A"))

    def test_robot_that_never_had_a_route(self):
        fab = small_map({"A": (0, 0), "B": (10, 0)}, [("A", "B", 1.0)])
        result = self.decide(("A", "B", 5), start="A", goal="B", graph=PlanningGraph(fab, ROBOTS["class_c"]))
        self.assertEqual((result.action, result.hold_node), (SAFE_HOLD, "A"))

    def test_graph_is_left_unchanged(self):
        before = list(self.graph.time)
        self.decide(("A2", "A3", 8), ("P1", "P2"))
        self.assertEqual(self.graph.time, before)

    def test_bad_clearing_time(self):
        for value in (-1, math.nan):
            with self.assertRaisesRegex(ValueError, "zero or more"):
                self.decide(("A2", "A3", value))

    def test_algorithms_agree_on_random_blockages(self):
        rng = random.Random(3)
        graphs = [PlanningGraph(FAB, r) for r in ROBOTS.values()]
        for _ in range(150):
            graph = rng.choice(graphs)
            start, goal = rng.sample(list(FAB.nodes), 2)
            blockages = [(e.u, e.v, rng.choice([None, 0, 5, 20, 60])) for e in rng.sample(FAB.edges, rng.randint(1, 6))]
            results = [
                self.decide(*blockages, start=start, goal=goal, graph=graph, algorithm=a) for a in ALGORITHMS
            ]
            # On an exact ETA tie between two routes a blockage may miss one of them, so compare ETAs.
            for other in results[1:]:
                self.assertAlmostEqual(min(other.eta_s, 1e9), min(results[0].eta_s, 1e9))


if __name__ == "__main__":
    unittest.main()
