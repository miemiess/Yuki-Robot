import itertools
import math
import random
import unittest

from helpers import FAB, ROBOTS, oracle_time, random_map, small_map
from planner.algorithms import ALGORITHMS, make_planner
from planner.graph import PlanningGraph


class PlannerTestCase(unittest.TestCase):
    def assert_time(self, actual, expected, message=None):
        if math.isinf(expected):
            self.assertEqual(actual, math.inf, message)
        else:
            self.assertAlmostEqual(actual, expected, places=7, msg=message)

    def assert_legal(self, graph, result, arrived_from=None):
        """The route really runs start to goal, breaks no rule, and costs what it says."""
        if not result.feasible:
            return
        self.assertEqual((result.path[0], result.path[-1]), (result.start, result.goal))
        self.assertEqual(graph.validator.check_path(result.path, arrived_from, graph.blocked_edges()), [])
        edges = [graph.map.edge_index(a, b) for a, b in zip(result.path, result.path[1:])]
        self.assertAlmostEqual(result.travel_time_s, sum(graph.time[e] for e in edges))
        self.assertAlmostEqual(result.distance_m, sum(graph.map.edges[e].length_m for e in edges))


class OptimalityTest(PlannerTestCase):
    def test_every_query_on_the_sample_map(self):
        """All 5 robots, all 420 ordered start/goal pairs, all 3 algorithms against the oracle."""
        for robot in ROBOTS.values():
            graph = PlanningGraph(FAB, robot)
            for start, goal in itertools.permutations(FAB.nodes, 2):
                expected = oracle_time(FAB, robot, start, goal)
                for name in ALGORITHMS:
                    result = make_planner(name, graph, start, goal).plan()
                    self.assert_time(result.travel_time_s, expected, (robot.id, start, goal, name))
                    self.assert_legal(graph, result)

    def test_random_maps(self):
        rng = random.Random(1)
        for _ in range(40):
            fab, robot = random_map(rng), rng.choice(list(ROBOTS.values()))
            graph = PlanningGraph(fab, robot)
            start, goal = rng.sample(list(fab.nodes), 2)
            expected = oracle_time(fab, robot, start, goal)
            for name in ALGORITHMS:
                result = make_planner(name, graph, start, goal).plan()
                self.assert_time(result.travel_time_s, expected)
                self.assert_legal(graph, result)

    def test_heuristic_never_overestimates(self):
        for robot in ROBOTS.values():
            graph = PlanningGraph(FAB, robot)
            for a, b in itertools.permutations(FAB.nodes, 2):
                bound = graph.lower_bound(graph.node_index[a], graph.node_index[b])
                self.assertLessEqual(bound, make_planner("dijkstra", graph, a, b).plan().travel_time_s)

    def test_astar_expands_fewer_states_overall(self):
        graph = PlanningGraph(FAB, ROBOTS["class_a"])
        totals = {
            name: sum(make_planner(name, graph, a, b).plan().expanded for a, b in itertools.permutations(FAB.nodes, 2))
            for name in ("dijkstra", "astar")
        }
        self.assertLess(totals["astar"], totals["dijkstra"])


class QueryTest(PlannerTestCase):
    def test_start_equals_goal(self):
        graph = PlanningGraph(FAB, ROBOTS["class_a"])
        for name in ALGORITHMS:
            result = make_planner(name, graph, "S1", "S1").plan()
            self.assertEqual((result.path, result.travel_time_s, result.distance_m), (("S1",), 0, 0))

    def test_unreachable_goal(self):
        fab = small_map({"A": (0, 0), "B": (10, 0), "C": (20, 0)}, [("A", "B", 3), ("B", "C", 1.0)])
        graph = PlanningGraph(fab, ROBOTS["class_b"])
        for name in ALGORITHMS:
            result = make_planner(name, graph, "A", "C").plan()
            self.assertFalse(result.feasible)
            self.assertEqual((result.path, result.travel_time_s), ((), math.inf))

    def test_unknown_names(self):
        graph = PlanningGraph(FAB, ROBOTS["class_a"])
        for name in ALGORITHMS:
            for start, goal in (("nope", "G1"), ("S1", "nope")):
                with self.assertRaisesRegex(ValueError, "unknown node"):
                    make_planner(name, graph, start, goal)
        with self.assertRaisesRegex(ValueError, "unknown algorithm"):
            make_planner("bfs", graph, "S1", "G1")

    def test_initial_heading_limits_the_first_turn(self):
        # Class C stands at A3 facing east: it cannot turn into the 2.4 m aisle towards G3.
        graph = PlanningGraph(FAB, ROBOTS["class_c"])
        for name in ALGORITHMS:
            free = make_planner(name, graph, "A3", "G3").plan()
            headed = make_planner(name, graph, "A3", "G3", arrived_from="A2").plan()
            self.assertEqual(free.path, ("A3", "G3"))
            self.assertGreater(headed.travel_time_s, free.travel_time_s)
            self.assert_legal(graph, headed, "A2")

    def test_impossible_heading_is_rejected(self):
        graph = PlanningGraph(FAB, ROBOTS["class_c"])
        with self.assertRaisesRegex(ValueError, "cannot have arrived"):
            graph.start_state("M3", "M2")

    def test_edge_blocked_in_the_map_file(self):
        nodes = {"A": (0, 0), "B": (10, 0), "C": (5, 8)}
        fab = small_map(nodes, [("A", "B", 4, {"status": "blocked"}), ("A", "C", 4), ("C", "B", 4)])
        graph = PlanningGraph(fab, ROBOTS["class_b"])
        for name in ALGORITHMS:
            planner = make_planner(name, graph, "A", "B")
            self.assertEqual(planner.plan().path, ("A", "C", "B"))
            self.assertEqual(planner.replan([graph.unblock("A", "B")]).path, ("A", "B"))
            graph.block("A", "B")


class DStarLiteTest(PlannerTestCase):
    def test_random_change_sequences(self):
        """Blocks, reopenings, slowdowns and robot moves: always equal to a fresh oracle solve."""
        rng = random.Random(2)
        for round_ in range(40):
            fab = random_map(rng) if round_ % 4 else FAB
            robot = rng.choice(list(ROBOTS.values()))
            graph = PlanningGraph(fab, robot)
            start, goal = rng.sample(list(fab.nodes), 2)
            planner = make_planner("dstar_lite", graph, start, goal)
            result = planner.plan()
            position, arrived_from = start, None
            for _ in range(12):
                if len(result.path) > 2 and rng.random() < 0.5:
                    step = rng.randrange(1, len(result.path) - 1)
                    position, arrived_from = result.path[step], result.path[step - 1]
                changed = []
                for edge in rng.sample(fab.edges, rng.randint(1, 3)):
                    kind = rng.choice(["block", "block", "unblock", "slow"])
                    if kind == "slow":
                        changed.append(graph.set_speed_limit(edge.u, edge.v, rng.choice([0.2, 0.6, 2.0])))
                    else:
                        changed.append(getattr(graph, kind)(edge.u, edge.v))
                result = planner.replan(changed, position, arrived_from)
                expected = oracle_time(fab, robot, position, goal, arrived_from, dict(enumerate(graph.time)))
                self.assert_time(result.travel_time_s, expected)
                self.assert_legal(graph, result, arrived_from)

    def test_no_change_costs_nothing(self):
        planner = make_planner("dstar_lite", PlanningGraph(FAB, ROBOTS["class_b"]), "S1", "G4")
        first = planner.plan()
        again = planner.replan([])
        self.assertEqual((again.path, again.expanded), (first.path, 0))

    def test_irrelevant_change_costs_nothing(self):
        graph = PlanningGraph(FAB, ROBOTS["class_b"])
        planner = make_planner("dstar_lite", graph, "A3", "G1")
        first = planner.plan()
        again = planner.replan([graph.block("S2", "N1")])
        self.assertEqual((again.path, again.expanded), (first.path, 0))

    def test_repair_reuses_the_tree(self):
        """Across every single-edge blockage, repairs expand far less than solving again."""
        graph = PlanningGraph(FAB, ROBOTS["class_b"])
        repaired = scratch = 0
        for edge in FAB.edges:
            planner = make_planner("dstar_lite", graph, "S1", "G2")
            planner.plan()
            changed = graph.block(edge.u, edge.v)
            repaired += planner.replan([changed]).expanded
            scratch += make_planner("dstar_lite", graph, "S1", "G2").plan().expanded
            graph.unblock(edge.u, edge.v)
        self.assertLess(repaired, scratch / 2)

    def test_full_blockage_then_recovery(self):
        graph = PlanningGraph(FAB, ROBOTS["class_b"])
        planner = make_planner("dstar_lite", graph, "S1", "G1")
        first = planner.plan()
        cut = [("A2", "A3"), ("P1", "P2"), ("M2", "M3"), ("N2", "N3")]
        self.assertFalse(planner.replan([graph.block(*e) for e in cut]).feasible)
        self.assertEqual(planner.replan([graph.unblock(*e) for e in cut]).path, first.path)

    def test_replan_needs_a_plan(self):
        with self.assertRaises(RuntimeError):
            make_planner("dstar_lite", PlanningGraph(FAB, ROBOTS["class_b"]), "S1", "G1").replan([])


if __name__ == "__main__":
    unittest.main()
