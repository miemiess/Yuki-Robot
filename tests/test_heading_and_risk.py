import heapq
import math
import platform
import statistics
import sys
import time
import unittest
from dataclasses import replace
from functools import partial
from typing import NamedTuple

from planner.algorithms import make_planner
from planner.algorithms.heading_astar import HeadingAStarPlanner
from planner.decision import CONTINUE, DETOUR, SAFE_HOLD, WAIT, decide
from planner.graph import PlanningGraph
from planner.map_loader import load_map
from planner.models import SWEPT_TURN_VIOLATION, Blockage, Edge, FabMap, Node, Robot
from planner.risk_decision import ClearingTime, decide_risk


ROBOT = Robot("test", "Test robot", 1.0, 1.6, 0.05, 1.5)


def make_graph(points, edges, unsafe=()):
    nodes = {key: Node(key, *point, safe_hold=key not in unsafe) for key, point in points.items()}
    return PlanningGraph(FabMap("test map", nodes, tuple(edges)), ROBOT)


def corner_graph():
    return make_graph(
        {"S": (0, 0), "A": (0, -2), "B": (2, -2), "J": (2, 0), "G": (2, 2)},
        [
            Edge("S", "J", 2, 1.1, 1),
            Edge("J", "G", 2, 1.1, 1),
            Edge("S", "A", 2, 2.5, 1),
            Edge("A", "B", 2, 2.5, 1),
            Edge("B", "J", 2, 2.5, 1),
        ],
    )


def turn_cost_graph():
    return make_graph(
        {"S": (0, 0), "A": (2, 1), "G": (4, 0)},
        [
            Edge("S", "A", math.sqrt(5), 2.5, 1),
            Edge("A", "G", math.sqrt(5), 2.5, 1),
            Edge("S", "G", 6, 2.5, 1),
        ],
    )


def risk_graph(unsafe=(), *, with_detour=True):
    edges = [Edge("S", "G", 2, 2.5, 1), Edge("S", "A", 3, 2.5, 1)]
    if with_detour:
        edges.append(Edge("A", "G", 3, 2.5, 1))
    return make_graph({"S": (0, 0), "A": (1, -1), "G": (2, 0), "X": (3, 0)}, edges, unsafe)


class BlindResult(NamedTuple):
    path: tuple[str, ...]
    distance_m: float
    travel_time_s: float
    expanded: int


def blind_shortest(graph, start_node, goal_node):
    """Distance-weighted, node-only Dijkstra using the same static edge checks and closures."""
    best = [math.inf] * len(graph.node_ids)
    best[start_node] = 0.0
    parent = {}
    queue = [(0.0, start_node)]
    expanded = 0
    while queue:
        distance, node = heapq.heappop(queue)
        if distance != best[node]:
            continue
        expanded += 1
        if node == goal_node:
            nodes, times = [node], []
            while nodes[-1] != start_node:
                prev, edge = parent[nodes[-1]]
                nodes.append(prev)
                times.append(graph.time[edge])
            return BlindResult(tuple(graph.node_ids[n] for n in reversed(nodes)), distance, sum(times), expanded)
        for state in graph.succ[node]:
            edge, nxt = graph.state_edge[state], graph.state_node[state]
            candidate = distance + graph.map.edges[edge].length_m
            if math.isfinite(graph.time[edge]) and candidate < best[nxt]:
                best[nxt] = candidate
                parent[nxt] = node, edge
                heapq.heappush(queue, (candidate, nxt))
    return BlindResult((), math.inf, math.inf, expanded)


class HeadingAStarTest(unittest.TestCase):
    def test_shorter_arrival_fails_swept_turn_but_other_heading_works(self):
        graph = corner_graph()
        blind = blind_shortest(graph, graph.node_index["S"], graph.node_index["G"])
        baseline = make_planner("astar", graph, "S", "G").plan()
        heading = HeadingAStarPlanner(graph, "S", "G", angular_speed_rad_s=math.pi / 2).plan()

        self.assertEqual((blind.path, blind.distance_m), (("S", "J", "G"), 4))
        violations = graph.validator.check_path(blind.path)
        self.assertEqual([v.code for v in violations], [SWEPT_TURN_VIOLATION])
        self.assertEqual(violations[0].available_m, ROBOT.required_width_m)
        self.assertEqual(violations[0].required_m, ROBOT.swept_diameter_m)
        self.assertEqual(baseline.path, ("S", "A", "B", "J", "G"))
        self.assertEqual(heading.path, baseline.path)
        self.assertEqual(graph.validator.check_path(heading.path), [])
        self.assertEqual((heading.distance_m, baseline.travel_time_s, heading.travel_time_s), (8, 8, 10))

    def test_turn_time_changes_the_optimal_route(self):
        graph = turn_cost_graph()
        baseline = make_planner("astar", graph, "S", "G").plan()
        fast = HeadingAStarPlanner(graph, "S", "G", angular_speed_rad_s=2).plan()
        slow = HeadingAStarPlanner(graph, "S", "G", angular_speed_rad_s=0.5).plan()
        self.assertEqual(baseline.path, ("S", "A", "G"))
        self.assertEqual(fast.path, baseline.path)
        self.assertAlmostEqual(fast.travel_time_s, 2 * math.sqrt(5) + math.atan(0.5))
        self.assertEqual((slow.path, slow.travel_time_s), (("S", "G"), 6))

    def test_initial_heading_turn_time_and_clearance(self):
        graph = corner_graph()
        free = HeadingAStarPlanner(graph, "A", "B", angular_speed_rad_s=math.pi / 2).plan()
        headed = HeadingAStarPlanner(graph, "A", "B", "S", angular_speed_rad_s=math.pi / 2).plan()
        self.assertEqual((free.path, free.travel_time_s), (("A", "B"), 2))
        self.assertEqual((headed.path, headed.travel_time_s), (("A", "B"), 3))

        graph.block("B", "J")
        wrong = HeadingAStarPlanner(graph, "J", "G", "S", angular_speed_rad_s=1).plan()
        aligned = HeadingAStarPlanner(graph, "J", "G", "B", angular_speed_rad_s=1).plan()
        self.assertFalse(wrong.feasible)
        self.assertEqual((aligned.path, aligned.travel_time_s), (("J", "G"), 2))

    def test_exact_swept_clearance_is_legal(self):
        graph = corner_graph()
        widened = tuple(
            replace(edge, aisle_width_m=ROBOT.swept_diameter_m) if edge.aisle_width_m == 1.1 else edge
            for edge in graph.map.edges
        )
        graph = PlanningGraph(replace(graph.map, edges=widened), ROBOT)
        result = HeadingAStarPlanner(graph, "S", "G", angular_speed_rad_s=math.pi / 2).plan()
        self.assertEqual((result.path, result.travel_time_s), (("S", "J", "G"), 5))

    def test_replan_honors_block_reopen_and_speed_change(self):
        graph = corner_graph()
        planner = HeadingAStarPlanner(graph, "S", "G", angular_speed_rad_s=math.pi / 2)
        blocked = planner.replan([graph.block("A", "B")])
        self.assertEqual((blocked.path, blocked.distance_m, blocked.travel_time_s), ((), math.inf, math.inf))
        reopened = planner.replan([graph.unblock("A", "B")])
        slowed = planner.replan([graph.set_speed_limit("A", "B", 0.5)])
        self.assertEqual((reopened.travel_time_s, slowed.travel_time_s), (10, 12))
        moved = planner.replan([], start="B", arrived_from="A")
        self.assertEqual((moved.path, moved.travel_time_s), (("B", "J", "G"), 5))

    def test_permanent_edge_constraints_and_unreachable(self):
        for edge in (
            Edge("S", "G", 2, 2.5, 1, keep_out=True),
            Edge("S", "G", 2, 2.5, 1, blocked=True),
            Edge("S", "G", 2, 1, 1),
        ):
            with self.subTest(edge=edge):
                graph = make_graph({"S": (0, 0), "G": (2, 0)}, [edge])
                self.assertFalse(HeadingAStarPlanner(graph, "S", "G", angular_speed_rad_s=1).plan().feasible)

    def test_start_equals_goal(self):
        graph = corner_graph()
        result = HeadingAStarPlanner(graph, "J", "J", "S", angular_speed_rad_s=1).plan()
        self.assertEqual((result.path, result.travel_time_s, result.distance_m), (("J",), 0, 0))

    def test_invalid_angular_speed(self):
        graph = corner_graph()
        for value in (0, -1, math.nan, math.inf, -math.inf, True, "1", math.ulp(0.0)):
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "angular_speed_rad_s"):
                HeadingAStarPlanner(graph, "S", "G", angular_speed_rad_s=value)

    def test_invalid_start_goal_or_arrival(self):
        graph = corner_graph()
        for start, goal, previous in (("X", "G", None), ("S", "X", None), ("S", "G", "G")):
            with self.subTest(start=start, goal=goal, previous=previous), self.assertRaises(ValueError):
                HeadingAStarPlanner(graph, start, goal, previous, angular_speed_rad_s=1)


class RiskDecisionTest(unittest.TestCase):
    def test_sensitivity_changes_action_and_preserves_graph(self):
        graph = risk_graph()
        blockage, forecast = Blockage("S", "G"), ClearingTime(0, 2, 7)
        before = graph.time[:]
        neutral = decide_risk(graph, "S", "G", blockage, forecast, sensitivity=0)
        cautious = decide_risk(graph, "S", "G", blockage, forecast, sensitivity=1)
        self.assertEqual(graph.time, before)
        self.assertEqual(
            (neutral.action, neutral.route.path, neutral.hold_node, neutral.eta_s), (WAIT, ("S", "G"), "S", 5)
        )
        self.assertEqual(
            (cautious.action, cautious.route.path, cautious.hold_node, cautious.eta_s),
            (DETOUR, ("S", "A", "G"), None, 6),
        )
        self.assertEqual(neutral.wait_risk.expected_eta_s, cautious.wait_risk.expected_eta_s)
        self.assertAlmostEqual(cautious.wait_risk.p90_eta_s, 9 - math.sqrt(3.5))
        self.assertEqual(neutral.wait_risk.score_s, 5)
        self.assertEqual(cautious.wait_risk.score_s, cautious.wait_risk.p90_eta_s)
        self.assertEqual(cautious.detour_risk.score_s, 6)

    def test_degenerate_forecast_waits_on_exact_eta_tie(self):
        graph = risk_graph()
        for sensitivity in (0, 0.5, 1):
            with self.subTest(sensitivity=sensitivity):
                result = decide_risk(
                    graph, "S", "G", Blockage("S", "G", 100), ClearingTime(4, 4, 4), sensitivity=sensitivity
                )
                self.assertEqual((result.action, result.eta_s), (WAIT, 6))
                self.assertEqual(result.wait_risk, result.detour_risk)

    def test_eta_tie_tolerance_matches_decide(self):
        """Rounding noise up to 1e-9 s is a tie and waits; a real difference detours."""
        graph = risk_graph()  # driving takes 2 s and the detour 6 s, so waiting 4 s is a tie
        for excess, action in ((-1e-6, WAIT), (0, WAIT), (5e-10, WAIT), (2e-9, DETOUR), (1e-6, DETOUR)):
            clearing = 4 + excess
            for sensitivity in (0, 0.5, 1):
                with self.subTest(excess=excess, sensitivity=sensitivity):
                    risk = decide_risk(
                        graph, "S", "G", Blockage("S", "G"), ClearingTime(clearing, clearing, clearing),
                        sensitivity=sensitivity,
                    )
                    exact = decide(graph, "S", "G", [Blockage("S", "G", clearing)])
                    self.assertEqual((risk.action, exact.action), (action, action))

    def test_forecast_zero_and_endpoint_modes(self):
        for forecast, mean, p90 in (
            (ClearingTime(0, 0, 0), 0, 0),
            (ClearingTime(0, 0, 10), 10 / 3, 10 - math.sqrt(10)),
            (ClearingTime(0, 10, 10), 20 / 3, math.sqrt(90)),
            (ClearingTime(5, 14, 15), 34 / 3, 14),
        ):
            with self.subTest(forecast=forecast):
                self.assertAlmostEqual(forecast.expected_s, mean)
                self.assertAlmostEqual(forecast.p90_s, p90)
        huge = ClearingTime(0, 1e308, 1e308)
        self.assertTrue(math.isfinite(huge.expected_s))
        self.assertAlmostEqual(huge.p90_s / 1e308, math.sqrt(0.9))

    def test_invalid_forecast(self):
        for values in (
            (-1, 0, 1), (1, 0, 2), (0, 2, 1), (0, math.nan, 1), (0, 1, math.inf),
            (-math.inf, 0, 1), (False, 0, 1), ("0", 0, 1),
        ):
            with self.subTest(values=values), self.assertRaisesRegex(ValueError, "ordered"):
                ClearingTime(*values)

    def test_invalid_sensitivity_and_unknown_edge(self):
        graph = risk_graph()
        for value in (-0.1, 1.1, math.nan, math.inf, True, "0"):
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "sensitivity"):
                decide_risk(graph, "S", "G", Blockage("S", "G"), sensitivity=value)
        with self.assertRaisesRegex(ValueError, "no edge"):
            decide_risk(graph, "S", "G", Blockage("S", "X"), ClearingTime(0, 0, 0))

    def test_deterministic_fallback_matches_existing_decisions(self):
        graph = risk_graph()
        for clearing in (None, math.inf, 0, 4, 7):
            with self.subTest(clearing=clearing):
                blockage = Blockage("S", "G", clearing)
                baseline = decide(graph, "S", "G", [blockage])
                risk = decide_risk(graph, "S", "G", blockage)
                self.assertEqual(
                    (risk.action, risk.eta_s, risk.hold_node), (baseline.action, baseline.eta_s, baseline.hold_node)
                )
                self.assertEqual(risk.route.path, baseline.route.path)
        with self.assertRaisesRegex(ValueError, "zero or more"):
            decide_risk(graph, "S", "G", Blockage("S", "G", -1))

    def test_no_detour_wait_with_forecast_or_safe_hold_if_unknown(self):
        graph = risk_graph(with_detour=False)
        blockage = Blockage("S", "G")
        waiting = decide_risk(graph, "S", "G", blockage, ClearingTime(0, 2, 7))
        holding = decide_risk(graph, "S", "G", blockage)
        self.assertEqual((waiting.action, waiting.eta_s, waiting.detour_risk), (WAIT, 5, None))
        self.assertEqual(
            (holding.action, holding.eta_s, holding.hold_node, holding.route), (SAFE_HOLD, math.inf, "S", None)
        )

    def test_dynamic_closure_can_remove_the_only_detour(self):
        graph = risk_graph()
        graph.block("A", "G")
        result = decide_risk(graph, "S", "G", Blockage("S", "G"), ClearingTime(0, 2, 7), sensitivity=1)
        self.assertEqual((result.action, result.route.path, result.detour.feasible), (WAIT, ("S", "G"), False))
        self.assertEqual(graph.blocked_edges(), {graph.map.edge_index("A", "G")})

    def test_unsafe_start_requires_detour_or_reachable_safe_hold(self):
        forecast, blockage = ClearingTime(0, 0, 0), Blockage("S", "G")
        alternate = decide_risk(risk_graph(("S",)), "S", "G", blockage, forecast)
        nearby = decide_risk(risk_graph(("S",), with_detour=False), "S", "G", blockage, forecast)
        no_hold = decide_risk(risk_graph(("S", "A"), with_detour=False), "S", "G", blockage, forecast)
        self.assertEqual((alternate.action, alternate.wait_risk), (DETOUR, None))
        self.assertEqual((nearby.action, nearby.hold_node, nearby.route), (SAFE_HOLD, "A", None))
        self.assertEqual((no_hold.action, no_hold.hold_node), (SAFE_HOLD, None))

    def test_already_unreachable_and_irrelevant_blockage(self):
        graph, forecast = risk_graph(), ClearingTime(0, 2, 7)
        for start, goal, expected_path in (("S", "G", ("S", "G")), ("S", "S", ("S",))):
            result = decide_risk(graph, start, goal, Blockage("S", "A"), forecast)
            self.assertEqual((result.action, result.route.path, result.wait_risk), (CONTINUE, expected_path, None))

        unreachable = decide_risk(graph, "S", "X", Blockage("S", "G"), forecast)
        self.assertEqual(
            (unreachable.action, unreachable.original.feasible, unreachable.eta_s), (SAFE_HOLD, False, math.inf)
        )


def benchmark():
    """Run from the repository root with python -m tests.test_heading_and_risk --benchmark."""
    batch_size, rounds = 4000, 9
    cases = (
        ("corner", corner_graph(), "S", "G", math.pi / 2),
        ("turn-cost", turn_cost_graph(), "S", "G", 0.5),
        ("sample", PlanningGraph(load_map("configs/maps/sample_fab.json"), ROBOT), "S1", "G2", math.pi / 2),
    )
    print(platform.platform(), "Python", platform.python_version(), f"{rounds} x {batch_size} solves per solver and case")
    for name, graph, start, goal, angular_speed in cases:
        astar = make_planner("astar", graph, start, goal)
        heading = HeadingAStarPlanner(graph, start, goal, angular_speed_rad_s=angular_speed)
        blind = partial(blind_shortest, graph, graph.node_index[start], graph.node_index[goal])
        solvers = (blind, astar.plan, heading.plan)
        samples = [[] for _ in solvers]
        for solve in solvers:
            for _ in range(300):
                solve()
        for repetition in range(rounds):
            for offset in range(len(solvers)):
                i = (repetition + offset) % len(solvers)
                solve = solvers[i]
                began = time.perf_counter_ns()
                for _ in range(batch_size):
                    solve()
                samples[i].append((time.perf_counter_ns() - began) / batch_size / 1000)
        medians = list(map(statistics.median, samples))
        print(name, start, goal)
        for label, solve, median in zip(("blind", "astar", "heading_astar"), solvers, medians):
            result = solve()
            print(f"  {label:13} {median:.3f} us/query, {result.expanded:2} expanded, {result.distance_m:.3f} m,"
                  f" {result.travel_time_s:.6f} s, {'->'.join(result.path)}")
        print(f"  heading overhead vs astar {medians[2] - medians[1]:+.3f} us ({medians[2] / medians[1] - 1:+.1%})")

    sample = cases[-1][1]
    for sensitivity in (0, 0.5, 1):
        result = decide_risk(sample, "A2", "G1", Blockage("A2", "A3"), ClearingTime(0, 10, 35),
                             sensitivity=sensitivity, arrived_from="A1")
        print(f"risk {sensitivity:g} {result.action} ETA={result.eta_s:.6f} s wait={result.wait_risk} detour={result.detour_risk}")


if __name__ == "__main__":
    if sys.argv[1:] == ["--benchmark"]:
        benchmark()
    else:
        unittest.main()
