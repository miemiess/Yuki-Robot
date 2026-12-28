"""Exactness regressions and an opt-in wall-clock benchmark.

Run the benchmark with python -m tests.test_adaptive_planner --benchmark.
"""

import gc
import platform
import random
import statistics
import sys
import time
import unittest
from dataclasses import replace
from unittest.mock import patch

from benchmarks.benchmark_speed_ace import CONFIGS, MAPS, corridor_fab, percentile
from benchmarks.run_all import cpu_name
from planner.algorithms import make_planner
from planner.algorithms.corridor_alt import corridor_index
from planner.graph import PlanningGraph
from planner.map_loader import load_robots
from planner.models import Edge, FabMap, Node

ROBOTS = load_robots(CONFIGS / "robot_classes" / "micron_placeholder.json")
CASES = ("small", "dense", "medium", "large")
ALGORITHMS = ("auto", "astar", "corridor_alt", "dijkstra")


def _map_for(case):
    if case == "medium":
        return corridor_fab(4, 5, 2027, "fab_medium")
    return MAPS[{"small": "sample_fab", "dense": "grid_30x30", "large": "fab_3600"}[case]]()


def check_result(result, baseline):
    if result.feasible != baseline.feasible:
        raise AssertionError((result, baseline))
    error = abs(result.travel_time_s - baseline.travel_time_s) if result.feasible else 0.0
    if error > 1e-12:
        raise AssertionError((error, result.path, baseline.path))
    return error


class AdaptivePlannerTests(unittest.TestCase):
    def test_small_and_dense_do_not_warm_corridor_index(self):
        with patch("planner.algorithms.corridor_alt.corridor_index", side_effect=AssertionError):
            for case in ("small", "dense"):
                with self.subTest(case=case):
                    graph = PlanningGraph(_map_for(case), ROBOTS["class_a"])
                    self.assertEqual(make_planner("auto", graph, graph.node_ids[0], graph.node_ids[-1]).plan().algorithm,
                                     "astar")
            # Degree two alone does not make a contractable node. Each turn
            # in this staircase is too narrow for the robot's swept envelope.
            nodes = {str(i): Node(str(i), i // 2, (i + 1) // 2) for i in range(160)}
            edges = tuple(Edge(str(i), str(i + 1), 1, 1.2, 1.0) for i in range(159))
            graph = PlanningGraph(FabMap("tight turns", nodes, edges), ROBOTS["class_a"])
            self.assertEqual(make_planner("auto", graph, "0", "159").plan().algorithm, "astar")

    def test_contractable_medium_and_large_match_dijkstra(self):
        rng = random.Random(4)
        for case in ("medium", "large"):
            graph = PlanningGraph(_map_for(case), ROBOTS["class_b"])
            for _ in range(24):
                start, goal = rng.sample(graph.node_ids, 2)
                planner = make_planner("auto", graph, start, goal)
                plan = planner.plan()
                check_result(plan, make_planner("dijkstra", graph, start, goal).plan())
                self.assertEqual(plan.algorithm, "corridor_alt")
                if len(plan.path) >= 3:
                    previous, at, following = plan.path[:3]
                    edge = graph.block(at, following)
                    reroute = planner.replan([edge], at, previous)
                    expected = make_planner("dijkstra", graph, at, goal, previous).plan()
                    check_result(reroute, expected)
                    self.assertEqual(graph.validator.check_path(reroute.path, previous, {edge}), [])
                    graph.unblock(at, following)

    def test_warm_index_updates_without_hints_and_isolated_constraints(self):
        fab = _map_for("medium")
        graph = PlanningGraph(fab, ROBOTS["class_a"])
        wider = PlanningGraph(fab, replace(graph.robot, clearance_m=0.9))
        route = make_planner("auto", graph, "J0_0", "J3_4").plan()
        edge = route.path[1:3]
        then = make_planner("auto", graph, route.start, route.goal)
        self.assertIs(then.index, corridor_index(graph))
        for speed in (0.3, 1.5, None, 1.2):
            if speed is None:
                graph.block(*edge)
            else:
                graph.set_speed_limit(*edge, speed)
            check_result(then.replan([]), make_planner("dijkstra", graph, route.start, route.goal).plan())
            check_result(make_planner("auto", wider, route.start, route.goal).plan(),
                         make_planner("dijkstra", wider, route.start, route.goal).plan())

    def test_sub_nanosecond_improvement_on_contracted_graph(self):
        # The straight path seeds an incumbent. The lower path is longer in
        # metres but ~40 ps faster, and landmark estimates tie the optimum.
        nodes = {str(i): Node(str(i), i, 0) for i in range(140)}
        nodes.update({"D": Node("D", 68, -1), "E": Node("E", 72, -1)})
        speeds = {68: 1.25, 69: 0.2, 70: 0.2, 71: 1.25}
        edges = [Edge(str(i), str(i + 1), 1, 3, speeds.get(i, 0.5)) for i in range(139)]
        edges += [Edge("68", "D", 1, 3, 1.25), Edge("D", "E", 4, 3, 4 / (6.8 - 4e-11)),
                  Edge("E", "72", 1, 3, 1.25)]
        graph = PlanningGraph(FabMap("near tie", nodes, tuple(edges)), ROBOTS["class_a"])
        result = make_planner("auto", graph, "69", "71").plan()
        check_result(result, make_planner("dijkstra", graph, "69", "71").plan())
        self.assertEqual(result.algorithm, "corridor_alt")
        self.assertIn("D", result.path)


def benchmark(n=120, repeats=5):
    """Compare identical queries, rotating algorithm order and using external timers."""
    print(f"{cpu_name()} | {platform.platform()} | Python {platform.python_version()}")
    print(f"seed 2027 | {n} queries per phase | {repeats} repeats | values in microseconds")
    for case in CASES:
        fab = _map_for(case)
        robot = ROBOTS["class_a"]
        cold = {name: [] for name in ALGORITHMS}
        graph_build = []
        for repeat in range(repeats):
            shifted = ALGORITHMS[repeat % 4:] + ALGORITHMS[:repeat % 4]
            for name in shifted:
                began = time.perf_counter_ns()
                graph = PlanningGraph(fab, robot)
                graph_build.append((time.perf_counter_ns() - began) / 1e3)
                began = time.perf_counter_ns()
                make_planner(name, graph, graph.node_ids[0], graph.node_ids[-1])
                cold[name].append((time.perf_counter_ns() - began) / 1e3)

        rng = random.Random(2027)
        graph = PlanningGraph(fab, robot)
        samples = []
        while len(samples) < n + 10:
            start, goal = rng.sample(graph.node_ids, 2)
            baseline = make_planner("dijkstra", graph, start, goal).plan()
            if len(baseline.path) < 2:
                continue
            path = baseline.path
            at = rng.randrange(len(path) - 1)
            blocked = rng.randrange(at, len(path) - 1)
            samples.append((start, goal, path[at], path[at - 1] if at else None, path[blocked:blocked + 2]))

        index = corridor_index(graph)
        rows = [{name: [] for name in ALGORITHMS} for _ in range(2)]
        hot = {name: [] for name in ALGORITHMS}
        expanded = [dict.fromkeys(ALGORITHMS, 0) for _ in range(2)]
        max_error = [dict.fromkeys(ALGORITHMS, 0.0) for _ in range(2)]
        infeasible = 0
        for q, (start, goal, position, incoming, edge) in enumerate(samples):
            planners = {}
            shift = q % 4
            for name in ALGORITHMS[shift:] + ALGORITHMS[:shift]:
                began = time.perf_counter_ns()
                planners[name] = make_planner(name, graph, start, goal)
                elapsed = (time.perf_counter_ns() - began) / 1e3
                if q >= 10:
                    hot[name].append(elapsed)
            durations = [{name: [] for name in ALGORITHMS} for _ in range(2)]
            gc.disable()
            try:
                for j in range(repeats):
                    initial, replan = {}, {}
                    shift = (q + j) % 4
                    for name in ALGORITHMS[shift:] + ALGORITHMS[:shift]:
                        planner = planners[name]
                        began = time.perf_counter_ns()
                        initial[name] = planner.plan()
                        durations[0][name].append((time.perf_counter_ns() - began) / 1e3)
                        changed = graph.block(*edge)
                        began = time.perf_counter_ns()
                        replan[name] = planner.replan([changed], position, incoming)
                        durations[1][name].append((time.perf_counter_ns() - began) / 1e3)
                        graph.unblock(*edge)
                        index_used = getattr(planner, "index", None)
                        if index_used is not None:
                            # Both Corridor-ALT paths start the next trial from
                            # the same warmed baseline, outside the timed solve.
                            index_used.sync(graph.time, [changed])
                        planner.start = graph.start_state(start)
                    for phase, results in enumerate((initial, replan)):
                        for name, result in results.items():
                            error = check_result(result, results["dijkstra"])
                            max_error[phase][name] = max(max_error[phase][name], error)
            finally:
                gc.enable()
            if q < 10:
                continue
            for phase, results in enumerate((initial, replan)):
                for name in ALGORITHMS:
                    rows[phase][name].append(statistics.median(durations[phase][name]))
                    expanded[phase][name] += results[name].expanded
            infeasible += not replan["dijkstra"].feasible

        print(f"{case}: {len(fab.nodes)} nodes, {len(fab.edges)} edges, {graph.n_states} states, "
              f"{index.turn_base} corridor moves, {index.n_hubs} hubs, {infeasible} blocked no-route; "
              f"auto={initial['auto'].algorithm}, graph build {statistics.median(graph_build):.1f}")
        print("cold factory", {name: round(statistics.median(values), 1) for name, values in cold.items()})
        print("hot factory p50/p95", {name: (round(statistics.median(v), 2), round(percentile(v, 95), 2))
                                      for name, v in hot.items()})
        for phase, label in enumerate(("initial", "blocked")):
            for name, values in rows[phase].items():
                print(f"{label:7} {name:12} p50 {statistics.median(values):9.2f} "
                      f"p95 {percentile(values, 95):9.2f} mean expanded {expanded[phase][name] / n:8.2f} "
                      f"max error {max_error[phase][name]:.3g}")
        print(flush=True)


if __name__ == "__main__":
    if sys.argv[1:] == ["--benchmark"]:
        benchmark()
    else:
        unittest.main()
