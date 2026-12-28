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
from copy import copy
from dataclasses import replace
from unittest.mock import patch

from benchmarks.benchmark_speed_ace import CONFIGS, MAPS, corridor_fab, percentile
from benchmarks.run_all import cpu_name
from planner.algorithms import make_planner
from planner.algorithms.adaptive import _search
from planner.algorithms.astar import AStarPlanner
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
                    start, goal = graph.node_ids[0], graph.node_ids[-1]
                    planner = make_planner("auto", graph, start, goal)
                    self.assertIs(type(planner), AStarPlanner)
                    self.assertIs(type(planner).plan, AStarPlanner.plan)
                    self.assertIs(type(planner).replan, AStarPlanner.replan)
                    with patch("planner.algorithms.adaptive._choose_backend", side_effect=AssertionError):
                        self.assertIs(type(make_planner("auto", graph, start, goal)), AStarPlanner)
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
        snapshot = copy(graph)
        snapshot.time = graph.time.copy()
        snapshot.block(*edge)
        independent = make_planner("auto", snapshot, route.start, route.goal)
        self.assertIsNot(independent.index, then.index)
        check_result(independent.plan(), make_planner("dijkstra", snapshot, route.start, route.goal).plan())
        check_result(then.plan(), route)
        for speed in (0.3, 1.5, None, 1.2):
            if speed is None:
                graph.block(*edge)
            else:
                graph.set_speed_limit(*edge, speed)
            check_result(then.replan([]), make_planner("dijkstra", graph, route.start, route.goal).plan())
            check_result(make_planner("auto", wider, route.start, route.goal).plan(),
                         make_planner("dijkstra", wider, route.start, route.goal).plan())
        graph.unblock(*edge)
        check_result(then.replan([]), route)
        self.assertNotEqual(snapshot.time, graph.time)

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
        auto = make_planner("auto", graph, "69", "71")
        dijkstra = make_planner("dijkstra", graph, "69", "71")
        with patch("planner.algorithms.adaptive._search", wraps=_search) as strict:
            result = auto.plan()
            check_result(result, dijkstra.plan())
            self.assertEqual(strict.call_count, 1)
        self.assertEqual(result.algorithm, "corridor_alt")
        self.assertIn("D", result.path)
        changed = graph.block("D", "E")
        blocked = auto.replan([changed])
        self.assertEqual(blocked.path, ("69", "70", "71"))
        check_result(blocked, dijkstra.plan())
        graph.unblock("D", "E")
        check_result(auto.replan([]), result)


def benchmark(n=120, repeats=8):
    """Time the public factory and solve together, with paired query deltas."""
    print(f"{cpu_name()} | {platform.platform()} | Python {platform.python_version()}")
    print(f"seed 2027 | {n} queries, 10 warmups | {repeats} paired repeats | microseconds")
    for case in CASES:
        fab = _map_for(case)
        robot = ROBOTS["class_a"]
        rng = random.Random(2027)
        graph = PlanningGraph(fab, robot)
        samples = []
        disconnected = 0
        while len(samples) < n + 10:
            start, goal = rng.sample(graph.node_ids, 2)
            baseline = make_planner("dijkstra", graph, start, goal).plan()
            if len(baseline.path) < 2:
                # Keep the seeded Sprint 4 workload unchanged: a trip must
                # have an aisle ahead to block. Blocked no-route cases count.
                disconnected += 1
                continue
            path = baseline.path
            at = rng.randrange(len(path) - 1)
            blocked = rng.randrange(at, len(path) - 1)
            samples.append((start, goal, path[at], path[at - 1] if at else None, path[blocked:blocked + 2]))

        cold = {name: [] for name in ALGORITHMS}
        graph_build = []
        for repeat, (start, goal, *_rest) in enumerate(samples[:5]):
            shifted = ALGORITHMS[repeat % 4:] + ALGORITHMS[:repeat % 4]
            for name in shifted:
                began = time.perf_counter_ns()
                fresh = PlanningGraph(fab, robot)
                graph_build.append((time.perf_counter_ns() - began) / 1e3)
                began = time.perf_counter_ns()
                make_planner(name, fresh, start, goal).plan()
                cold[name].append((time.perf_counter_ns() - began) / 1e3)

        index = corridor_index(graph)
        phases = ("initial", "blocked transaction", "replan only")
        rows = [{name: [] for name in ALGORITHMS} for _ in phases]
        paired = [{name: [] for name in ALGORITHMS if name != "auto"} for _ in phases]
        expanded = [dict.fromkeys(ALGORITHMS, 0) for _ in range(2)]
        max_error = [dict.fromkeys(ALGORITHMS, 0.0) for _ in range(2)]
        infeasible = 0
        for q, (start, goal, position, incoming, edge) in enumerate(samples):
            durations = [{name: [] for name in ALGORITHMS} for _ in phases]
            gc.disable()
            try:
                for j in range(repeats):
                    initial, replan = {}, {}
                    shift = (q + j // 2) % 4
                    order = ALGORITHMS[shift:] + ALGORITHMS[:shift]
                    if j % 2:
                        order = order[::-1]
                    for name in order:
                        began = time.perf_counter_ns()
                        planner = make_planner(name, graph, start, goal)
                        result = planner.plan()
                        first_ns = time.perf_counter_ns() - began
                        initial[name] = result
                        changed = graph.block(*edge)
                        began = time.perf_counter_ns()
                        result = planner.replan([changed], position, incoming)
                        replan_ns = time.perf_counter_ns() - began
                        replan[name] = result
                        durations[0][name].append(first_ns / 1e3)
                        durations[1][name].append((first_ns + replan_ns) / 1e3)
                        durations[2][name].append(replan_ns / 1e3)
                        graph.unblock(*edge)
                        index_used = getattr(planner, "index", None)
                        if index_used is not None:
                            # Both Corridor-ALT paths start the next trial from
                            # the same warmed baseline, outside the timed solve.
                            index_used.sync(graph.time, [changed])
                    for phase, results in enumerate((initial, replan)):
                        for name, result in results.items():
                            error = check_result(result, results["dijkstra"])
                            max_error[phase][name] = max(max_error[phase][name], error)
            finally:
                gc.enable()
            if q < 10:
                continue
            for phase, values in enumerate(durations):
                for name in ALGORITHMS:
                    rows[phase][name].append(statistics.median(values[name]))
                    if name != "auto":
                        paired[phase][name].append(statistics.median(a - b for a, b in zip(values["auto"], values[name])))
            for phase, results in enumerate((initial, replan)):
                for name in ALGORITHMS:
                    expanded[phase][name] += results[name].expanded
            infeasible += not replan["dijkstra"].feasible

        print(f"{case}: {len(fab.nodes)} nodes, {len(fab.edges)} edges, {graph.n_states} states, "
              f"{index.turn_base} corridor moves, {index.n_hubs} hubs, {infeasible} blocked no-route, "
              f"{disconnected} disconnected draws before timing; "
              f"auto={initial['auto'].algorithm}, graph build {statistics.median(graph_build):.1f}")
        print("cold factory + first plan p50/p95", {
            name: (round(statistics.median(v), 2), round(percentile(v, 95), 2)) for name, v in cold.items()
        })
        for phase, label in enumerate(phases):
            print(label)
            for name, values in rows[phase].items():
                print(f"  {name:12} p50 {statistics.median(values):9.2f} p95 {percentile(values, 95):9.2f}")
            print("  paired auto minus baseline p05/p50/p95", {
                name: tuple(round(x, 2) for x in (percentile(v, 5), statistics.median(v), percentile(v, 95)))
                for name, v in paired[phase].items()
            })
        print("mean expanded initial/replan", {name: tuple(round(e[name] / n, 2) for e in expanded)
                                               for name in ALGORITHMS})
        print("maximum ETA error initial/replan", {name: tuple(e[name] for e in max_error) for name in ALGORITHMS})
        print(flush=True)


if __name__ == "__main__":
    if sys.argv[1:] == ["--benchmark"]:
        benchmark()
    else:
        unittest.main()
