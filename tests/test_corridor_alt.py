"""Corridor-Contracted ALT A*: always the same travel time as Dijkstra, with far less search."""

import itertools
import math
import random
import sys
import unittest
from pathlib import Path

# Also works as `python -m unittest tests/test_corridor_alt.py`, which only adds the root.
sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parent.parent)]

from benchmarks.benchmark_speed_ace import PLANNERS, corridor_fab, run_map
from helpers import FAB, ROBOTS, oracle_time, random_map, small_map
from planner.algorithms import ALGORITHMS, make_planner
from planner.algorithms.corridor_alt import CorridorAltPlanner, CorridorIndex, corridor_index
from planner.decision import decide
from planner.graph import PlanningGraph
from planner.models import Blockage

CLASSES = ("class_a", "class_b", "class_c")


def line(*names, y=0.0, x=0.0, step=4.0):
    return {name: (x + i * step, y) for i, name in enumerate(names)}


def chain(names, width, **extra):
    return [(a, b, width, extra) for a, b in zip(names, names[1:])]


def loop_map(top_width=3.4, bottom_width=3.4):
    """J and K joined by a short corridor (a1..a4) and a longer one (b1..b6), plus stubs."""
    nodes = {
        "W": (-4, 0), **line("J", "a1", "a2", "a3", "a4", "K"), "E": (24, 0),
        "b1": (0, 4), "b2": (4, 4), "b3": (8, 4), "b4": (12, 4), "b5": (16, 4), "b6": (20, 4),
    }
    top = ["J", "a1", "a2", "a3", "a4", "K"]
    # b1 and b6 are corners. They only join the corridor for robots that may turn there.
    bottom = ["J", "b1", "b2", "b3", "b4", "b5", "b6", "K"]
    return small_map(nodes, [
        ("W", "J", 3.4), ("K", "E", 3.4), *chain(top, top_width), *chain(bottom, bottom_width),
    ])


def split_aisles(rng, fab):
    """Turn a random map into one with corridors, bent nodes, mixed widths and dead ends."""
    nodes = {k: (n.x, n.y) for k, n in fab.nodes.items()}
    edges = []
    for i, edge in enumerate(fab.edges):
        inner = rng.choice([0, 0, 1, 3, 5])
        names = [edge.u, *(f"e{i}_{j}" for j in range(inner)), edge.v]
        (ax, ay), (bx, by) = nodes[edge.u], nodes[edge.v]
        for j, name in enumerate(names[1:-1], 1):
            t, bend = j / (inner + 1), rng.choice([0, 0, 0, 1])
            nodes[name] = (
                ax + (bx - ax) * t + rng.uniform(-bend, bend), ay + (by - ay) * t + rng.uniform(-bend, bend)
            )
        width = rng.choice([1.35, 1.8, 2.4, 3.4, 3.4, 3.4])
        for u, v in zip(names, names[1:]):
            here = width if rng.random() < 0.95 else rng.choice([1.35, 2.4, 3.4])
            edges.append((u, v, here, {"speed_limit_mps": rng.choice([0.5, 0.8, 1.2, 1.5])}))
        if inner and rng.random() < 0.3:
            x, y = nodes[names[1]]
            nodes[f"bay{i}"] = x + rng.uniform(1, 4), y + rng.uniform(1, 4)
            edges.append((names[1], f"bay{i}", rng.choice([1.35, 2.4, 3.4])))
    x, y = rng.uniform(0, 30), rng.uniform(0, 30)
    zones = [[[x, y], [x + 3, y], [x + 3, y + 2], [x, y + 2]]] if rng.random() < 0.5 else []
    return small_map(nodes, edges, zones)


class CorridorTestCase(unittest.TestCase):
    def assert_same(self, graph, start, goal, arrived_from=None, planner=None, changed=()):
        """Equal to Dijkstra within 1e-9 s, legal, and really from start to goal."""
        where = graph.map.name, graph.robot.id, start, goal, arrived_from
        truth = PLANNERS["dijkstra"](graph, start, goal, arrived_from).plan()
        if planner is None:
            result = CorridorAltPlanner(graph, start, goal, arrived_from).plan()
        else:
            result = planner.replan(changed, start, arrived_from)
        self.assertEqual(result.feasible, truth.feasible, where)
        if not truth.feasible:
            self.assertEqual((result.path, result.travel_time_s), ((), math.inf), where)
            return result
        self.assertLess(abs(result.travel_time_s - truth.travel_time_s), 1e-9, where)
        self.assertEqual((result.path[0], result.path[-1]), (start, goal), where)
        self.assertEqual(graph.validator.check_path(result.path, arrived_from, graph.blocked_edges()), [], where)
        return result


class OptimalityTest(CorridorTestCase):
    def test_every_query_on_the_sample_map(self):
        """All robots and all ordered pairs, also against the oracle that shares no planner code."""
        for robot in ROBOTS.values():
            graph = PlanningGraph(FAB, robot)
            for start, goal in itertools.permutations(FAB.nodes, 2):
                result = self.assert_same(graph, start, goal)
                expected = oracle_time(FAB, robot, start, goal)
                if math.isfinite(expected):
                    self.assertLess(abs(result.travel_time_s - expected), 1e-9)
                else:
                    self.assertFalse(result.feasible)

    def test_every_arrival_direction_on_the_sample_map(self):
        for robot_id in CLASSES:
            graph = PlanningGraph(FAB, ROBOTS[robot_id])
            for state in range(len(graph.node_ids), graph.n_states):
                came, at = graph.node_ids[graph.state_from[state]], graph.node_ids[graph.state_node[state]]
                for goal in FAB.nodes:
                    self.assert_same(graph, at, goal, came)

    def test_random_maps_with_live_changes(self):
        """Corridors, tight turns, dead ends, zones, blocks, reopenings, slower and faster limits."""
        rng = random.Random(7)
        feasible = 0
        for _ in range(120):
            fab = split_aisles(rng, random_map(rng, rng.choice([2, 3, 4]))) if rng.random() < 0.9 else FAB
            graph = PlanningGraph(fab, rng.choice(list(ROBOTS.values())))
            tables = [list(column) for column in corridor_index(graph).columns]
            planner = None
            for step in range(40):
                changed = []
                if step % 4 == 0:
                    changed += [graph.unblock(*graph.map.edges[i].id.split("-")) for i in graph.blocked_edges()]
                for edge in rng.sample(fab.edges, min(len(fab.edges), rng.randint(0, 3))):
                    kind = rng.choice(["block", "block", "unblock", "limit"])
                    if kind == "limit":
                        changed.append(graph.set_speed_limit(edge.u, edge.v, rng.choice([0.2, 0.6, 3.0])))
                    else:
                        changed.append(getattr(graph, kind)(edge.u, edge.v))
                start = rng.choice(list(fab.nodes))
                into = [s for s in range(len(graph.node_ids), graph.n_states)
                        if graph.state_node[s] == graph.node_index[start]]
                came = graph.node_ids[graph.state_from[rng.choice(into)]] if into and rng.random() < 0.6 else None
                if step % 8 == 0:
                    goal = rng.choice(list(fab.nodes))
                    planner = CorridorAltPlanner(graph, start, goal, came)
                feasible += self.assert_same(graph, start, goal, came, planner, changed).feasible
            self.assertEqual(tables, corridor_index(graph).columns)
        self.assertGreater(feasible, 1000)

    def test_large_fab_all_classes(self):
        fab = corridor_fab(6, 7, 11, "fab_test")
        rng = random.Random(3)
        for robot_id in CLASSES:
            graph = PlanningGraph(fab, ROBOTS[robot_id])
            for _ in range(40):
                start, goal = rng.sample(list(fab.nodes), 2)
                first = self.assert_same(graph, start, goal)
                if len(first.path) < 3:
                    continue
                at = rng.randrange(1, len(first.path) - 1)
                ahead = rng.randrange(at, len(first.path) - 1)
                planner = CorridorAltPlanner(graph, start, goal)
                planner.plan()
                edge = graph.block(first.path[ahead], first.path[ahead + 1])
                self.assert_same(graph, first.path[at], goal, first.path[at - 1], planner, [edge])
                graph.unblock(first.path[ahead], first.path[ahead + 1])


class RegistrationTest(CorridorTestCase):
    def test_make_planner_and_the_three_way_comparison(self):
        graph = PlanningGraph(FAB, ROBOTS["class_b"])
        planner = make_planner("corridor_alt", graph, "S1", "G4")
        self.assertIsInstance(planner, CorridorAltPlanner)
        self.assertEqual(planner.plan().algorithm, "corridor_alt")
        # /api/compare, the web page and run_all stay a comparison of these three.
        self.assertEqual(list(ALGORITHMS), ["dijkstra", "astar", "dstar_lite"])

    def test_decisions_agree_with_dijkstra(self):
        for robot_id in CLASSES:
            graph = PlanningGraph(FAB, ROBOTS[robot_id])
            before = list(graph.time)
            for start, goal in itertools.permutations(FAB.nodes, 2):
                path = PLANNERS["dijkstra"](graph, start, goal).plan().path
                if not path:
                    continue
                for clearing in (None, 8, 45):
                    blockage = [Blockage(path[0], path[1], clearing)]
                    ours, truth = (decide(graph, start, goal, blockage, None, a) for a in ("corridor_alt", "dijkstra"))
                    # Equally fast routes may differ, and then only one of them is blocked.
                    if ours.original.path == truth.original.path:
                        self.assertEqual((ours.action, ours.hold_node), (truth.action, truth.hold_node))
                    self.assertEqual(math.isfinite(ours.eta_s), math.isfinite(truth.eta_s))
                    if math.isfinite(truth.eta_s):
                        self.assertAlmostEqual(ours.eta_s, truth.eta_s, places=9)
            self.assertEqual(graph.time, before)


class CorridorTest(CorridorTestCase):
    def setUp(self):
        self.graph = PlanningGraph(loop_map(), ROBOTS["class_b"])
        self.index = corridor_index(self.graph)

    def test_contraction(self):
        junctions = {self.graph.node_ids[v] for v, is_junction in enumerate(self.index.junction) if is_junction}
        self.assertEqual(junctions, {"J", "K"})
        self.assertEqual(sorted(self.index.length[::2]), [1, 1, 5, 7])

    def test_start_and_goal_in_the_same_corridor(self):
        self.assertEqual(self.assert_same(self.graph, "a1", "a4").path, ("a1", "a2", "a3", "a4"))
        self.assertEqual(self.assert_same(self.graph, "a4", "a1").path, ("a4", "a3", "a2", "a1"))
        # Already heading away from the goal: turn back on the spot, class B has the room.
        self.assertEqual(self.assert_same(self.graph, "a2", "a1", "a1").path, ("a2", "a1"))

    def test_heading_away_without_room_to_turn(self):
        """A 1.35 m corridor lets class B through but not around, so it has to loop back."""
        graph = PlanningGraph(loop_map(top_width=1.35), ROBOTS["class_b"])
        self.assertEqual(self.assert_same(graph, "a2", "a1").path, ("a2", "a1"))
        result = self.assert_same(graph, "a2", "a1", "a1")
        self.assertEqual(result.path[:4], ("a2", "a3", "a4", "K"))

    def test_corridor_interior_and_junctions(self):
        for start, goal in itertools.permutations(self.graph.node_ids, 2):
            self.assert_same(self.graph, start, goal)
        self.assertEqual(self.assert_same(self.graph, "a2", "J").path, ("a2", "a1", "J"))
        self.assertEqual(self.assert_same(self.graph, "J", "a2").path, ("J", "a1", "a2"))

    def test_block_one_aisle_inside_a_corridor(self):
        planner = CorridorAltPlanner(self.graph, "W", "E")
        self.assertIn("a2", planner.plan().path)
        before, tables = self.index.refreshed_corridors, [list(c) for c in self.index.columns]
        edge = self.graph.block("a2", "a3")
        self.assertIn("b3", self.assert_same(self.graph, "W", "E", planner=planner, changed=[edge]).path)
        # Only the blocked corridor was summed again and the landmark tables did not change.
        self.assertEqual(self.index.refreshed_corridors, before + 1)
        self.assertIs(corridor_index(self.graph), self.index)
        self.assertEqual(self.index.columns, tables)
        # The open parts on both sides of the blockage stay usable.
        self.assertEqual(self.assert_same(self.graph, "J", "a2").path, ("J", "a1", "a2"))
        self.assertEqual(self.assert_same(self.graph, "a3", "K").path, ("a3", "a4", "K"))
        self.assertIn("b3", self.assert_same(self.graph, "a2", "a3").path)
        for start, goal in itertools.permutations(self.graph.node_ids, 2):
            self.assert_same(self.graph, start, goal)

    def test_block_a_whole_corridor_then_everything(self):
        names = ["J", "a1", "a2", "a3", "a4", "K"]
        planner = CorridorAltPlanner(self.graph, "W", "E")
        first = planner.plan()
        cut = [self.graph.block(a, b) for a, b in zip(names, names[1:])]
        self.assertIn("b3", self.assert_same(self.graph, "W", "E", planner=planner, changed=cut).path)
        cut.append(self.graph.block("b3", "b4"))
        self.assertFalse(self.assert_same(self.graph, "W", "E", planner=planner, changed=cut[-1:]).feasible)
        self.assertFalse(self.assert_same(self.graph, "W", "a2").feasible)
        reopened = [self.graph.unblock(a, b) for a, b in zip(names, names[1:])]
        self.assertEqual(planner.replan(reopened).path, first.path)

    def test_changes_are_noticed_without_being_reported(self):
        planner = CorridorAltPlanner(self.graph, "W", "E")
        planner.plan()
        self.graph.block("a2", "a3")
        self.assertIn("b3", planner.replan([]).path)
        self.assertIn("b3", CorridorAltPlanner(self.graph, "W", "E").plan().path)
        self.graph.unblock("a2", "a3")
        self.assertIn("a2", planner.plan().path)

    def test_limit_above_the_mapped_one(self):
        """A faster aisle makes the static tables too high; the bounds must be scaled down."""
        fab = loop_map()
        slow = small_map(
            {k: (n.x, n.y) for k, n in fab.nodes.items()},
            [(e.u, e.v, e.aisle_width_m, {"speed_limit_mps": 0.2 if e.u[0] == "b" else 1.0}) for e in fab.edges],
        )
        graph = PlanningGraph(slow, ROBOTS["class_b"])
        for limit in (1.2, 0.05):
            for edge in slow.edges:
                if edge.u[0] == "b":
                    graph.set_speed_limit(edge.u, edge.v, limit)
            for start, goal in itertools.permutations(graph.node_ids, 2):
                self.assert_same(graph, start, goal)

    def test_edge_blocked_in_the_map_file(self):
        fab = small_map(line("A", "B", "C", "D"), [("A", "B", 3), ("B", "C", 3, {"status": "blocked"}), ("C", "D", 3)])
        graph = PlanningGraph(fab, ROBOTS["class_b"])
        self.assertFalse(self.assert_same(graph, "A", "D").feasible)
        graph.unblock("B", "C")
        self.assertEqual(self.assert_same(graph, "A", "D").path, ("A", "B", "C", "D"))

    def test_ring_without_a_junction(self):
        ring = {f"R{i}": (10 * math.cos(i * math.pi / 6), 10 * math.sin(i * math.pi / 6)) for i in range(12)}
        fab = small_map(ring, chain([*ring, "R0"], 3.4))
        graph = PlanningGraph(fab, ROBOTS["class_b"])
        for start, goal in itertools.permutations(ring, 2):
            self.assert_same(graph, start, goal)
        graph.block("R3", "R4")
        for start, goal in itertools.permutations(ring, 2):
            self.assert_same(graph, start, goal)

    def test_start_equals_goal_and_unknown_nodes(self):
        result = self.assert_same(self.graph, "a2", "a2")
        self.assertEqual((result.path, result.travel_time_s), (("a2",), 0))
        for start, goal in (("nope", "J"), ("J", "nope")):
            with self.assertRaisesRegex(ValueError, "unknown node"):
                CorridorAltPlanner(self.graph, start, goal)


class SweptTurnTest(CorridorTestCase):
    def test_illegal_bend_is_not_contracted(self):
        """B joins two aisles at a right angle: a corridor for class A, a dead stop for class C."""
        nodes = {"A": (0, 0), "B": (4, 0), "C": (4, 4), "D": (4, 8)}
        fab = small_map(nodes, chain(["A", "B", "C", "D"], 2.4))
        for robot_id, legal in (("class_a", True), ("class_c", False)):
            graph = PlanningGraph(fab, ROBOTS[robot_id])
            self.assertEqual(corridor_index(graph).junction[graph.node_index["B"]], not legal)
            self.assertEqual(self.assert_same(graph, "A", "D").feasible, legal)

    def test_turning_back_in_a_corridor_opens_a_tight_turn(self):
        """From the narrow aisle A-J class B cannot turn to N, but it can after reversing in J-T."""
        nodes = {"A0": (-8, 0), "A": (-4, 0), "J": (0, 0), "T": (4, 0), "T2": (8, 0), "N": (0, 4), "N2": (0, 8)}
        fab = small_map(nodes, [
            ("A0", "A", 1.35), ("A", "J", 1.35), ("J", "T", 3.4), ("T", "T2", 3.4), ("J", "N", 3.4), ("N", "N2", 3.4),
        ])
        graph = PlanningGraph(fab, ROBOTS["class_b"])
        self.assertEqual(self.assert_same(graph, "A0", "N2").path, ("A0", "A", "J", "T", "J", "N", "N2"))
        graph.block("J", "T")
        self.assertFalse(self.assert_same(graph, "A0", "N2").feasible)


class LandmarkTest(CorridorTestCase):
    def test_bounds_stay_admissible_after_blockages(self):
        """Every landmark bound, not just the ones a query picks, before and after blocking."""
        fab = corridor_fab(4, 4, 5, "fab_bounds")
        rng = random.Random(9)
        for robot_id in CLASSES:
            graph = PlanningGraph(fab, ROBOTS[robot_id])
            index = corridor_index(graph)
            self.assertGreaterEqual(len(index.landmarks), 4)
            corners = [v for v, exits in index.goal_exits.items() if exits]
            for blocked in (0, 6):
                for edge in rng.sample(fab.edges, blocked):
                    graph.block(edge.u, edge.v)
                for start, goal in itertools.permutations(corners, 2):
                    names = graph.node_ids[start], graph.node_ids[goal]
                    truth = PLANNERS["dijkstra"](graph, *names).plan().travel_time_s
                    row = index.rows[index.hub_of[start]]
                    bound = max(p - t for p, t in zip(row, index.goal_row[goal]) if abs(t) < 1e17)
                    self.assertLessEqual(bound, truth + 1e-9)

    def test_landmark_count_is_adjustable(self):
        graph = PlanningGraph(FAB, ROBOTS["class_a"])
        self.assertEqual(len(CorridorIndex(graph, landmarks=2).landmarks), 2)
        self.assertEqual(CorridorIndex(graph, landmarks=0).columns, [])


class SpeedTest(CorridorTestCase):
    def test_large_fab_needs_far_less_search_and_time(self):
        """Search effort is exact. The time margin is wide because CI machines are noisy."""
        rows = run_map(corridor_fab(8, 10, 2027, "fab_1200"), queries=30, repeats=3, seed=1)["rows"]
        for phase in ("initial", "replan"):
            ours = rows[phase]["corridor_alt"]
            for name in ("dijkstra", "astar", "dstar_lite"):
                self.assertLess(ours["expanded"] * 5, rows[phase][name]["expanded"], (phase, name))
            self.assertLess(ours["p50"], rows[phase]["dijkstra"]["p50"], phase)


if __name__ == "__main__":
    unittest.main()
