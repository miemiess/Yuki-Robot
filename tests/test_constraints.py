import math
import unittest
from dataclasses import replace

from helpers import CONFIGS, FAB, ROBOTS, small_map
from planner.algorithms import ALGORITHMS, make_planner
from planner.constraints import ConstraintValidator, distance_to_polygon, explain_shortest, swept_width
from planner.graph import PlanningGraph
from planner.map_loader import load_scenarios
from planner.models import EDGE_BLOCKED, INSUFFICIENT_AISLE_WIDTH, KEEP_OUT_ZONE, SWEPT_TURN_VIOLATION


def codes(violations):
    return [v.code for v in violations]


class AisleWidthTest(unittest.TestCase):
    def test_boundary_is_inclusive(self):
        robot = ROBOTS["class_b"]  # needs 0.8 + 2 * 0.2 = 1.2 m
        for width, expected in ((1.2, []), (1.199, [INSUFFICIENT_AISLE_WIDTH]), (1.35, [])):
            fab = small_map({"A": (0, 0), "B": (10, 0)}, [("A", "B", width)])
            self.assertEqual(codes(ConstraintValidator(fab, robot).check_edge(fab.edges[0])), expected)

    def test_narrow_shortcut_per_robot(self):
        shortcut = FAB.edge_between("M2", "M3")
        accepted = {r.id for r in ROBOTS.values() if not ConstraintValidator(FAB, r).check_edge(shortcut)}
        self.assertEqual(accepted, {"class_a", "class_b", "yuki_1x1"})

    def test_violation_carries_numbers(self):
        violation = ConstraintValidator(FAB, ROBOTS["class_c"]).check_edge(FAB.edge_between("M2", "M3"))[0]
        self.assertAlmostEqual(violation.required_m, 1.8)
        self.assertAlmostEqual(violation.available_m, 1.35)


class KeepOutTest(unittest.TestCase):
    def test_flagged_edge_and_polygon_edge(self):
        for robot in ROBOTS.values():
            validator = ConstraintValidator(FAB, robot)
            self.assertIn(KEEP_OUT_ZONE, codes(validator.check_edge(FAB.edge_between("M4", "N4"))))
            self.assertIn(KEEP_OUT_ZONE, codes(validator.check_edge(FAB.edge_between("N3", "M4"))))

    def test_swath_depends_on_robot_width(self):
        # The zone starts 1.0 m from the centre line: Class B sweeps 0.6 m, the duo 1.15 m.
        zone = [[4, 1.0], [6, 1.0], [6, 3], [4, 3]]
        fab = small_map({"A": (0, 0), "B": (10, 0)}, [("A", "B", 5)], [zone])
        self.assertEqual(ConstraintValidator(fab, ROBOTS["class_b"]).check_edge(fab.edges[0]), [])
        self.assertEqual(codes(ConstraintValidator(fab, ROBOTS["yuki_1x2"]).check_edge(fab.edges[0])), [KEEP_OUT_ZONE])

    def test_turning_into_a_zone(self):
        # Both straights are clear, but the corner sweep (radius 0.92 m) reaches the zone.
        zone = [[10.62, -0.62], [12, -0.62], [12, -2], [10.62, -2]]
        fab = small_map({"A": (0, 0), "B": (10, 0), "C": (10, 10)}, [("A", "B", 5), ("B", "C", 5)], [zone])
        validator = ConstraintValidator(fab, ROBOTS["class_b"])
        self.assertEqual([validator.check_edge(e) for e in fab.edges], [[], []])
        self.assertEqual(codes(validator.check_turn("A", "B", "C")), [KEEP_OUT_ZONE])

    def test_polygon_distance(self):
        square = ((0, 0), (2, 0), (2, 2), (0, 2))
        self.assertEqual(distance_to_polygon((-1, 1), (3, 1), square), 0)
        self.assertEqual(distance_to_polygon((1, 1), (1, 1), square), 0)
        self.assertAlmostEqual(distance_to_polygon((-1, 3), (3, 3), square), 1)
        self.assertAlmostEqual(distance_to_polygon((3, 3), (4, 4), square), math.sqrt(2))


class SweptTurnTest(unittest.TestCase):
    def corner(self, width):
        nodes = {"A": (0, 0), "B": (10, 0), "C": (10, 10), "D": (20, 0)}
        return small_map(nodes, [("A", "B", width), ("B", "C", 9), ("B", "D", 9)])

    def test_right_angle_uses_the_diagonal(self):
        robot = replace(ROBOTS["class_c"], turn_diameter_m=0)
        self.assertAlmostEqual(swept_width(robot, math.pi / 2), math.hypot(1.8, 2.2))
        self.assertAlmostEqual(swept_width(robot, 0), 1.8)
        samples = [swept_width(robot, math.radians(d)) for d in range(181)]
        self.assertEqual(samples, sorted(samples))

    def test_larger_declared_diameter_governs(self):
        robot = replace(ROBOTS["class_c"], turn_diameter_m=3.5)
        self.assertEqual(swept_width(robot, math.pi / 2), 3.5)

    def test_aisle_fits_straight_but_not_the_corner(self):
        robot = ROBOTS["class_c"]
        tight, wide = self.corner(2.4), self.corner(2.9)
        validator = ConstraintValidator(tight, robot)
        self.assertEqual(validator.check_edge(tight.edges[0]), [])
        self.assertEqual(validator.check_turn("A", "B", "D"), [])
        self.assertEqual(codes(validator.check_turn("A", "B", "C")), [SWEPT_TURN_VIOLATION])
        self.assertEqual(codes(validator.check_turn("C", "B", "A")), [SWEPT_TURN_VIOLATION])
        self.assertEqual(codes(validator.check_turn("A", "B", "A")), [SWEPT_TURN_VIOLATION])
        self.assertEqual(ConstraintValidator(wide, robot).check_turn("A", "B", "C"), [])

    def test_planner_may_reach_the_same_node_by_a_legal_heading(self):
        # Class C cannot turn from the trunk into G3's aisle, but can drive in straight from the north.
        graph = PlanningGraph(FAB, ROBOTS["class_c"])
        for name in ALGORITHMS:
            path = make_planner(name, graph, "S1", "G3").plan().path
            self.assertEqual(path[-3:], ("N3", "M3", "G3"))
            self.assertEqual(graph.validator.check_path(path), [])


class ShortestPathReportTest(unittest.TestCase):
    def test_official_scenario_file(self):
        fab, robots, cases = load_scenarios(CONFIGS / "scenarios" / "rejected_shortest.json")
        for case in cases:
            expected = case["expected"]
            with self.subTest(case["id"]):
                report = explain_shortest(fab, robots[case["robot"]], case["start"], case["goal"])
                self.assertEqual(report.rejected, expected["rejected"])
                self.assertEqual(sorted(codes(report.violations)), sorted(expected["reasons"]))
                self.assertEqual([v.location for v in report.violations], expected.get("locations", []))
                for name in ALGORITHMS:
                    graph = PlanningGraph(fab, robots[case["robot"]])
                    result = make_planner(name, graph, case["start"], case["goal"]).plan()
                    self.assertEqual(result.feasible, expected["feasible"])
                    self.assertEqual(graph.validator.check_path(result.path), [])
                    if report.rejected:
                        self.assertGreater(result.distance_m, report.distance_m)
                    if "path" in expected:
                        self.assertEqual(list(result.path), expected["path"])

    def test_a_feasible_tie_is_not_reported_as_rejected(self):
        nodes = {"A": (0, 0), "B": (10, 0), "C": (0, 10), "D": (10, 10)}
        fab = small_map(nodes, [("A", "B", 1.0), ("B", "D", 4), ("A", "C", 4), ("C", "D", 4)])
        report = explain_shortest(fab, ROBOTS["class_b"], "A", "D")
        self.assertEqual((report.path, report.rejected), (("A", "C", "D"), False))

    def test_blocked_edge_is_named(self):
        report = explain_shortest(FAB, ROBOTS["class_b"], "A2", "G1", blocked={FAB.edge_index("A2", "A3")})
        self.assertEqual(codes(report.violations), [EDGE_BLOCKED])


if __name__ == "__main__":
    unittest.main()
