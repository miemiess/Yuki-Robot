"""Swept envelopes checked by boundary sampling, and tip-over limits by hand values.

Every mass, centre-of-mass height and support size here is a placeholder awaiting
measurement on hardware. The class sizes in configs are placeholders as well.
"""

import math
import unittest
from dataclasses import replace

from helpers import ROBOTS
from planner.balance_planner import G
from planner.constraints import swept_width
from planner.formation import LAYOUTS
from planner.geometry_envelope import (
    CAUTION, SAFE, SAFETY_FACTOR, UNSTABLE, PointMass, Support, assess, best_corner_radius_m, combine,
    compare_corner, corner_speed_limit_mps, corner_width_m, formation_robot, swept_arc, tipping_limits,
)
from planner.hardware_dynamics import DRY_EPOXY, aisle_feasible, corner_limits
from planner.models import Robot

CLASSES = ("class_a", "class_b", "class_c")
TEAMS = ("1x1", "1x2", "2x2")

# Placeholders, to be calibrated. Mass, height and track repeat the synthetic
# defaults of hardware_dynamics.corner_limits; the wheelbase is assumed equal to the track.
CHASSIS = PointMass(13.0, 0.0, 0.0, 0.24)
PAYLOAD = PointMass(0.5, 0.0, 0.0, 0.60)
SUPPORT = Support(0.25, 0.25)


def body(width, length, clearance=0.0):
    return Robot("test", "Test body", width, length, clearance, 1.0)


def outline(width, front, rear, per_side=100):
    """Points on a rectangle (forward, left), corners and side middles included."""
    points = []
    for i in range(per_side + 1):
        t = i / per_side
        points += [(front - t * (front + rear), side * width / 2) for side in (-1, 1)]
        points += [(end, (t - 0.5) * width) for end in (front, -rear)]
    return points


def sampled_arc(width, front, rear, radius):
    """Extreme distances from the turning centre, which sits `radius` to the left."""
    distances = [math.hypot(x, y - radius) for x, y in outline(width, front, rear)]
    covered = radius <= width / 2
    return 0.0 if covered else min(distances), max(distances)


def sampled_corner_width(width, length, radius, steps=90):
    """Drive the outline through an L corner and measure the room it needs.

    The inner obstacle is x < 0, y < 0. The robot arrives along +y, turns left
    about (t, t) and leaves along -x. Find the smallest t for which no point enters
    the obstacle, then read how far the outline reaches towards the outer walls.
    """
    points = outline(width, length / 2, length / 2)
    placed = []
    for i in range(steps + 1):
        phi = math.pi / 2 * i / steps
        c, s = math.cos(phi), math.sin(phi)
        # Heading (-s, c), left (-c, -s); the reference is at radius * (c, s).
        placed += [(radius * c - x * s - y * c, radius * s + x * c - y * s) for x, y in points]
    # The straight aisles before and after the arc.
    approach = [(x, y - 10) for x, y in placed[:len(points)]]
    leave = [(x - 10, y) for x, y in placed[-len(points):]]
    everything = placed + approach + leave
    t = max(-max(x, y) for x, y in everything)
    return t + max(max(x, y) for x, y in everything)


class SweptArcTests(unittest.TestCase):
    def test_hand_values(self):
        # W = 2, L = 6: outer corner at (4, 3) from the centre.
        arc = swept_arc(body(2, 6), 3)
        self.assertAlmostEqual(arc.inner_radius_m, 2)
        self.assertAlmostEqual(arc.outer_radius_m, 5)
        self.assertAlmostEqual(arc.width_m, 3)

    def test_clearance_is_added_once_to_every_side(self):
        self.assertEqual(swept_arc(body(1.5, 5.5, 0.25), 3), swept_arc(body(2, 6), 3))
        self.assertAlmostEqual(corner_width_m(body(1.5, 5.5, 0.25), 3), corner_width_m(body(2, 6), 3))

    def test_matches_sampled_outline(self):
        for width, length, offset, radius in (
            (0.9, 1.1, 0, 0.2), (0.9, 1.1, 0, 0.45), (0.9, 1.1, 0, 2), (1, 4, 0.5, 1.5), (1, 4, -0.5, 1.5),
            (2, 1, 0.3, 0.7),
        ):
            with self.subTest(width=width, length=length, offset=offset, radius=radius):
                # A pivot ahead of the middle leaves less body in front of it.
                inner, outer = sampled_arc(width, length / 2 - offset, length / 2 + offset, radius)
                arc = swept_arc(body(width, length), radius, pivot_offset_m=offset)
                # Points are up to 0.04 m apart, so the nearest one can be missed slightly.
                self.assertAlmostEqual(arc.inner_radius_m, inner, delta=5e-4)
                self.assertAlmostEqual(arc.outer_radius_m, outer, delta=1e-9)

    def test_turning_centre_under_the_body(self):
        robot = body(3, 4)
        spin = swept_arc(robot, 0)
        self.assertEqual((spin.inner_radius_m, spin.width_m), (0, 5))  # 3-4-5 diagonal
        inside = swept_arc(robot, 1.4)
        self.assertEqual(inside.inner_radius_m, 0)
        self.assertAlmostEqual(inside.width_m, 2 * math.hypot(2.9, 2))
        edge = swept_arc(robot, 1.5)
        self.assertEqual(edge.inner_radius_m, 0)
        self.assertAlmostEqual(edge.width_m, math.sqrt(13))

    def test_large_radius_approaches_body_width(self):
        widths = [swept_arc(body(0.9, 1.1), r).width_m for r in (1, 10, 100, 1e4)]
        self.assertEqual(widths, sorted(widths, reverse=True))
        self.assertGreater(widths[-1], 0.9)
        self.assertAlmostEqual(widths[-1], 0.9, delta=1e-4)


class CornerTests(unittest.TestCase):
    def test_matches_sampled_drive_through(self):
        for width, length in ((0.9, 1.1), (1, 4), (3.1, 2.7), (1, 0.6)):
            for radius in (0, 0.3 * width, width / 2, width, 2.5 * width):
                with self.subTest(width=width, length=length, radius=radius):
                    self.assertAlmostEqual(corner_width_m(body(width, length), radius),
                                           sampled_corner_width(width, length, radius), delta=5e-4)

    def test_long_body_reaches_the_classic_result(self):
        # Ladder-type problem: L = 2 (sqrt(2) w - W), so L = 6, W = 1 gives w = 2 sqrt(2).
        robot = body(1, 6)
        self.assertAlmostEqual(best_corner_radius_m(robot), 2.5)
        self.assertAlmostEqual(corner_width_m(robot, best_corner_radius_m(robot)), 2 * math.sqrt(2))

    def test_best_radius_beats_a_sampled_search(self):
        for width, length in ((1, 6), (1, 2), (1, 1.9), (0.9, 1.1), (2, 1)):
            with self.subTest(width=width, length=length):
                robot = body(width, length)
                found = min(sampled_corner_width(width, length, i * 0.1, steps=30) for i in range(31))
                best = corner_width_m(robot, best_corner_radius_m(robot))
                self.assertLessEqual(best, found + 5e-3)
                self.assertGreaterEqual(best, found - 0.02)  # the search grid is 0.1 m

    def test_short_body_does_not_use_the_long_body_formula(self):
        # Turning about the inner corner: hypot(4, 6 / 2) = 5, where (L + 2W) / (2 sqrt 2) = 4.95.
        robot = body(4, 6)
        self.assertEqual(best_corner_radius_m(robot), 2)
        self.assertAlmostEqual(corner_width_m(robot, 2), 5)
        # For a very short body that formula would even be narrower than the body.
        self.assertGreater(corner_width_m(body(2, 0.5), 1), 2)

    def test_offset_pivot_needs_more_room(self):
        for offset in (0.4, -0.4):
            self.assertGreater(corner_width_m(body(1, 4), 1.5, pivot_offset_m=offset),
                               corner_width_m(body(1, 4), 1.5))

    def test_width_is_continuous_when_the_centre_leaves_the_body(self):
        robot = body(1, 1.5)
        self.assertAlmostEqual(corner_width_m(robot, 0.5 - 1e-9), corner_width_m(robot, 0.5))

    def test_invalid_input(self):
        good = body(1, 2)
        for radius in (-0.1, math.nan, math.inf, "1", True):
            with self.subTest(radius=radius), self.assertRaises(ValueError):
                corner_width_m(good, radius)
        for bad in (body(0, 2), body(1, -2), body(1, 2, -0.1), body(math.nan, 2)):
            with self.subTest(robot=bad), self.assertRaises(ValueError):
                swept_arc(bad, 1)
        for offset in (1.01, math.nan):
            with self.subTest(offset=offset), self.assertRaises(ValueError):
                swept_arc(good, 1, pivot_offset_m=offset)


class FormationEnvelopeTests(unittest.TestCase):
    def test_yuki_teams_reproduce_the_layouts(self):
        for team in LAYOUTS:
            with self.subTest(layout=team.layout):
                robot = formation_robot(LAYOUTS[0].robot, team.layout)
                self.assertAlmostEqual(robot.width_m, team.robot.width_m)
                self.assertAlmostEqual(robot.length_m, team.robot.length_m)
                self.assertEqual(robot.max_speed_mps, team.robot.max_speed_mps)

    def test_class_a_team_sizes_by_hand(self):
        duo = formation_robot(ROBOTS["class_a"], "1x2")  # 2 x 0.6 + 0.5 by 0.8 + 1.0
        self.assertAlmostEqual(duo.width_m, 1.7)
        self.assertAlmostEqual(duo.length_m, 1.8)
        matrix = formation_robot(ROBOTS["class_a"], "2x2")  # 2 x 0.6 + 0.6 by 2 x 0.8 + 0.9
        self.assertAlmostEqual(matrix.width_m, 1.8)
        self.assertAlmostEqual(matrix.length_m, 2.5)
        self.assertEqual(matrix.clearance_m, 0.15)

    def test_unknown_layout(self):
        for layout in ("2x1", "", "3x3"):
            with self.subTest(layout=layout), self.assertRaises(ValueError):
                formation_robot(ROBOTS["class_a"], layout)

    def test_bounds_for_every_class_and_layout(self):
        for name in CLASSES:
            for layout in TEAMS:
                with self.subTest(robot=name, layout=layout):
                    robot = formation_robot(ROBOTS[name], layout)
                    width, length = robot.required_width_m, robot.required_length_m
                    best = compare_corner(robot)
                    self.assertAlmostEqual(best.exact_m, sampled_corner_width(width, length, best.radius_m),
                                           delta=5e-4)
                    self.assertGreater(best.exact_m, width)
                    self.assertGreaterEqual(best.circumscribed_m, math.dist((0, 0), (width, length)))
                    self.assertLess(best.difference_pct, 0)
                    self.assertGreater(swept_arc(robot, 5).width_m, width)

    def test_comparison_uses_the_planner_value(self):
        robot = ROBOTS["class_a"]
        spin = compare_corner(replace(robot, turn_diameter_m=2.0))
        self.assertEqual(spin.circumscribed_m, 2.0)
        # Padded 0.9 x 1.1 m: hypot(0.9, 0.55) = 1.0548 against hypot(0.9, 1.1) = 1.4213.
        best = compare_corner(robot)
        self.assertAlmostEqual(best.exact_m, 1.0548, places=4)
        self.assertAlmostEqual(best.circumscribed_m, 1.4213, places=4)
        self.assertAlmostEqual(best.difference_pct, -25.8, places=1)

    def test_a_wide_arc_can_need_more_than_the_existing_model(self):
        wide = compare_corner(ROBOTS["class_a"], 5.0)
        self.assertGreater(wide.difference_m, 0)
        self.assertGreater(wide.difference_pct, 0)


class StabilityTests(unittest.TestCase):
    com = combine(CHASSIS, PAYLOAD)

    def test_combined_centre_of_mass(self):
        com = combine(PointMass(30, 0, 0, 0.2), PointMass(10, 0.4, -0.2, 1.0))
        for actual, expected in zip((com.mass_kg, com.x_m, com.y_m, com.z_m), (40, 0.1, -0.05, 0.4)):
            self.assertAlmostEqual(actual, expected)

    def test_centred_load_is_symmetric(self):
        limits = tipping_limits(PointMass(1, 0, 0, 0.5), Support(0.4, 0.25))
        self.assertAlmostEqual(limits.left_turn_mps2, G / 2)
        self.assertAlmostEqual(limits.right_turn_mps2, G / 2)
        self.assertAlmostEqual(limits.speed_up_mps2, 0.8 * G)
        self.assertAlmostEqual(limits.brake_mps2, 0.8 * G)

    def test_offset_load_weakens_the_correct_side(self):
        # Load to the front left: right turns and braking become the weak directions.
        limits = tipping_limits(PointMass(1, 0.1, 0.05, 0.5), Support(0.4, 0.25))
        self.assertAlmostEqual(limits.right_turn_mps2, 0.4 * G)
        self.assertAlmostEqual(limits.left_turn_mps2, 0.6 * G)
        self.assertAlmostEqual(limits.brake_mps2, 0.6 * G)
        self.assertAlmostEqual(limits.speed_up_mps2, 1.0 * G)
        self.assertEqual(limits.a_lat_max_mps2, limits.right_turn_mps2)
        self.assertEqual(limits.a_long_max_mps2, limits.brake_mps2)

    def test_zmp_leaves_over_the_side_named_by_each_limit(self):
        com, support = PointMass(1, 0.1, 0.05, 0.5), Support(0.4, 0.25)
        limits = tipping_limits(com, support)
        for ax, ay, axis, edge in (
            (0, limits.left_turn_mps2, "y_zmp_m", -0.25), (0, -limits.right_turn_mps2, "y_zmp_m", 0.25),
            (limits.speed_up_mps2, 0, "x_zmp_m", -0.4), (-limits.brake_mps2, 0, "x_zmp_m", 0.4),
        ):
            with self.subTest(ax=ax, ay=ay):
                self.assertAlmostEqual(getattr(assess(com, support, ax, ay), axis), edge)
                self.assertNotEqual(assess(com, support, 0.99 * ax, 0.99 * ay).level, UNSTABLE)
                self.assertEqual(assess(com, support, 1.01 * ax, 1.01 * ay).level, UNSTABLE)

    def test_centre_of_mass_on_or_outside_the_support(self):
        for x, y in ((0.25, 0), (0, -0.25), (0.3, 0), (0, 0.3), (-0.3, -0.3)):
            with self.subTest(x=x, y=y):
                com = PointMass(1, x, y, 0.5)
                limits = tipping_limits(com, SUPPORT)
                self.assertEqual(assess(com, SUPPORT).level, UNSTABLE)
                self.assertEqual((limits.a_lat_max_mps2, limits.a_long_max_mps2), (0, 0))
                self.assertEqual(corner_speed_limit_mps(com, SUPPORT, 2, 1), 0)

    def test_combined_acceleration_uses_the_joint_margin(self):
        com, support = PointMass(1, 0, 0, G / 10), Support(0.4, 0.3)  # ZMP moves 0.1 m per m/s2
        self.assertAlmostEqual(assess(com, support, 1, 0).margin_m, 0.3)
        self.assertAlmostEqual(assess(com, support, 0, 1).margin_m, 0.2)
        self.assertAlmostEqual(assess(com, support, 3, 1).margin_m, 0.1)
        # 0.3 m and 0.4 m past a corner: 0.5 m from the support, not 0.4 m.
        self.assertAlmostEqual(assess(com, support, 7, 7).margin_m, -0.5)
        self.assertAlmostEqual(assess(com, support, 7, 0).margin_m, -0.3)
        # A lateral level that is fine alone is not fine during hard braking.
        self.assertEqual(assess(com, support, 0, 1).level, SAFE)
        self.assertEqual(assess(com, support, -3, 1).level, CAUTION)
        self.assertEqual(assess(com, support, -4.1, 1).level, UNSTABLE)
        self.assertGreater(corner_speed_limit_mps(com, support, 1, 5, accel_x_mps2=-2), 0)
        self.assertEqual(corner_speed_limit_mps(com, support, 1, 5, accel_x_mps2=-3), 0)

    def test_speed_limit_by_hand(self):
        com, support = PointMass(1, 0, 0, G / 10), Support(0.4, 0.3)
        # 0.3 / 1.5 = 0.2 m of travel allows 2 m/s2, so v = sqrt(2 x 2) = 2 m/s.
        self.assertAlmostEqual(corner_speed_limit_mps(com, support, 2, 5), 2)
        self.assertEqual(corner_speed_limit_mps(com, support, 2, 1.2), 1.2)
        # An offset of 0.1 m to either side leaves 0.1 m of travel: v = sqrt(1 x 4).
        for y in (-0.1, 0.1):
            with self.subTest(y=y):
                self.assertAlmostEqual(corner_speed_limit_mps(replace(com, y_m=y), support, 4, 5), 2)

    def test_speed_limit_falls_with_height_and_keeps_its_reserve(self):
        speeds = []
        for height in (0.3, 0.6, 0.9, 1.2, 1.5):
            com = combine(CHASSIS, PointMass(5, 0, 0.1, height))
            speed = corner_speed_limit_mps(com, SUPPORT, 1.0, 10)
            speeds.append(speed)
            for side in (-1, 1):
                with self.subTest(height=height, side=side):
                    y_zmp = com.y_m - side * speed**2 * com.z_m / G
                    self.assertLessEqual(abs(y_zmp) * SAFETY_FACTOR, 0.25 + 1e-9)
                    self.assertEqual(assess(com, SUPPORT, 0, side * speed**2).level, SAFE)
            # The load sits left, so 1% more speed uses up the reserve in a right turn.
            self.assertEqual(assess(com, SUPPORT, 0, -(1.01 * speed) ** 2).level, CAUTION)
        self.assertTrue(all(a > b > 0 for a, b in zip(speeds, speeds[1:])), speeds)

    def test_invalid_input(self):
        for args in ((-1, 0, 0, 1), (1, math.nan, 0, 1), (1, 0, 0, -1), (1, 0, math.inf, 1)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                PointMass(*args)
        for args in ((0, 1), (1, -1), (1, math.nan)):
            with self.subTest(support=args), self.assertRaises(ValueError):
                Support(*args)
        with self.assertRaises(ValueError):
            combine(PointMass(0, 0, 0, 1), PointMass(0, 0, 0, 1))
        with self.assertRaises(ValueError):
            tipping_limits(PointMass(1, 0, 0, 0), SUPPORT)
        for radius, speed, accel in ((0, 1, 0), (1, 0, 0), (math.nan, 1, 0), (1, 1, math.nan)):
            with self.subTest(radius=radius, speed=speed, accel=accel), self.assertRaises(ValueError):
                corner_speed_limit_mps(self.com, SUPPORT, radius, speed, accel_x_mps2=accel)


class ExistingModelConsistencyTests(unittest.TestCase):
    """Same inputs through constraints.py and hardware_dynamics.py."""

    def test_same_tipping_threshold_for_a_centred_load(self):
        com = combine(CHASSIS, PAYLOAD)
        for radius in (0.3, 1.2, 4.0):
            with self.subTest(radius=radius):
                old = corner_limits(radius, DRY_EPOXY, 1.0)
                self.assertAlmostEqual(com.z_m, old.com_height_m)
                self.assertAlmostEqual(tipping_limits(com, SUPPORT).a_lat_max_mps2 * radius, old.rollover_mps**2)
                # Intended difference: the recommendation here carries the safety factor.
                limit = corner_speed_limit_mps(com, SUPPORT, radius, 100)
                self.assertAlmostEqual(old.rollover_mps**2 / limit**2, SAFETY_FACTOR)

    def test_offset_load_is_stricter_than_the_centred_model(self):
        com = combine(CHASSIS, replace(PAYLOAD, mass_kg=5.0, y_m=0.1))
        old = corner_limits(1.0, DRY_EPOXY, 1.0, payload_kg=5.0)
        self.assertAlmostEqual(com.z_m, old.com_height_m)
        self.assertLess(tipping_limits(com, SUPPORT).a_lat_max_mps2, old.rollover_mps**2)

    def test_grip_is_left_to_the_existing_model(self):
        # With these placeholders the robot slides before it tips, and only corner_limits sees it.
        self.assertGreater(tipping_limits(combine(CHASSIS, PAYLOAD), SUPPORT).a_lat_max_mps2, DRY_EPOXY * G)
        old = corner_limits(1.0, DRY_EPOXY, 1.0)
        self.assertEqual(old.cap_mps, old.slip_mps)

    def test_same_footprint_and_spin_diameter(self):
        for name in CLASSES:
            with self.subTest(robot=name):
                robot = ROBOTS[name]
                straight = swept_arc(robot, 1e6).width_m
                self.assertTrue(aisle_feasible(robot, straight, 0.0))
                self.assertFalse(aisle_feasible(robot, straight - 1e-3, 0.0))
                spin = swept_arc(replace(robot, turn_diameter_m=0.0), 0).width_m
                self.assertAlmostEqual(spin, swept_width(robot, math.pi), delta=1e-3)


if __name__ == "__main__":
    unittest.main()
