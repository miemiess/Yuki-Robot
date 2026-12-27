"""Reproducible simulation fixtures for the optional Yuki extension."""

import math
import unittest
from collections import Counter, deque
from dataclasses import dataclass, replace
from pathlib import Path

from planner.balance_planner import ABSOLUTE_BALANCE, FASTEST, G, BalancePlanner, compare_modes
from planner.constraints import ConstraintValidator, distance_to_polygon
from planner.corridor_guard import (
    BALANCED_SAFE_HOLD, ON_TRACK, REROUTE_VERIFIED_CORRIDOR, SPEED_CLAMP_BALANCE,
    CorridorGuard, Frame, Obstacle,
)
from planner.formation import LAYOUTS, Payload, select_formation
from planner.map_loader import load_map, load_robots
from planner.models import Edge, FabMap, KeepOutZone, Node

CONFIGS = Path(__file__).resolve().parents[1] / "configs"
SAMPLE = load_map(CONFIGS / "maps/sample_fab.json")
MEDIUM = load_map(CONFIGS / "maps/medium_fab.json")
SOLO, DUO, MATRIX = LAYOUTS
LIGHT = Payload(0.3, 0.5, 0.5)
CLEAR = Frame(0, 0, 0.25, 0.25, 4.0)


def corner(width=4.0, length=5.0, **flags):
    nodes = {"S": Node("S", 0, 0), "J": Node("J", length, 0), "G": Node("G", length, length)}
    return FabMap("corner", nodes, (Edge("S", "J", length, width, 1.2),
                                    Edge("J", "G", length, width, 1.2, **flags)))


def simulate(case):
    """10 Hz replay. Track commands subject to finite braking on a hold.

    Start eight metres into the planned route, crossing the first junction.
    A sudden intrusion on the outgoing leg persists through the last frame.
    """
    plan = BalancePlanner(SAMPLE, SOLO).plan("S1", "M2")
    guard = CorridorGuard(SAMPLE, SOLO.robot, plan.path)
    progress, speed = 8.0, 0.25
    for i in range(120):
        blind = case == "disturbed" and 20 <= i < 60
        error = (-1)**i * (0.08 if case == "disturbed" else 0.01)
        discs = (Obstacle(1.0, 10, 0.12),) if case == "intrusion" and i >= 90 else ()
        obs = Frame(progress, error, speed, 0.6 if blind else 0.25, 0.2 if blind else 4, blind,
                    obstacles=discs)
        record = guard.step(obs)
        speed = max(record.command_mps, speed - guard.brake * guard.dt)
        progress += speed * guard.dt
    return guard


@dataclass(frozen=True)
class Motion:
    """One interval of constant acceleration under a delayed command."""

    tick: int
    start_m: float
    end_m: float
    entry_mps: float
    exit_mps: float
    applied_mps: float


def simulate_braking():
    """A stationary disc suddenly enters S1-S3 after one second at 0.8 m/s.

    Sense every 100 ms and delay commands by 150 ms. Integrate the plant
    twice per tick to resolve the half-tick latency. Continue requesting
    cruise after the obstacle appears, including the stationary tail.
    """
    plan = BalancePlanner(SAMPLE, SOLO).plan("S1", "M2")
    guard = CorridorGuard(SAMPLE, SOLO.robot, plan.path, dt_s=0.1, reaction_s=0.15)
    dt = guard.dt / 2
    progress, speed, cruise = 2.0, 0.8, 0.8
    pending = deque([cruise] * 3)
    motion = []
    for tick in range(50):
        discs = (Obstacle(0, 5.7005, 0.12),) if tick >= 10 else ()
        audit = guard.step(Frame(progress, 0.02, speed, cruise, 4, obstacles=discs))
        for _ in range(2):
            pending.append(audit.command_mps)
            applied = pending.popleft()
            next_speed = min(speed + guard.slew * dt, max(applied, speed - guard.brake * dt))
            end = progress + (speed + next_speed) * dt / 2
            motion.append(Motion(tick, progress, end, speed, next_speed, applied))
            progress, speed = end, next_speed
    return guard, motion


class FormationTests(unittest.TestCase):
    def test_mass_boundaries_and_explanations(self):
        for kg, team in [(0, SOLO), (0.5, SOLO), (0.501, DUO), (3, DUO), (3.01, MATRIX), (5, MATRIX)]:
            with self.subTest(kg=kg):
                rec = select_formation(SAMPLE, "S1", "G1", replace(LIGHT, mass_kg=kg))
                self.assertTrue(rec.feasible)
                self.assertEqual(rec.formation, team)
                self.assertEqual(rec.route.distance_m, 40)
                self.assertIn("smallest feasible", rec.reasons[-1])
                self.assertIn("kg capacity", rec.reasons[-1])
                self.assertFalse(ConstraintValidator(SAMPLE, team.robot).check_path(rec.route.path))

    def test_cooperation_and_availability(self):
        for minimum, team in [(1, SOLO), (2, DUO), (3, MATRIX), (4, MATRIX)]:
            rec = select_formation(SAMPLE, "S1", "G1", replace(LIGHT, min_vehicles=minimum))
            self.assertEqual(rec.formation, team)
        for minimum, count in [(1, 0), (2, 1), (3, 3), (5, 20)]:
            rec = select_formation(SAMPLE, "S1", "G1", replace(LIGHT, min_vehicles=minimum),
                                   available_vehicles=count)
            self.assertFalse(rec.feasible)
            self.assertIn("available", rec.reasons[-1])

    def test_no_load_or_route_fallback(self):
        heavy = select_formation(SAMPLE, "S1", "G1", replace(LIGHT, mass_kg=5.01))
        self.assertIsNone(heavy.route)
        self.assertEqual(len(heavy.reasons), 3)
        self.assertFalse(select_formation(SAMPLE, "S1", "M2", Payload(2, 1, 1)).feasible)
        for fab in (corner(1.5), corner(blocked=True), corner(keep_out=True)):
            self.assertFalse(select_formation(fab, "S", "G", LIGHT).feasible)

    def test_combined_overhang_straight_and_turn(self):
        fab = corner(2)
        cargo = Payload(0.4, 1.6, 2.1)
        rec = select_formation(fab, "S", "J", cargo)
        self.assertEqual(rec.formation.robot.required_width_m, 2)
        self.assertEqual(rec.formation.robot.length_m, 2.1)
        self.assertFalse(select_formation(fab, "S", "G", cargo).feasible)
        self.assertFalse(select_formation(fab, "S", "J", replace(cargo, width_m=1.61)).feasible)
        self.assertEqual(SOLO.robot.width_m, 0.7)

    def test_matrix_turn_threshold(self):
        payload = Payload(4, 1, 1)
        width = MATRIX.robot.swept_diameter_m
        self.assertTrue(select_formation(corner(width), "S", "G", payload).feasible)
        self.assertFalse(select_formation(corner(width - 0.001), "S", "G", payload).feasible)

    def test_zero_distance_and_unknown(self):
        self.assertEqual(select_formation(SAMPLE, "S1", "S1", LIGHT).route.path, ("S1",))
        with self.assertRaises(ValueError):
            select_formation(SAMPLE, "missing", "G1", LIGHT)

    def test_invalid_load_or_fleet(self):
        for bad in (math.nan, math.inf, -1, True, "1", None):
            for field in ("mass_kg", "width_m", "length_m", "min_vehicles"):
                with self.assertRaises(ValueError):
                    replace(LIGHT, **{field: bad})
            with self.assertRaises(ValueError):
                select_formation(SAMPLE, "S1", "G1", LIGHT, available_vehicles=bad)
        for field in ("width_m", "length_m", "min_vehicles"):
            with self.assertRaises(ValueError):
                replace(LIGHT, **{field: 0})

    def test_fixed_classes_stay_separate(self):
        robots = load_robots(CONFIGS / "robot_classes/micron_placeholder.json")
        self.assertEqual([(robots[k].width_m, robots[k].length_m, robots[k].max_speed_mps)
                          for k in ("class_a", "class_b", "class_c")],
                         [(0.6, 0.8, 1.5), (0.8, 1.0, 1.2), (1.3, 1.7, 0.8)])
        for team in (SOLO, DUO):
            self.assertAlmostEqual(team.robot.swept_diameter_m, robots[team.robot.id].swept_diameter_m)


class BalanceTests(unittest.TestCase):
    def test_both_maps_trade_time_for_balance(self):
        for fab, start, goal in [(SAMPLE, "S1", "M2"), (MEDIUM, "A01", "T08BC")]:
            fast, safe = compare_modes(fab, SOLO, start, goal)
            self.assertNotEqual(fast.path, safe.path)
            self.assertLess(fast.travel_time_s, safe.travel_time_s)
            self.assertGreater(fast.peak_lateral_mps2, 3 * safe.peak_lateral_mps2)
            self.assertGreater(fast.peak_tilt_deg, 3 * safe.peak_tilt_deg)
            self.assertLess(fast.balance_score, safe.balance_score)
            for plan in (fast, safe):
                self.assertFalse(ConstraintValidator(fab, SOLO.robot).check_path(plan.path))
                self.assertAlmostEqual(plan.peak_tilt_deg, math.degrees(math.atan(plan.peak_lateral_mps2 / G)))
                self.assertTrue(0 <= plan.balance_score <= 100)
                self.assertGreater(plan.expanded, 0)
                self.assertGreaterEqual(plan.solve_ms, 0)

    def test_weight_alone_changes_path_and_objective(self):
        a, b = [BalancePlanner(SAMPLE, SOLO, w_b=w).plan("S1", "M2") for w in (0, 4)]
        self.assertEqual(a.path, ("S1", "A1", "M1", "M2"))
        self.assertEqual(b.path, ("S1", "S3", "M1", "M2"))
        self.assertLess(a.travel_time_s, b.travel_time_s)
        self.assertAlmostEqual(a.objective, a.travel_time_s)
        self.assertAlmostEqual(b.objective, b.travel_time_s + 4 * b.balance_cost)
        self.assertLess(b.objective, a.travel_time_s + 4 * a.balance_cost)
        self.assertEqual(BalancePlanner(SAMPLE, SOLO, w_t=2, w_b=8).plan("S1", "M2").path, b.path)

    def test_legal_heading_beats_cheaper_illegal_arrival(self):
        nodes = {k: Node(k, x, y) for k, x, y in
                 [("S", 0, 0), ("J", 2, 0), ("G", 2, 2), ("A", 0, -2), ("B", 2, -2)]}
        fab = FabMap("arrival", nodes, tuple(Edge(u, v, 2, width, 1) for u, v, width in [
            ("S", "J", 1.1), ("J", "G", 1.1), ("S", "A", 2), ("A", "B", 2), ("B", "J", 2)
        ]))
        rec = select_formation(fab, "S", "G", LIGHT)
        for plan in (rec.route, *compare_modes(fab, rec.formation, "S", "G")):
            self.assertEqual(plan.path, ("S", "A", "B", "J", "G"))

    def test_exact_ramps_and_steady_cruise(self):
        for length in (0.05, 8.0):
            p = BalancePlanner(corner(length=length), SOLO, FASTEST)
            leg, = p.plan("S", "J").legs
            peak = min(1.2, math.sqrt(length * p.accel_mps2))
            self.assertAlmostEqual(leg.peak_mps, peak)
            self.assertAlmostEqual(leg.time_s, length / peak + peak / p.accel_mps2)
            self.assertAlmostEqual(leg.shock, 2 * p.accel_mps2 * peak**2)
            self.assertEqual(leg.lateral_mps2, 0.0)

    def test_continuity_shock_and_consecutive_turns(self):
        p = BalancePlanner(SAMPLE, SOLO, FASTEST)
        plan = p.plan("S1", "M2")
        self.assertTrue(plan.legs[1].repeated_turn)
        self.assertFalse(plan.legs[0].repeated_turn)
        self.assertEqual(plan.legs[0].entry_mps, 0)
        self.assertEqual(plan.legs[-1].exit_mps, 0)
        for prev, leg in zip(plan.legs, plan.legs[1:]):
            self.assertEqual(prev.exit_mps, leg.entry_mps)
            self.assertLessEqual(leg.peak_mps, SAMPLE.edge_between(leg.u, leg.v).speed_limit_mps)
        self.assertAlmostEqual(plan.travel_time_s, sum(x.time_s for x in plan.legs))
        self.assertAlmostEqual(plan.distance_m, sum(x.distance_m for x in plan.legs))
        self.assertAlmostEqual(plan.balance_cost, sum(x.balance_cost for x in plan.legs))

    def test_flatness_and_corner_speed(self):
        for team in LAYOUTS:
            p = BalancePlanner(corner(), team)
            leg = p.plan("S", "G").legs[0]
            self.assertAlmostEqual(leg.lateral_mps2, p.lateral_limit_mps2)
            self.assertAlmostEqual(leg.exit_mps**2 * math.sqrt(2), leg.lateral_mps2)
            self.assertEqual(leg.flatness > 0, team.vehicles > 1)

    def test_dynamic_speed_and_closure(self):
        p = BalancePlanner(corner(), SOLO)
        p.graph.set_speed_limit("J", "G", 0.1)
        first, second = p.plan("S", "G").legs
        self.assertAlmostEqual(first.exit_mps, 0.1)
        self.assertAlmostEqual(second.peak_mps, 0.1)
        p.graph.block("J", "G")
        result = p.plan("S", "G")
        self.assertFalse(result.feasible)
        self.assertTrue(math.isinf(result.objective))
        self.assertEqual(result.balance_score, 0)

    def test_shared_constraints_and_stationary(self):
        for fab in (corner(1.5), corner(keep_out=True), corner(blocked=True)):
            p = BalancePlanner(fab, SOLO)
            self.assertFalse(p.plan("S", "G").feasible)
            idle = p.plan("S", "S")
            self.assertEqual((idle.path, idle.objective, idle.balance_score), (("S",), 0, 100))
        zone = KeepOutZone("Z", ((-1, -1), (-1, 1), (1, 1), (1, -1)))
        fab = replace(corner(), keep_out_zones=(zone,))
        self.assertFalse(BalancePlanner(fab, SOLO).plan("S", "S").feasible)
        self.assertFalse(select_formation(fab, "S", "S", LIGHT).feasible)

    def test_invalid_modes_weights_and_nodes(self):
        for kw in (dict(mode="foo"), dict(mode=FASTEST, w_b=1), dict(w_b=-1), dict(w_t=0),
                   dict(w_b=math.nan), dict(w_t=math.inf), dict(w_t=True)):
            with self.assertRaises(ValueError):
                BalancePlanner(SAMPLE, SOLO, **kw)
        with self.assertRaises(ValueError):
            BalancePlanner(SAMPLE, SOLO, ABSOLUTE_BALANCE).plan("S1", "missing")


class CorridorTests(unittest.TestCase):
    def guard(self, **kwargs):
        return CorridorGuard(corner(), SOLO.robot, ("S", "J", "G"), **kwargs)

    def test_controllable_intrusion_brakes_to_rest_with_latency(self):
        guard, motion = simulate_braking()
        self.assertEqual(guard.path, ("S1", "S3", "M1", "M2"))
        self.assertEqual(len(guard.audit), 50)
        seen = guard.audit[10]
        self.assertAlmostEqual(seen.frame.progress_m, 2.8)
        self.assertAlmostEqual(seen.frame.speed_mps, 0.8)
        self.assertAlmostEqual(seen.obstacle_m, 2.0)
        self.assertAlmostEqual(seen.stopping_m, 0.6)
        self.assertEqual(guard.observed_lock_ratio, 1)
        self.assertEqual(guard.max_lateral_error_m, 0.02)
        self.assertEqual(Counter(a.action for a in guard.audit),
                         {ON_TRACK: 19, SPEED_CLAMP_BALANCE: 15, BALANCED_SAFE_HOLD: 16})
        self.assertEqual(guard.verified_movement_ratio, 34 / 50)
        self.assertGreater(min(a.available_m - a.stopping_m for a in guard.audit), 0.29)
        self.assertGreater(guard.audit[34].frame.speed_mps, 0)
        self.assertGreater(guard.audit[38].frame.speed_mps, 0)
        self.assertTrue(all(a.frame.speed_mps == a.command_mps == 0 for a in guard.audit[39:]))
        self.assertTrue(all(a.frame.obstacles and a.frame.requested_mps == 0.8 for a in guard.audit[10:]))
        self.assertAlmostEqual(motion[-1].end_m, guard.audit[-1].frame.progress_m)
        self.assertGreater(guard.audit[-1].obstacle_m, guard.obstacle_buffer_m)

    def test_actual_braking_trajectory_including_zero_command_motion(self):
        guard, motion = simulate_braking()
        edge = SAMPLE.edge_between("S1", "S3")
        self.assertFalse(edge.blocked or edge.keep_out)
        self.assertEqual(len(motion), 100)
        moving = set()
        for k, m in enumerate(motion):
            a = guard.audit[m.tick]
            # Verify the plant independently of the positive-command metric.
            expected = 0.8 if k < 3 else guard.audit[(k - 3) // 2].command_mps
            self.assertEqual(m.applied_mps, expected)
            self.assertAlmostEqual(m.end_m - m.start_m, 0.025 * (m.entry_mps + m.exit_mps))
            self.assertLessEqual(abs(m.exit_mps - m.entry_mps), 0.8 * 0.05 + 1e-12)
            if k:
                self.assertEqual(m.start_m, motion[k - 1].end_m)
                self.assertEqual(m.entry_mps, motion[k - 1].exit_mps)
            if k % 2 == 0:
                self.assertEqual((m.start_m, m.entry_mps), (a.frame.progress_m, a.frame.speed_mps))
            if m.end_m > m.start_m:
                moving.add(m.tick)
            self.assertTrue(0 <= m.start_m <= m.end_m <= edge.length_m)
            self.assertTrue(a.on_expected_route)
            self.assertFalse(a.frame.blind or a.frame.keep_out)
            vmax = max(m.entry_mps, m.exit_mps)
            self.assertTrue(0 <= min(m.entry_mps, m.exit_mps) <= vmax <= edge.speed_limit_mps)
            # This entire run is on the northbound chord x=0. Check the
            # swept interval against map polygons and the inflated disc.
            error = a.frame.lateral_error_m
            self.assertLessEqual(abs(error), guard.e_max)
            self.assertLessEqual(SOLO.robot.required_width_m + 2 * abs(error), edge.aisle_width_m)
            for zone in SAMPLE.keep_out_zones:
                distance = distance_to_polygon((-error, m.start_m), (-error, m.end_m), zone.polygon)
                self.assertGreater(distance, SOLO.robot.required_width_m / 2)
            for disc in a.frame.obstacles:
                radius = SOLO.robot.swept_diameter_m / 2 + disc.radius_m
                self.assertLess(m.end_m, disc.y)
                self.assertGreater(math.hypot(disc.x + error, disc.y - m.end_m), radius)
                self.assertAlmostEqual(a.obstacle_m, disc.y - radius - abs(error) - a.frame.progress_m)
            # Even the highest speed anywhere on this interval can stop
            # within the shortest remaining verified distance on it.
            remaining = a.available_m - (m.end_m - a.frame.progress_m)
            self.assertGreater(remaining - (vmax * 0.25 + vmax**2 / 1.6), 0.25)
        self.assertEqual(moving, set(range(39)))
        self.assertEqual(sum(guard.audit[t].command_mps == 0 for t in moving), 5)

    def test_clear_disturbed_and_sudden_intrusion(self):
        for case, ratio, error, interventions in [
            ("clear", 1, 0.01, 0), ("disturbed", 1, 0.08, 40), ("intrusion", 0.75, 0.01, 30)
        ]:
            guard = simulate(case)
            self.assertEqual(len(guard.audit), 120)
            self.assertEqual(guard.observed_lock_ratio, ratio)
            self.assertEqual(guard.verified_movement_ratio, ratio)
            self.assertEqual(guard.max_lateral_error_m, error)
            self.assertEqual(len(guard.intercept_events), interventions)
            counts = Counter(v for a in guard.audit for v in a.violations)
            self.assertEqual(counts["blind"] + counts["keep_out"], 0)
            if case == "intrusion":
                self.assertEqual(counts["intrusion"], 30)
                self.assertEqual(counts["stopping"], 4)
                self.assertTrue(all(a.action == BALANCED_SAFE_HOLD for a in guard.intercept_events))
            if case == "disturbed":
                self.assertTrue(all(a.action == SPEED_CLAMP_BALANCE for a in guard.intercept_events))

    def test_signed_boundary_and_held_violation(self):
        guard = self.guard()
        self.assertEqual(guard.observed_lock_ratio, 0)
        for e in (0.1, -0.1, -0.101, 0.11):
            a = guard.step(replace(CLEAR, lateral_error_m=e))
            self.assertEqual(a.on_expected_route, abs(e) <= 0.1)
            if not a.on_expected_route:
                self.assertEqual(a.command_mps, 0)
                self.assertEqual(a.frame.lateral_error_m, e)
        self.assertEqual(guard.observed_lock_ratio, 0.5)
        self.assertEqual(guard.max_lateral_error_m, 0.11)

    def test_observed_and_prevented_differ(self):
        guard = self.guard()
        hold = guard.step(Frame(0, 0, 0, 0.5, 0))
        self.assertTrue(hold.on_expected_route)
        self.assertFalse(hold.verified_movement)
        unsafe = guard.step(Frame(0, 0, 0, 0, 2, keep_out=True))
        self.assertFalse(unsafe.on_expected_route)
        self.assertIn("keep_out", unsafe.violations)
        self.assertEqual(guard.observed_lock_ratio, 0.5)
        self.assertEqual(guard.verified_movement_ratio, 0)

    def test_negative_control_all_frames_in_denominator(self):
        guard = CorridorGuard(SAMPLE, SOLO.robot, ("S1", "A1", "M1", "M2"))
        for obs in (CLEAR, replace(CLEAR, lateral_error_m=-0.12), replace(CLEAR, keep_out=True),
                    replace(CLEAR, speed_mps=0.4, blind=True), replace(CLEAR, sight_m=math.nan),
                    Frame(0, 0, 0, 0.5, 0)):
            guard.step(obs)
        self.assertEqual(guard.observed_lock_ratio, 2 / 6)
        self.assertEqual(guard.verified_movement_ratio, 1 / 6)
        self.assertEqual(guard.max_lateral_error_m, 0.12)
        self.assertEqual(len(guard.intercept_events), 5)
        self.assertEqual([a.violations for a in guard.audit],
                         [(), ("lateral",), ("keep_out",), ("blind",), ("invalid_frame",), ()])

    def test_blind_limit_and_slew(self):
        guard = self.guard()
        for speed in (0.0, 0.28, 0.3):
            a = guard.step(replace(CLEAR, speed_mps=speed, requested_mps=1, blind=True))
            self.assertTrue(a.on_expected_route)
            self.assertAlmostEqual(a.command_mps, min(0.3, speed + 0.045))
            self.assertEqual(a.action, SPEED_CLAMP_BALANCE)
        bad = guard.step(replace(CLEAR, speed_mps=0.301, blind=True))
        self.assertIn("blind", bad.violations)
        self.assertEqual(bad.action, BALANCED_SAFE_HOLD)

    def test_stopping_boundary_and_command_reserve(self):
        speed = 0.4
        stop = speed * 0.25 + speed**2 / 1.6
        f = replace(CLEAR, speed_mps=speed, requested_mps=1, sight_m=stop)
        rec = self.guard().step(f)
        self.assertAlmostEqual(rec.stopping_m, stop)
        self.assertTrue(rec.on_expected_route)
        cmd = rec.command_mps
        self.assertLessEqual(cmd * 0.35 + cmd**2 / 1.6, stop + 1e-10)
        bad = self.guard().step(replace(f, sight_m=stop - 0.001))
        self.assertIn("stopping", bad.violations)
        self.assertFalse(bad.verified_movement)

    def test_comfort_braking_begins_before_hard_cap(self):
        rec = self.guard().step(replace(CLEAR, speed_mps=0.6, requested_mps=0.6, sight_m=0.45))
        self.assertTrue(rec.on_expected_route)
        self.assertGreaterEqual(rec.speed_cap_mps, 0.6)
        self.assertAlmostEqual(rec.command_mps, 0.6 - 0.045)
        self.assertEqual(rec.action, SPEED_CLAMP_BALANCE)

    def test_forward_scan_around_corner_not_start_goal_chord(self):
        f = replace(CLEAR, progress_m=4.8, obstacles=(Obstacle(5, 2, 0.1),))
        hit = self.guard().step(f)
        self.assertAlmostEqual(hit.obstacle_m, 0.2 + 2 - 0.1 - SOLO.robot.swept_diameter_m / 2)
        miss = self.guard().step(replace(CLEAR, obstacles=(Obstacle(2.5, 2.5, 0.1),)))
        self.assertIsNone(miss.obstacle_m)
        self.assertEqual(miss.action, ON_TRACK)
        behind = self.guard().step(replace(f, obstacles=(Obstacle(1, 0, 0.1),)))
        self.assertIsNone(behind.obstacle_m)

    def test_real_polygon_hit_from_offset(self):
        zone = KeepOutZone("Z", ((1, 0.6), (2, 0.6), (2, 1), (1, 1)))
        fab = replace(corner(), keep_out_zones=(zone,))
        guard = CorridorGuard(fab, SOLO.robot, ("S", "J", "G"))
        rec = guard.step(replace(CLEAR, progress_m=1.5, lateral_error_m=0.08))
        self.assertIn("keep_out", rec.violations)
        self.assertNotIn("lateral", rec.violations)
        self.assertEqual(rec.action, BALANCED_SAFE_HOLD)

    def test_approach_to_narrow_turn_and_speed_drop(self):
        fab = corner(1.6)
        guard = CorridorGuard(fab, SOLO.robot, ("S", "J", "G"))
        rec = guard.step(replace(CLEAR, progress_m=5, lateral_error_m=0.06))
        self.assertIn("aisle", rec.violations)
        slow = replace(fab, edges=(fab.edges[0], replace(fab.edges[1], speed_limit_mps=0.1)))
        guard = CorridorGuard(slow, SOLO.robot, ("S", "J", "G"))
        rec = guard.step(replace(CLEAR, progress_m=4.99))
        self.assertIn("approach_speed", rec.violations)

    def test_verified_switch_retains_prefix(self):
        path = ("S1", "A1", "M1", "M2")
        guard = CorridorGuard(SAMPLE, SOLO.robot, path)
        obs = Frame(8, 0, 0, 0.4, 6, obstacles=(Obstacle(8, 4, 0.3),))
        rec = guard.step(obs, alternative=("A1", "A2", "M2"))
        self.assertEqual(rec.action, REROUTE_VERIFIED_CORRIDOR)
        self.assertEqual(rec.path, ("S1", "A1", "A2", "M2"))
        self.assertIsNotNone(rec.obstacle_m)
        self.assertTrue(rec.verified_movement)
        self.assertEqual(guard.step(obs).path, rec.path)
        self.assertIsNone(guard.audit[-1].obstacle_m)

    def test_stop_band_only_releases_to_a_clear_alternative(self):
        path = ("S1", "A1", "M1", "M2")
        guard = CorridorGuard(SAMPLE, SOLO.robot, path)
        obstacle = Obstacle(8, 1.15, 0.12)
        obs = Frame(8, 0, 0, 0.4, 6, obstacles=(obstacle,))
        alternate = ("A1", "A2", "M2")
        for discs in [(obstacle,), (obstacle, Obstacle(16, 8, 0.1))]:
            rec = guard.step(replace(obs, obstacles=discs), alternative=alternate if len(discs) > 1 else None)
            self.assertTrue(rec.on_expected_route)
            self.assertEqual(rec.path, path)
            self.assertEqual(rec.action, BALANCED_SAFE_HOLD)
            self.assertEqual(rec.command_mps, 0)
        switched = guard.step(obs, alternative=alternate)
        self.assertEqual(switched.action, REROUTE_VERIFIED_CORRIDOR)
        self.assertTrue(switched.verified_movement)
        self.assertEqual(switched.path, ("S1", *alternate))

    def test_reject_bad_alternatives_and_moving_switch(self):
        path = ("S1", "A1", "M1", "M2")
        obs = Frame(8, 0, 0, 0.4, 6, obstacles=(Obstacle(8, 4, 0.3),))
        for alternative in [(), ("A2", "M2"), ("A1", "A2"), ("A1", "missing", "M2"),
                            ("A1", "M2"), ("A1", "M1", "M2")]:
            guard = CorridorGuard(SAMPLE, SOLO.robot, path)
            self.assertEqual(guard.step(obs, alternative=alternative).path, path)
        for f in [replace(obs, speed_mps=0.2), replace(obs, progress_m=8.1),
                  replace(obs, obstacles=obs.obstacles + (Obstacle(16, 8, 0.1),))]:
            guard = CorridorGuard(SAMPLE, SOLO.robot, path)
            self.assertEqual(guard.step(f, alternative=("A1", "A2", "M2")).path, path)

    def test_alt_turn_must_fit_incoming_aisle(self):
        nodes = {k: Node(k, x, y) for k, x, y in
                 [("S", 0, 0), ("J", 5, 0), ("A", 5, 5), ("G", 10, 0)]}
        fab = FabMap("tight", nodes, (Edge("S", "J", 5, 1.2, 1), Edge("J", "G", 5, 2, 1),
                                     Edge("J", "A", 5, 2, 1), Edge("A", "G", 8, 2, 1)))
        guard = CorridorGuard(fab, SOLO.robot, ("S", "J", "G"))
        f = Frame(5, 0, 0, 1, 4, obstacles=(Obstacle(7, 0, 0.1),))
        self.assertEqual(guard.step(f, alternative=("J", "A", "G")).path, ("S", "J", "G"))

    def test_invalid_frames_count_and_fail_closed(self):
        guard = self.guard()
        for field in ("progress_m", "lateral_error_m", "speed_mps", "requested_mps", "sight_m"):
            for value in (math.nan, math.inf, True, None, "0"):
                a = guard.step(replace(CLEAR, **{field: value}))
                self.assertEqual(a.action, BALANCED_SAFE_HOLD)
                self.assertFalse(a.on_expected_route)
        for changes in [dict(blind=1), dict(keep_out=None), dict(obstacles=(Obstacle(1, 1, -1),)),
                        dict(obstacles=(Obstacle(math.nan, 1, 1),)), dict(obstacles=None),
                        dict(sight_m=-1), dict(speed_mps=-1), dict(requested_mps=-1), dict(progress_m=11)]:
            self.assertFalse(guard.step(replace(CLEAR, **changes)).on_expected_route)
        guard.step(CLEAR)
        self.assertEqual(len(guard.audit), 35)
        self.assertAlmostEqual(guard.observed_lock_ratio, 1 / 35)

    def test_progress_jumps_and_end_of_path(self):
        guard = self.guard()
        guard.step(replace(CLEAR, progress_m=1))
        for progress in (4, 0.9):
            self.assertIn("progress", guard.step(replace(CLEAR, progress_m=progress)).violations)
        self.assertIn("stopping", self.guard().step(replace(CLEAR, progress_m=10)).violations)
        done = self.guard().step(replace(CLEAR, progress_m=10, speed_mps=0))
        self.assertTrue(done.on_expected_route)
        self.assertFalse(done.verified_movement)

    def test_invalid_route_and_settings(self):
        for path in ((), ("S",), ("S", "G"), ("S", "missing")):
            with self.assertRaises(ValueError):
                CorridorGuard(corner(), SOLO.robot, path)
        for fab in (corner(1.4), corner(blocked=True), corner(keep_out=True)):
            with self.assertRaises(ValueError):
                CorridorGuard(fab, SOLO.robot, ("S", "J", "G"))
        for kw in (dict(dt_s=0), dict(brake_mps2=0), dict(reaction_s=-1), dict(e_max=math.nan),
                   dict(blind_limit_mps=True), dict(slew_mps2=1), dict(obstacle_buffer_m=-1)):
            with self.assertRaises(ValueError):
                self.guard(**kw)


if __name__ == "__main__":
    unittest.main()
