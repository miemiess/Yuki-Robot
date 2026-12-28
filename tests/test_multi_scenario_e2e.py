"""Coupled dispatch and execution with matched, seeded corridor dynamics."""

import math
import random
import unittest
from dataclasses import dataclass

from benchmarks.benchmark_speed_ace import corridor_fab
from planner.algorithms import make_planner
from planner.balance_planner import FASTEST
from planner.corridor_guard import REROUTE_VERIFIED_CORRIDOR, Obstacle
from planner.coupled_pipeline import CoupledPipeline, Intrusion, Observation
from planner.decision import CONTINUE, DETOUR, SAFE_HOLD, WAIT
from planner.formation import LAYOUTS, Payload, select_formation
from planner.graph import PlanningGraph
from planner.hardware_dynamics import DRY_EPOXY, SlipDetector, corner_limits
from planner.hosmc_controller import SuperTwisting
from planner.models import Edge, FabMap, Node
from planner.risk_decision import ClearingTime, RiskDecision
from planner.sensor_fusion import CorridorScenario, Pose, Scan


def factory(name, points, links):
    return FabMap(name, {k: Node(k, *xy) for k, xy in points.items()}, tuple(
        Edge(u, v, math.dist(points[u], points[v]), width, 1.2) for u, v, width in links
    ))


def aisles(width=2.4):
    return factory("loading bays", {"S": (0, 0), "M": (5, 0), "G": (10, 0), "D": (0, 4), "E": (10, 4)},
                   (("S", "M", width), ("M", "G", width), ("S", "D", 2.4), ("D", "E", 2.4), ("E", "G", 2.4)))


def intrusion(seconds=None, x=3, y=0):
    clearing = None if seconds is None else ClearingTime(seconds, seconds, seconds)
    return Intrusion(Obstacle(x, y, 0.25), clearing)


@dataclass(frozen=True)
class SlipFrame:
    loss: float
    true_locked: bool
    estimated_locked: bool
    truth: Pose
    estimated: Pose
    sigma_m: float
    command_mps: float
    true_speed_mps: float
    alarm: bool
    has_scan: bool
    noise: tuple[float, ...]


def _lock(pose, robot, length, aisle, sigma, speed, dt):
    """Independent lock audit on a level, straight, virtual-wall strip."""
    side = robot.clearance_m + 3 * sigma
    span = (abs(math.cos(pose.heading_rad)) * (robot.width_m + 2 * side)
            + abs(math.sin(pose.heading_rad)) * (robot.length_m + 2 * side))
    stopping = speed * (0.15 + dt) + speed * speed / 1.6
    return (0 <= pose.progress_m <= length and abs(pose.lateral_m) <= 0.10
            and span / 2 + abs(pose.lateral_m) <= aisle / 2
            and 0 <= speed <= robot.max_speed_mps and stopping <= min(4.0, length - pose.progress_m))


def slip_trial(fused, scenario=CorridorScenario()):
    """Same plant, disturbance and draws. Observations alone differ by policy."""
    dt = scenario.dt_s
    length = max(16.0, scenario.frames * dt * 1.2 + 4)
    team = LAYOUTS[0]
    robot = team.robot
    fab = factory("virtual strip", {"S": (0, 0), "G": (length, 0)}, (("S", "G", scenario.aisle_m),))
    pipeline = CoupledPipeline(fab, team, "G", dt_s=dt, payload_kg=0.5)
    command = pipeline.dispatch("S", Observation(sight_m=4.0)).command_mps
    detector = SlipDetector()
    steering = SuperTwisting(1.6, 1.8, 0.012, 0.85)
    rng = random.Random(scenario.seed)
    yaw_command = rim_speed = rim_yaw = 0.0
    truth = Pose()
    frames = []
    for i in range(scenario.frames):
        rim_speed += max(-0.8 * dt, min(command - rim_speed, 0.45 * dt))
        rim_yaw += (1 - math.exp(-dt / 0.06)) * (yaw_command - rim_yaw)
        left = rim_speed - rim_yaw * detector.track / 2
        right = rim_speed + rim_yaw * detector.track / 2
        mid = (i + 0.5) * dt
        loss = scenario.wheel_loss * max(0.0, min(1.0, (mid - 3) / 0.1, (4.5 - mid) / 0.1))
        right_ground = right * (1 - loss)
        actual_speed = (left + right_ground) / 2
        actual_yaw = (right_ground - left) / detector.track
        # Independent midpoint integration of the actual contact speeds.
        direction = truth.heading_rad + actual_yaw * dt / 2
        truth = Pose(truth.progress_m + actual_speed * dt * math.cos(direction),
                     truth.lateral_m + actual_speed * dt * math.sin(direction),
                     truth.heading_rad + actual_yaw * dt)
        left_noise, right_noise, gyro_noise = rng.gauss(0, 0.001), rng.gauss(0, 0.001), rng.gauss(0, 0.003)
        wl = (left + left_noise) / detector.radius
        wr = (right + right_noise) / detector.radius
        gyro = actual_yaw + 0.001 + gyro_noise
        scan = None
        noise = (left_noise, right_noise, gyro_noise)
        if (i + 1) % scenario.scan_every == 0:
            y_noise, h_noise = rng.gauss(0, 0.006), rng.gauss(0, 0.004)
            noise += (y_noise, h_noise)
            if fused:
                scan = Scan(truth.lateral_m + y_noise, truth.heading_rad + h_noise)
        request, mu, ratio = scenario.cruise_mps, DRY_EPOXY, 0.0
        alarm = detector.update(wl, wr, gyro, request) if fused else None
        detected = bool(alarm and alarm.slip_detected)
        if alarm and detected:
            request, mu, ratio = alarm.recommended_mps, alarm.segment_mu, alarm.slip_ratio
        encoder_speed = (wl + wr) * detector.radius / 2
        encoder_yaw = (wr - wl) * detector.radius / detector.track
        pipeline.update_localization(encoder_speed, encoder_yaw, gyro if fused else None, slip_ratio=ratio, scan=scan)
        estimate = pipeline.estimator.pose
        sigma = pipeline.estimator.covariance.sigma_m
        cap = corner_limits(scenario.reserve_radius_m, mu, request).cap_mps
        tick = pipeline.follow(Observation(speed_mps=max(0.0, encoder_speed), sight_m=4.0), cruise_mps=min(request, cap))
        command = tick.command_mps
        yaw_command = (steering.step(estimate.heading_rad + 2 * estimate.lateral_m, dt,
                                     -2 * encoder_speed * math.sin(estimate.heading_rad)) if command else 0.0)
        true_lock = _lock(truth, robot, length, scenario.aisle_m, 0.0, actual_speed, dt)
        est_lock = _lock(estimate, robot, length, scenario.aisle_m, sigma, max(0.0, encoder_speed), dt)
        frames.append(SlipFrame(loss, true_lock, est_lock, truth, estimate, sigma, command, actual_speed,
                                detected, scan is not None, noise))
    return frames


class MultiScenarioTests(unittest.TestCase):
    def test_1x1_narrow_aisle_uses_padded_footprint(self):
        fab = factory("narrow", {"S": (0, 0), "G": (5, 0)}, (("S", "G", 1.14),))
        small = CoupledPipeline(fab, LAYOUTS[0], "G")
        result = small.dispatch("S")
        self.assertEqual((result.action, result.route.path), (CONTINUE, ("S", "G")))
        self.assertGreater(result.command_mps, 0)
        self.assertAlmostEqual(result.clearance_m, 0.209)
        self.assertEqual(CoupledPipeline(fab, LAYOUTS[1], "G").dispatch("S").action, SAFE_HOLD)

    def test_1x2_pallet_balance_changes_route_eta_and_execution(self):
        points = {"S": (0, 0), "A": (3, 0), "B": (3, 2), "C": (9, 2), "D": (9, 0),
                  "U": (6, -8.6), "G": (12, 0)}
        fab = factory("pallet", points, tuple((*link, 3.8) for link in (
            ("S", "A"), ("A", "B"), ("B", "C"), ("C", "D"), ("D", "G"), ("S", "U"), ("U", "G"))))
        team = LAYOUTS[1]
        fast = CoupledPipeline(fab, team, "G", mode=FASTEST, payload_kg=2.7)
        balanced = CoupledPipeline(fab, team, "G", payload_kg=2.7)
        unweighted = CoupledPipeline(fab, team, "G", w_b=0.0, payload_kg=2.7).dispatch("S").route
        fast_dispatch, balanced_dispatch = fast.dispatch("S"), balanced.dispatch("S")
        fast_plan, balanced_plan = fast_dispatch.route, balanced_dispatch.route
        self.assertEqual(fast_plan.path, ("S", "A", "B", "C", "D", "G"))
        self.assertEqual(unweighted.path, fast_plan.path)
        self.assertEqual(balanced_plan.path, ("S", "U", "G"))
        self.assertLess(balanced_plan.balance_cost, unweighted.balance_cost)
        self.assertLess(balanced_plan.peak_tilt_deg, fast_plan.peak_tilt_deg / 2)
        self.assertLess(balanced_plan.peak_lateral_mps2, fast_plan.peak_lateral_mps2)
        self.assertGreater(balanced_dispatch.eta_s, fast_dispatch.eta_s)
        self.assertEqual(balanced_dispatch.eta_s, sum(leg.time_s for leg in balanced_plan.legs))
        self.assertAlmostEqual(fast.follow(Observation(), progress_m=0).command_mps, 0.08)
        self.assertAlmostEqual(balanced.follow(Observation(), progress_m=0).command_mps, 0.045)
        self.assertGreater(balanced.com_height_m, 0.24)
        # Advance the same returned command through a slew-limited plant to
        # approach the actual selected turn, then inject measured overspeed.
        first = balanced_plan.legs[0]
        speed = progress = 0.0
        for _ in range(200):
            tick = balanced.follow(Observation(speed_mps=speed), progress_m=progress)
            self.assertTrue(tick.audit.on_expected_route)
            speed += max(-0.8 * balanced.dt_s, min(tick.command_mps - speed, 0.45 * balanced.dt_s))
            progress += speed * balanced.dt_s
            if progress >= first.distance_m - 0.10:
                break
        self.assertGreaterEqual(progress, first.distance_m - 0.10)
        self.assertLess(speed, first.peak_mps / 2)
        emergency = balanced.follow(Observation(speed_mps=first.peak_mps), progress_m=progress)
        self.assertEqual(emergency.command_mps, 0.0)
        self.assertIn("balance_approach", emergency.audit.violations)

    def test_2x2_heavy_requires_clearance_capacity_and_swept_turn(self):
        fab = factory("matrix staging", {"S": (0, 0), "G": (6, 0), "N": (0, 5), "P": (6, 5),
                                         "T": (0, -2), "U": (6, -2)},
                      (("S", "G", 2.35), ("S", "N", 3.9), ("N", "P", 3.9), ("P", "G", 3.9),
                       ("S", "T", 3.1), ("T", "U", 3.1), ("U", "G", 3.1)))
        payload = Payload(4.8, 1.8, 2.0, 4)
        self.assertFalse(select_formation(fab, "S", "G", payload, available_vehicles=2).feasible)
        team = select_formation(fab, "S", "G", payload).formation
        self.assertEqual(team.layout, "2x2")
        result = CoupledPipeline(fab, team, "G", payload_kg=payload.mass_kg).dispatch("S")
        self.assertEqual(result.route.path, ("S", "N", "P", "G"))
        self.assertAlmostEqual(result.route.distance_m, 16)
        self.assertLessEqual(result.route.peak_lateral_mps2, 0.175 + 1e-12)

    def test_guard_intrusion_wait_detour_and_tolerant_equality(self):
        pipe = CoupledPipeline(aisles(), LAYOUTS[0], "G")
        initial = pipe.dispatch("S")
        detour = pipe.dispatch("S", Observation(intrusions=(intrusion(),)))
        threshold = detour.eta_s - initial.eta_s
        self.assertEqual(initial.route.path, ("S", "M", "G"))
        self.assertEqual(detour.route.path, ("S", "D", "E", "G"))
        self.assertGreater(threshold, 0.0)
        for delta, action in ((-1e-6, WAIT), (0, WAIT), (5e-10, WAIT), (1e-6, DETOUR)):
            with self.subTest(delta=delta):
                seconds = threshold + delta
                result = pipe.dispatch("S", Observation(intrusions=(intrusion(seconds),)))
                self.assertIsInstance(result.candidate_decision, RiskDecision)
                self.assertEqual((result.action, result.affected_edges), (action, (0,)))
                self.assertIsNotNone(result.audit.obstacle_m)
                if action == WAIT:
                    self.assertEqual(result.route.path, initial.route.path)
                    self.assertAlmostEqual(result.eta_s, initial.eta_s + seconds)
                    self.assertEqual(result.command_mps, 0)
                    self.assertEqual(pipe.follow(Observation()).command_mps, 0)
                else:
                    self.assertEqual(result.route.path, detour.route.path)
                    self.assertEqual(result.audit.action, REROUTE_VERIFIED_CORRIDOR)
                    self.assertEqual(result.audit.path, result.route.path)
                    self.assertGreater(result.command_mps, 0)
                    self.assertEqual(pipe.follow(Observation()).leg.v, "D")
        cleared = pipe.dispatch("S")
        self.assertEqual(cleared.route.path, initial.route.path)
        off_route = pipe.dispatch("S", Observation(intrusions=(intrusion(x=5, y=4),)))
        self.assertEqual((off_route.action, off_route.affected_edges), (CONTINUE, (3,)))

    def test_deadlock_safe_emergency_stop_and_reacquisition(self):
        pipe = CoupledPipeline(aisles(), LAYOUTS[0], "G")
        self.assertGreater(pipe.dispatch("S").command_mps, 0)
        close = Observation(speed_mps=0.04, intrusions=(intrusion(x=0.2),))
        braking = pipe.follow(close, progress_m=0.004)
        self.assertEqual(braking.command_mps, 0.0)
        self.assertIn("intrusion", braking.audit.violations)
        blocked = Observation(intrusions=(intrusion(), intrusion(x=5, y=4)))
        hold = pipe.dispatch("S", blocked)
        self.assertEqual((hold.action, hold.affected_edges, hold.command_mps), (SAFE_HOLD, (0, 3), 0.0))
        self.assertIsNone(hold.route)
        self.assertEqual(hold.eta_s, math.inf)
        self.assertEqual(pipe.follow(Observation()).command_mps, 0)
        self.assertEqual(pipe.dispatch("S", Observation(intrusions=(intrusion(),))).action, DETOUR)

    def test_uncertainty_closes_all_candidates_then_scan_reopens(self):
        fab = aisles(1.13)
        pipe = CoupledPipeline(fab, LAYOUTS[0], "G")
        first = pipe.dispatch("S")
        self.assertEqual(first.route.path, ("S", "M", "G"))
        for _ in range(20):
            pipe.update_localization(1.0, 0.0)
        self.assertEqual(pipe.follow(Observation(), progress_m=0.0).command_mps, 0.0)
        wide = pipe.dispatch("S")
        self.assertEqual(wide.route.path, ("S", "D", "E", "G"))
        self.assertGreater(wide.sigma_m, first.sigma_m)
        both = pipe.dispatch("S", Observation(intrusions=(intrusion(x=5, y=4),)))
        self.assertEqual(both.action, SAFE_HOLD)
        self.assertIsNone(both.route)
        other = CoupledPipeline(fab, LAYOUTS[0], "G").dispatch("S")
        self.assertEqual(other.route.path, first.route.path)
        self.assertEqual(other.clearance_m, first.clearance_m)
        pipe.update_localization(0.0, 0.0, scan=Scan(0.0, 0.0, 0.001, 0.001))
        corrected = pipe.dispatch("S", Observation(intrusions=(intrusion(x=5, y=4),)))
        self.assertEqual(corrected.route.path, first.route.path)
        self.assertLess(corrected.sigma_m, wide.sigma_m)
        self.assertAlmostEqual(corrected.clearance_m, 0.2 + 3 * corrected.sigma_m)

    def test_replan_keeps_incoming_turn_restriction(self):
        fab = factory("heading constrained", {"P": (-2, 0), "S": (0, 0), "G": (0, 3), "A": (4, 0), "B": (4, 3)},
                      (("P", "S", 1.3), ("S", "G", 2.0), ("S", "A", 2.0), ("A", "B", 2.0), ("B", "G", 2.0)))
        pipe = CoupledPipeline(fab, LAYOUTS[0], "G")
        self.assertEqual(pipe.dispatch("S").route.path, ("S", "G"))
        self.assertEqual(pipe.dispatch("S", arrived_from="P").route.path, ("S", "A", "B", "G"))

    def test_wet_slip_independent_all_frame_audit(self):
        scenario = CorridorScenario()
        wheels, fused = slip_trial(False, scenario), slip_trial(True, scenario)
        self.assertEqual(len(wheels), len(fused))
        self.assertEqual(len(fused), 1000)
        self.assertEqual([(f.loss, f.noise) for f in wheels], [(f.loss, f.noise) for f in fused])
        self.assertEqual(max(f.loss for f in fused), 0.14)
        self.assertEqual(sum(f.has_scan for f in fused), 50)
        self.assertEqual(sum(f.has_scan for f in wheels), 0)
        self.assertEqual(sum(f.estimated_locked for f in wheels), 1000)
        self.assertLess(sum(f.true_locked for f in wheels), 600)
        self.assertEqual(sum(f.true_locked for f in fused), 1000)
        self.assertEqual(sum(f.estimated_locked for f in fused), 1000)
        self.assertGreater(max(abs(f.truth.lateral_m) for f in wheels), 0.1)
        self.assertLess(max(abs(f.truth.lateral_m) for f in fused), 0.02)
        self.assertGreater(fused[-1].truth.progress_m, 8)
        onset = next(i for i, f in enumerate(fused) if f.loss)
        confirmed = next(i for i, f in enumerate(fused) if f.alarm)
        self.assertGreater((confirmed - onset + 1) * scenario.dt_s, 0.02)
        self.assertLess((confirmed - onset + 1) * scenario.dt_s, 0.1)
        self.assertLess(fused[confirmed].command_mps, fused[confirmed].true_speed_mps)
        # No contact truth feeds the wheel-only controller. Disabling slip
        # changes the audited trajectory while leaving its commands identical.
        dry = slip_trial(False, CorridorScenario(wheel_loss=0.0))
        self.assertEqual([f.command_mps for f in dry], [f.command_mps for f in wheels])
        self.assertTrue(all(f.true_locked for f in dry))

    def test_large_corridor_alt_zero_error_and_adaptive_chosen(self):
        graph = PlanningGraph(corridor_fab(8, 10, 2027, "fab e2e"), LAYOUTS[0].robot)
        start, goal = "J0_0", "J6_8"
        found = make_planner("auto", graph, start, goal)
        initial = found.plan()
        self.assertEqual(initial.algorithm, "corridor_alt")
        self.assertEqual(initial.travel_time_s, make_planner("dijkstra", graph, start, goal).plan().travel_time_s)
        previous, at, next_node = initial.path[:3]
        changed = graph.block(at, next_node)
        plan = found.replan([changed], at, previous)
        expected = make_planner("dijkstra", graph, at, goal, previous).plan()
        self.assertEqual(plan.travel_time_s, expected.travel_time_s)
        self.assertEqual(graph.validator.check_path(plan.path, previous, {changed}), [])
        limited = PlanningGraph(aisles(), LAYOUTS[0].robot)
        self.assertEqual(make_planner("auto", limited, "S", "G").plan().algorithm, "astar")


if __name__ == "__main__":
    unittest.main()
