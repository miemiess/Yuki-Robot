"""Synthetic scenarios. Run with python -m unittest tests/test_hardware_closed_loop.py -v."""

import math
import statistics
import time
import unittest
from dataclasses import replace

from planner.balance_planner import G
from planner.corridor_guard import BALANCED_SAFE_HOLD
from planner.formation import LAYOUTS
from planner.hardware_dynamics import (
    DRY_EPOXY, WET_EPOXY, SlipDetector, aisle_feasible, corner_limits, effective_clearance,
)
from planner.hosmc_controller import (
    HOSMC, PID, SMC, TORQUE_NM, SuperTwisting, TrayController, TurnScenario, simulate_turn,
)
from planner.sensor_fusion import CorridorEstimator, CorridorScenario, Scan, simulate_corridor


class LimitsTests(unittest.TestCase):
    def test_grip_risk_and_radius(self):
        dry = corner_limits(0.3, DRY_EPOXY, 1.05)
        wet = corner_limits(0.3, WET_EPOXY, 1.05)
        self.assertAlmostEqual(dry.slip_mps**2, 0.65 * G * 0.3)
        self.assertLess(wet.cap_mps, dry.cap_mps)
        self.assertLess(dry.skid_risk, 1)
        self.assertGreater(wet.skid_risk, 1)
        self.assertAlmostEqual(corner_limits(0.3, WET_EPOXY, wet.slip_mps).skid_risk, 1)
        self.assertAlmostEqual(corner_limits(1.2, WET_EPOXY, 2.10).cap_mps, 2 * wet.cap_mps)
        self.assertAlmostEqual(corner_limits(1.2, WET_EPOXY, 2.10).skid_risk, wet.skid_risk)

    def test_tall_load_and_support(self):
        args = dict(radius_m=1, mu=0.65, speed_mps=0, chassis_kg=5, chassis_height_m=0.3,
                    payload_height_m=0.9, support_width_m=0.4)
        empty = corner_limits(**args, payload_kg=0)
        loaded = corner_limits(**args, payload_kg=5)
        self.assertAlmostEqual(loaded.com_height_m, 0.6)
        self.assertAlmostEqual(loaded.cap_mps**2, G * 0.2 / 0.6)
        self.assertEqual(loaded.cap_mps, loaded.rollover_mps)
        self.assertLess(loaded.rollover_mps, empty.rollover_mps)
        self.assertEqual(loaded.slip_mps, empty.slip_mps)
        self.assertGreater(corner_limits(**dict(args, support_width_m=0.8), payload_kg=5).cap_mps,
                           loaded.cap_mps)
        self.assertEqual(loaded.skid_risk, 0)

    def test_clearance_boundary_offset_and_orientation(self):
        robot = LAYOUTS[0].robot
        self.assertAlmostEqual(effective_clearance(0.2, 0.04), 0.32)
        self.assertTrue(aisle_feasible(robot, robot.required_width_m, 0))
        self.assertTrue(aisle_feasible(robot, 1.34, 0.04))
        self.assertFalse(aisle_feasible(robot, 1.339, 0.04))
        self.assertFalse(aisle_feasible(robot, 1.34, 0.04, lateral_m=-0.001))
        self.assertTrue(aisle_feasible(robot, 1.34, 0.04, k=2, lateral_m=0.04))
        self.assertFalse(aisle_feasible(robot, 1.34, 0, heading_rad=math.pi / 4))
        self.assertFalse(aisle_feasible(LAYOUTS[1].robot, 1.34, 0))

    def test_invalid_parameters(self):
        for bad in (True, None, math.nan, math.inf, -1):
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    corner_limits(1, bad, 1)
                with self.assertRaises(ValueError):
                    corner_limits(1, 0.25, 1, payload_kg=bad)
                with self.assertRaises(ValueError):
                    effective_clearance(0.1, bad)
                with self.assertRaises(ValueError):
                    aisle_feasible(LAYOUTS[0].robot, 2, 0, k=bad)
        for key in ("radius_m", "mu", "support_width_m", "chassis_kg"):
            with self.assertRaises(ValueError):
                corner_limits(**dict(dict(radius_m=1, mu=1, speed_mps=1), **{key: 0}))


class SlipTests(unittest.TestCase):
    def test_normal_turn_pivot_and_unobservable_common_spin(self):
        detector = SlipDetector()
        for left, right, gyro in [(5, 10, 0.8), (-5, 5, 1.6), (10, 10, 0), (0, 0, 0.01)]:
            for _ in range(5):
                reading = detector.update(left, right, gyro, 1.1)
                self.assertAlmostEqual(reading.encoder_yaw_rad_s, (right - left) * 0.08 / 0.5)
                self.assertFalse(reading.slip_detected)
                self.assertEqual(reading.recommended_mps, 1.1)
                self.assertEqual(reading.segment_mu, DRY_EPOXY)

    def test_confirm_clear_and_live_derating(self):
        detector = SlipDetector()
        noisy = detector.update(10, 12, 0, 1)
        self.assertFalse(noisy.slip_detected)
        detector.update(10, 10, 0, 1)
        sequence = [detector.update(10, 12, 0, 1) for _ in range(3)]
        self.assertEqual([f.slip_detected for f in sequence], [False, False, True])
        alarm = sequence[-1]
        self.assertAlmostEqual(alarm.slip_ratio, 2 / 12)
        self.assertLess(alarm.segment_mu, DRY_EPOXY)
        self.assertLess(alarm.recommended_mps, 1)
        self.assertLess(detector.update(10, 16, 0, 1).recommended_mps, alarm.recommended_mps)
        self.assertEqual([detector.update(10, 10, 0, 1).slip_detected for _ in range(3)],
                         [True, True, False])

    def test_independent_thresholds_and_crawl_gate(self):
        detector = SlipDetector(confirm_samples=1)
        self.assertTrue(detector.update(2, 2.3, 0, 1).slip_detected)  # ratio only
        self.assertTrue(detector.update(14, 15, 0, 1).slip_detected)  # yaw only
        self.assertFalse(detector.update(0, 0.5, 0, 1).slip_detected)
        self.assertTrue(detector.update(0, 0, 0.12, 0).slip_detected)
        self.assertEqual(detector.update(0, 0, 0, 0).slip_ratio, 0)

    def test_reject_bad_samples(self):
        for kwargs in (dict(wheel_radius_m=0), dict(track_m=-1), dict(confirm_samples=True),
                       dict(confirm_samples=0), dict(min_speed_mps=0)):
            with self.assertRaises(ValueError):
                SlipDetector(**kwargs)
        with self.assertRaises(ValueError):
            SlipDetector().update(0, math.inf, 0, 1)


class TrayTests(unittest.TestCase):
    def test_twisting_sign_integrator_and_saturation(self):
        law = SuperTwisting(1, 2, 0.02, 1)
        self.assertAlmostEqual(law.step(0.25, 0.01), -0.5)
        self.assertAlmostEqual(law.step(0.0, 0.01), -0.02)
        self.assertAlmostEqual(law.step(-0.25, 0.01), 0.48)
        self.assertEqual(law.step(10, 0.01), -1)
        self.assertAlmostEqual(law.v, 0)
        self.assertLess(abs(law.step(0.001, 0.01)), math.sqrt(0.001))
        with self.assertRaises(ValueError):
            law.step(1, 0)

    def test_pid_antiwindup_and_invalid_cases(self):
        pid = TrayController(PID)
        for _ in range(50):
            self.assertEqual(pid.step(0.2, 0, 0.005), -TORQUE_NM)
        self.assertEqual(pid.step(0, 0, 0.005), 0)
        self.assertLess(pid.step(0, 0.1, 0.005), 0)
        with self.assertRaises(ValueError):
            simulate_turn("unknown")
        for kwargs in (dict(dt_s=0), dict(loaded_kg=0.6), dict(wet_mu=math.nan), dict(dt_s=1)):
            with self.assertRaises(ValueError):
                TurnScenario(**kwargs)

    def test_disturbances_and_actual_torque_metrics(self):
        run = simulate_turn(HOSMC)
        self.assertEqual(run, simulate_turn(HOSMC))
        samples = run.frames
        self.assertEqual({f.payload_kg for f in samples}, {0, 0.5})
        self.assertEqual({f.mu for f in samples}, {WET_EPOXY, DRY_EPOXY})
        self.assertTrue(any(f.skid for f in samples))
        self.assertFalse(any(f.skid for f in simulate_turn(HOSMC, TurnScenario(wet_mu=0.65)).frames))
        self.assertTrue(all(abs(f.force_n) <= (13 + f.payload_kg) * f.mu * G + 1e-9 for f in samples))
        self.assertTrue(all(abs(f.torque_nm) <= TORQUE_NM and abs(f.target_nm) <= TORQUE_NM
                            for f in samples))
        torque = [0.0] + [f.torque_nm for f in samples]
        self.assertAlmostEqual(run.tv_nm, sum(abs(a - b) for a, b in zip(torque, torque[1:])))
        angles = [abs(math.degrees(f.roll_rad)) for f in samples]
        self.assertAlmostEqual(run.steady_mae_deg, statistics.mean(angles[-200:]))
        self.assertAlmostEqual(run.peak_deg, max(angles))
        self.assertAlmostEqual(run.max_lateral_m, max(abs(f.lateral_m) for f in samples))
        last = max(i for i, x in enumerate(angles) if x > 0.03)
        self.assertAlmostEqual(run.recovery_s, samples[last + 1].time_s - 1.85)

    def test_comparison_in_both_directions_and_below_grip(self):
        for scenario in (TurnScenario(), TurnScenario(turn_mps2=-2.6, seed=67),
                         TurnScenario(turn_mps2=1.5)):
            with self.subTest(case=scenario):
                pid, smc, hosmc = [simulate_turn(mode, scenario) for mode in (PID, SMC, HOSMC)]
                def disturbances(r):
                    return [(f.time_s, f.reference_mps2, f.mu, f.payload_kg) for f in r.frames]
                self.assertEqual(disturbances(pid), disturbances(smc))
                self.assertEqual(disturbances(smc), disturbances(hosmc))
                for r in (pid, smc, hosmc):
                    self.assertLess(r.steady_mae_deg, 0.01)
                    self.assertLess(r.peak_deg, 0.5)
                    self.assertLess(r.max_lateral_m, 0.05)
                    self.assertLess(r.recovery_s, 1.2)
                self.assertLess(hosmc.tv_nm, 0.6 * smc.tv_nm)
                self.assertLess(hosmc.peak_deg, 0.5 * pid.peak_deg)
                self.assertLess(pid.tv_nm, hosmc.tv_nm)


class EstimatorTests(unittest.TestCase):
    def test_travel_slip_and_cross_covariance(self):
        stationary, rolling, slipping = [CorridorEstimator() for _ in range(3)]
        for _ in range(100):
            stationary.predict(0, 0, 0, 0.01)
            rolling.predict(1, 0, 0, 0.01)
            slipping.predict(1, 0.3, 0, 0.01, 0.15)
        self.assertAlmostEqual(slipping.pose.heading_rad, 0)
        self.assertAlmostEqual(rolling.pose.progress_m, 1)
        self.assertGreater(rolling.covariance.yh, 0)
        for a, b in ((stationary, rolling), (rolling, slipping)):
            self.assertLess(a.covariance.yy, b.covariance.yy)
            self.assertLess(a.covariance.hh, b.covariance.hh)

    def test_known_diagonal_gain_and_cross_correction(self):
        estimator = CorridorEstimator(0.01, 0.02)
        estimator.correct(Scan(0.04, 0.03, 0.01, 0.01))
        self.assertAlmostEqual(estimator.pose.lateral_m, 0.02)
        self.assertAlmostEqual(estimator.pose.heading_rad, 0.024)
        self.assertAlmostEqual(estimator.covariance.yy, 0.00005)
        self.assertAlmostEqual(estimator.covariance.hh, 0.00008)
        estimator.predict(0.5, 0.2, 0.1, 1)
        self.assertAlmostEqual(estimator.pose.heading_rad, 0.144)
        before = estimator.pose
        estimator.correct(Scan(0, before.heading_rad))
        self.assertLess(estimator.pose.heading_rad, before.heading_rad)
        self.assertEqual(estimator.pose.progress_m, before.progress_m)

    def test_invalid_noise_and_steps(self):
        estimator = CorridorEstimator()
        with self.assertRaises(ValueError):
            estimator.correct(Scan(0, 0, sigma_m=0))
        with self.assertRaises(ValueError):
            estimator.predict(1, 0, math.nan, 0.01)
        with self.assertRaises(ValueError):
            estimator.predict(1, 0, None, -0.01)
        self.assertEqual(estimator.pose.progress_m, 0)


class FeedbackTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.uncorrected = simulate_corridor(False)
        cls.fused = simulate_corridor(True)

    def test_actual_drift_vs_estimated_route_all_samples(self):
        base, fused = self.uncorrected, self.fused
        for run in (base, fused):
            self.assertEqual(len(run.frames), 1000)
            self.assertEqual(run.true_count, sum(f.true_fit and f.actual.on_expected_route
                                                  for f in run.frames))
            self.assertEqual(run.estimated_count, sum(f.estimated_fit and f.observed.on_expected_route
                                                       for f in run.frames))
            self.assertTrue(all(f.observed.verified_movement for f in run.frames))
            self.assertGreater(run.frames[-1].truth.progress_m, 8)
        self.assertEqual([f.wheel_loss for f in base.frames], [f.wheel_loss for f in fused.frames])
        self.assertEqual(base.estimated_ratio, 1)
        self.assertLess(base.true_ratio, 0.6)
        self.assertGreater(base.max_true_m, 0.1)
        self.assertTrue(any("lateral" in f.actual.violations for f in base.frames))
        self.assertLess(base.max_estimated_m, 0.01)
        self.assertEqual(fused.true_ratio, 1)
        self.assertEqual(fused.estimated_ratio, 1)
        self.assertLess(fused.max_true_m, 0.02)
        self.assertGreater(fused.max_true_m, 0)
        self.assertGreater(base.max_sigma_m, fused.max_sigma_m)

    def test_scan_schedule_and_kalman_contraction(self):
        self.assertEqual(self.uncorrected.corrections, 0)
        self.assertEqual(self.fused.corrections, 50)
        for i, f in enumerate(self.fused.frames, start=1):
            self.assertEqual(f.scan is not None, i % 20 == 0)
            self.assertAlmostEqual(f.clearance_m, 0.2 + 3 * f.posterior.sigma_m)
            p = f.posterior
            self.assertGreater(p.yy * p.hh - p.yh**2, 0)
            if f.scan:
                self.assertLess(p.yy, f.prior.yy)
                self.assertLess(p.hh, f.prior.hh)
                self.assertNotEqual(f.estimate, f.predicted)
                self.assertNotEqual(f.estimate, f.truth)
            else:
                self.assertEqual(p, f.prior)
                self.assertEqual(f.estimate, f.predicted)

    def test_detector_latency_speed_cap_and_finite_braking(self):
        self.assertIsNone(self.uncorrected.detection_ms)
        alarms = [f for f in self.fused.frames if f.alarm.slip_detected]
        first = alarms[0]
        self.assertAlmostEqual(self.fused.detection_ms, 1000 * (first.time_s - 3))
        self.assertLess(self.fused.detection_ms, 100)
        self.assertGreater(self.fused.detection_ms, 20)
        self.assertGreater(first.true_speed_mps, first.observed.command_mps)
        self.assertLess(min(f.true_speed_mps for f in alarms), 0.85)
        self.assertGreater(self.fused.frames[-1].true_speed_mps, 1)
        self.assertTrue(all(f.limits.skid_risk > 1 and f.alarm.segment_mu <= WET_EPOXY
                            and f.observed.command_mps <= min(f.limits.cap_mps, f.alarm.recommended_mps)
                            for f in alarms))

    def test_no_slip_counterfactual_and_no_truth_feedback(self):
        clean = CorridorScenario(wheel_loss=0)
        pure = simulate_corridor(False, clean)
        self.assertEqual(pure.true_ratio, 1)
        # The wheel-only observer cannot sense lost contact. Changing contact
        # changes the physical trajectory but leaves every wheel command intact.
        for a, b in zip(pure.frames, self.uncorrected.frames):
            self.assertEqual(a.observed, b.observed)
            self.assertEqual(a.yaw_command_rad_s, b.yaw_command_rad_s)
        self.assertIsNone(simulate_corridor(True, clean).detection_ms)
        for seed in (3, 99):
            self.assertEqual(simulate_corridor(True, replace(clean, seed=seed, wheel_loss=0.14)).true_ratio, 1)

    def test_inflated_clearance_can_prevent_departure(self):
        run = simulate_corridor(False, CorridorScenario(frames=100, aisle_m=1.11))
        self.assertEqual(len(run.frames), 100)
        self.assertEqual(run.true_count, 100)
        self.assertEqual(run.estimated_count, 0)
        self.assertTrue(all(f.observed.action == BALANCED_SAFE_HOLD and f.true_speed_mps == 0
                            for f in run.frames))

    def test_repeatable_and_invalid_scenarios(self):
        self.assertEqual(simulate_corridor(True), self.fused)
        for kwargs in (dict(scan_every=0), dict(wheel_loss=1), dict(frames=False),
                       dict(dt_s=math.nan), dict(cruise_mps=2)):
            with self.assertRaises(ValueError):
                CorridorScenario(**kwargs)
        with self.assertRaises(ValueError):
            simulate_corridor(True, CorridorScenario(aisle_m=1))


class TimingTests(unittest.TestCase):
    def test_microbenchmark(self):
        """Median of five warm full simulations, amortized over all frames.

        Includes initialization, plant, noisy observations, controller, frame
        storage and summary construction. Corridor runs also build a map,
        solve a route and run both guards. No scheduler deadline is asserted.
        """
        repeats = 5
        for label, fn, arg in ((PID, simulate_turn, PID), (SMC, simulate_turn, SMC),
                               (HOSMC, simulate_turn, HOSMC), ("wheels", simulate_corridor, False),
                               ("fused", simulate_corridor, True)):
            count = len(fn(arg).frames)
            timings = []
            for _ in range(repeats):
                start = time.perf_counter_ns()
                run = fn(arg)
                timings.append(time.perf_counter_ns() - start)
                self.assertEqual(len(run.frames), count)
                del run
            median = statistics.median(timings)
            print(f"{label} {repeats} x {count} frames, median {median / 1e6:.3f} ms/run, "
                  f"{median / count / 1e3:.3f} us/frame")


if __name__ == "__main__":
    unittest.main()
