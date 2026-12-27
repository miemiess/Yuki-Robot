"""Reproducible straight-aisle closed loop with simulated corridor alignment.

Wheel spin is a prescribed transient loss of right contact speed on a wet
strip. The encoders see rim speed while the body follows the ground speeds.
This is a kinematic slip model, not a tire identification experiment. Scan
matching to parallel walls observes lateral displacement and heading, not
longitudinal position. All runs share the same steering law, map, noise
streams and timed surface exposure. Only the observation policy changes.
Real deployment needs measured slip curves, gyro bias, timing, scan residual
statistics and covariance consistency checks, including outliers and outages.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass

from .balance_planner import BalancePlanner
from .corridor_guard import Audit, CorridorGuard, Frame
from .formation import LAYOUTS
from .hardware_dynamics import (
    DRY_EPOXY, WET_EPOXY, CornerLimits, SlipDetector, SlipReading, _validate,
    aisle_feasible, corner_limits, effective_clearance,
)
from .hosmc_controller import SuperTwisting
from .models import Edge, FabMap, Node


@dataclass(frozen=True)
class Pose:
    progress_m: float = 0.0
    lateral_m: float = 0.0
    heading_rad: float = 0.0

    def advance(self, distance_m: float, turn_rad: float) -> Pose:
        mid = self.heading_rad + turn_rad / 2
        return Pose(self.progress_m + distance_m * math.cos(mid),
                    self.lateral_m + distance_m * math.sin(mid), self.heading_rad + turn_rad)


@dataclass(frozen=True)
class Covariance:
    """Symmetric covariance of (lateral metres, heading radians)."""

    yy: float
    yh: float
    hh: float

    @property
    def sigma_m(self) -> float:
        return math.sqrt(self.yy)


@dataclass(frozen=True)
class Scan:
    lateral_m: float
    heading_rad: float
    sigma_m: float = 0.006
    sigma_rad: float = 0.004


class CorridorEstimator:
    """Local two-state EKF. Small unwrapped heading errors about one chord.

    Progress uses odometry only. Prediction blends independent yaw rates,
    dropping encoder yaw during detected slip. Q models random walk per
    second and per metre, with extra drift proportional to slip severity.
    Standard deviations below are synthetic calibration parameters.
    """

    def __init__(self, sigma_m: float = 0.003, sigma_rad: float = 0.002):
        _validate(positive=(sigma_m, sigma_rad))
        self.pose = Pose()
        self.covariance = Covariance(sigma_m**2, 0.0, sigma_rad**2)

    def predict(self, speed_mps: float, wheel_yaw_rad_s: float, gyro_rad_s: float | None,
                dt_s: float, slip_ratio: float = 0.0) -> None:
        _validate(positive=(dt_s,), signed=(speed_mps, wheel_yaw_rad_s),
                  nonnegative=(slip_ratio,))
        yaw = wheel_yaw_rad_s
        if gyro_rad_s is not None:
            _validate(signed=(gyro_rad_s,))
            yaw = gyro_rad_s if slip_ratio else 0.8 * gyro_rad_s + 0.2 * yaw
        distance, turn = speed_mps * dt_s, yaw * dt_s
        jac = distance * math.cos(self.pose.heading_rad + turn / 2)
        self.pose = self.pose.advance(distance, turn)
        p = self.covariance
        # F = [[1, jac], [0, 1]]. Independent lateral diffusion plus
        # integrated angular noise at the midpoint of this interval.
        qy = 0.0003**2 * dt_s + abs(distance) * (0.0015**2 + (0.08 * slip_ratio)**2)
        qh = 0.0005**2 * dt_s + abs(distance) * (0.0015**2 + (0.06 * slip_ratio)**2)
        self.covariance = Covariance(
            p.yy + 2 * jac * p.yh + jac**2 * (p.hh + qh / 4) + qy,
            p.yh + jac * (p.hh + qh / 2), p.hh + qh,
        )

    def correct(self, scan: Scan) -> None:
        """Two scalar Kalman updates, equivalent to a diagonal scan R.

        Each uses K = P h / (h' P h + R) and P <- P - K h' P.
        Compute the directly observed variance as Pii R / S for precision.
        """
        _validate(positive=(scan.sigma_m, scan.sigma_rad), signed=(scan.lateral_m, scan.heading_rad))
        p = self.covariance
        y, h = self.pose.lateral_m, self.pose.heading_rad
        r = scan.sigma_m**2
        s = p.yy + r
        innovation = scan.lateral_m - y
        y += p.yy / s * innovation
        h += p.yh / s * innovation
        p = Covariance(p.yy * r / s, p.yh * r / s, p.hh - p.yh**2 / s)
        r = scan.sigma_rad**2
        s = p.hh + r
        innovation = scan.heading_rad - h
        y += p.yh / s * innovation
        h += p.hh / s * innovation
        self.covariance = Covariance(p.yy - p.yh**2 / s, p.yh * r / s, p.hh * r / s)
        self.pose = Pose(self.pose.progress_m, y, h)


@dataclass(frozen=True)
class CorridorScenario:
    """100 Hz feedback, 5 Hz matching. Timed patch starts at 3 s.

    Fractional wheel loss is ramped over 0.1 s at either end of the patch.
    The 0.30 m design radius reserves grip for a tight avoidance maneuver.
    The route itself is straight. No obstacles, delays or packet loss.
    """

    seed: int = 23
    frames: int = 1000
    dt_s: float = 0.01
    scan_every: int = 20
    wheel_loss: float = 0.14
    aisle_m: float = 1.40
    cruise_mps: float = 1.05
    reserve_radius_m: float = 0.30

    def __post_init__(self):
        for n in (self.frames, self.scan_every):
            if type(n) is not int or n < 1:
                raise ValueError("positive integer sample counts required")
        _validate(positive=(self.dt_s, self.aisle_m, self.cruise_mps, self.reserve_radius_m),
                  nonnegative=(self.wheel_loss,))
        if (type(self.seed) is not int or self.dt_s > 0.02 or self.wheel_loss >= 1
                or self.cruise_mps > LAYOUTS[0].robot.max_speed_mps):
            raise ValueError("invalid seed, sample interval, slip fraction or cruise speed")


@dataclass(frozen=True)
class CorridorFrame:
    """Interval-end measurements and audits. Commands apply NEXT interval."""

    time_s: float
    truth: Pose
    estimate: Pose
    true_speed_mps: float
    wheel_loss: float
    left_rad_s: float
    right_rad_s: float
    gyro_rad_s: float
    alarm: SlipReading | None
    predicted: Pose
    prior: Covariance
    scan: Scan | None
    posterior: Covariance
    clearance_m: float
    limits: CornerLimits
    observed: Audit
    actual: Audit
    estimated_fit: bool
    true_fit: bool
    yaw_command_rad_s: float

    @property
    def true_on_route(self) -> bool:
        return self.true_fit and self.actual.on_expected_route

    @property
    def estimated_on_route(self) -> bool:
        return self.estimated_fit and self.observed.on_expected_route


@dataclass(frozen=True)
class CorridorRun:
    scenario: CorridorScenario
    fused: bool
    frames: tuple[CorridorFrame, ...]

    @property
    def true_count(self) -> int:
        return sum(f.true_on_route for f in self.frames)

    @property
    def estimated_count(self) -> int:
        return sum(f.estimated_on_route for f in self.frames)

    @property
    def true_ratio(self) -> float:
        return self.true_count / len(self.frames)

    @property
    def estimated_ratio(self) -> float:
        return self.estimated_count / len(self.frames)

    @property
    def corrections(self) -> int:
        return sum(f.scan is not None for f in self.frames)

    @property
    def detection_ms(self) -> float | None:
        """Simulated latency from physical loss onset to first confirmed alarm."""
        onset = next((f.time_s - self.scenario.dt_s for f in self.frames if f.wheel_loss > 0), None)
        if onset is not None:
            for f in self.frames:
                if f.time_s > onset and f.alarm and f.alarm.slip_detected:
                    return 1000 * (f.time_s - onset)
        return None

    @property
    def max_true_m(self) -> float:
        return max(abs(f.truth.lateral_m) for f in self.frames)

    @property
    def max_estimated_m(self) -> float:
        return max(abs(f.estimate.lateral_m) for f in self.frames)

    @property
    def max_sigma_m(self) -> float:
        return max(f.posterior.sigma_m for f in self.frames)


def simulate_corridor(fused: bool, scenario: CorridorScenario = CorridorScenario()) -> CorridorRun:
    """Run both audits on ALL samples, including braking and stationary ones.

    The evaluation guard sees true states and cannot issue plant commands.
    The operating guard sees only estimated states. A projected, uncertainty-
    padded footprint gates its request. Both use the same physical 0.10 m
    route tolerance. Only measured wheel/gyro/scan data drives feedback.
    Aisle boundaries are virtual on an open test floor, so excursions
    continue to be measured after the first infringement.
    """
    if type(fused) is not bool:
        raise ValueError("fused must be a boolean")
    dt = scenario.dt_s
    team = LAYOUTS[0]
    robot = team.robot
    length = max(16.0, scenario.frames * dt * robot.max_speed_mps + 4)
    edge = Edge("A", "B", length, scenario.aisle_m, robot.max_speed_mps)
    fab = FabMap("strip", {"A": Node("A", 0, 0), "B": Node("B", length, 0)}, (edge,))
    planner = BalancePlanner(fab, team)
    path = planner.plan("A", "B").path
    guard = CorridorGuard(fab, robot, path, dt_s=dt, slew_mps2=planner.accel_mps2)
    audit = CorridorGuard(fab, robot, path, dt_s=dt, slew_mps2=planner.accel_mps2)
    detector = SlipDetector()
    estimator = CorridorEstimator()
    steering = SuperTwisting(1.6, 1.8, 0.012, 0.85)
    rng = random.Random(scenario.seed)
    truth = Pose()
    rim_speed = rim_yaw = speed_command = yaw_command = 0.0
    records = []
    for i in range(scenario.frames):
        # Motor side. Limit forward slew and give yaw a 60 ms time constant.
        rim_speed += max(-guard.brake * dt, min(speed_command - rim_speed, guard.slew * dt))
        rim_yaw += (1 - math.exp(-dt / 0.06)) * (yaw_command - rim_yaw)
        left = rim_speed - rim_yaw * detector.track / 2
        right = rim_speed + rim_yaw * detector.track / 2
        mid = (i + 0.5) * dt
        loss = scenario.wheel_loss * max(0.0, min(1.0, (mid - 3) / 0.1, (4.5 - mid) / 0.1))
        contact = right * (1 - loss)
        speed = (left + contact) / 2
        yaw = (contact - left) / detector.track
        truth = truth.advance(speed * dt, yaw * dt)

        # Always sample identical noise streams, even for discarded observations.
        wl = (left + rng.gauss(0, 0.001)) / detector.radius
        wr = (right + rng.gauss(0, 0.001)) / detector.radius
        gyro = yaw + 0.001 + rng.gauss(0, 0.003)
        scan = None
        if (i + 1) % scenario.scan_every == 0:
            y_noise, h_noise = rng.gauss(0, 0.006), rng.gauss(0, 0.004)
            if fused:
                scan = Scan(truth.lateral_m + y_noise, truth.heading_rad + h_noise)

        request, mu = scenario.cruise_mps, DRY_EPOXY
        alarm = detector.update(wl, wr, gyro, request, mu) if fused else None
        ratio = 0.0
        if alarm and alarm.slip_detected:
            request, mu, ratio = alarm.recommended_mps, alarm.segment_mu, alarm.slip_ratio
        encoder_speed = (wl + wr) * detector.radius / 2
        encoder_yaw = (wr - wl) * detector.radius / detector.track
        estimator.predict(encoder_speed, encoder_yaw, gyro if fused else None, dt, ratio)
        predicted, prior = estimator.pose, estimator.covariance
        if scan:
            estimator.correct(scan)
        est, cov = estimator.pose, estimator.covariance
        margin = effective_clearance(robot.clearance_m, cov.sigma_m)
        fit = aisle_feasible(robot, edge.aisle_width_m, cov.sigma_m,
                             lateral_m=est.lateral_m, heading_rad=est.heading_rad)
        limits = corner_limits(scenario.reserve_radius_m, mu, scenario.cruise_mps)
        request = min(request, limits.cap_mps) if fit else 0.0
        observed = guard.step(Frame(max(0.0, est.progress_m), est.lateral_m,
                                    max(0.0, encoder_speed), request, 4.0))
        speed_command = observed.command_mps
        # s = heading + k y, s_dot = yaw + k speed sin(heading).
        # Feed forward the known term and reject the unknown yaw disturbance.
        yaw_command = 0.0
        if speed_command:
            yaw_command = steering.step(est.heading_rad + 2 * est.lateral_m, dt,
                                        -2 * encoder_speed * math.sin(est.heading_rad))

        actual = audit.step(Frame(truth.progress_m, truth.lateral_m, abs(speed), scenario.cruise_mps, 4.0))
        true_fit = aisle_feasible(robot, edge.aisle_width_m, 0.0, lateral_m=truth.lateral_m,
                                  heading_rad=truth.heading_rad)
        records.append(CorridorFrame((i + 1) * dt, truth, est, speed, loss, wl, wr, gyro, alarm,
                                     predicted, prior, scan, cov, margin, limits, observed, actual,
                                     fit, true_fit, yaw_command))
    return CorridorRun(scenario, fused, tuple(records))
