"""Synthetic, level-floor limits and differential wheel diagnostics.

These are incipient slip/tip thresholds for a centered rigid load at constant
speed. Calibrate traction, contact spacing, loaded CoM, wheel scale and gyro
noise on hardware before choosing operating margins.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

from .balance_planner import G
from .constraints import EPS
from .formation import finite_number
from .models import Robot

DRY_EPOXY = 0.65
WET_EPOXY = 0.25


def _validate(*, positive=(), nonnegative=(), signed=()):
    if (not all(finite_number(x) for x in (*positive, *nonnegative, *signed))
            or any(x <= 0 for x in positive) or any(x < 0 for x in nonnegative)):
        raise ValueError("expected finite physical quantities in range")


@dataclass(frozen=True)
class CornerLimits:
    com_height_m: float
    slip_mps: float
    rollover_mps: float
    cap_mps: float
    skid_risk: float  # requested lateral force / grip, not a probability


def corner_limits(radius_m: float, mu: float, speed_mps: float, *,
                  support_width_m: float = 0.5, chassis_kg: float = 13.0,
                  chassis_height_m: float = 0.24, payload_kg: float = 0.5,
                  payload_height_m: float = 0.60) -> CornerLimits:
    """Support width is contact-line spacing, heights are measured from floor.

    Mass cancels in m v²/r <= mu m g and in the moment balance about the
    outer contact. Payload still changes the lever arm of the inertial load.
    """
    _validate(positive=(radius_m, mu, support_width_m, chassis_kg, chassis_height_m),
              nonnegative=(speed_mps, payload_kg, payload_height_m))
    h = (chassis_kg * chassis_height_m + payload_kg * payload_height_m) / (chassis_kg + payload_kg)
    slip = math.sqrt(mu * G * radius_m)
    tip = math.sqrt(G * radius_m * support_width_m / (2 * h))
    return CornerLimits(h, slip, tip, min(slip, tip), (speed_mps / slip)**2)


def effective_clearance(c_safe_m: float, sigma_loc_m: float, k: float = 3.0) -> float:
    """Per-side allowance in metres for a lateral position standard deviation."""
    _validate(nonnegative=(c_safe_m, sigma_loc_m, k))
    return c_safe_m + k * sigma_loc_m


def aisle_feasible(robot: Robot, aisle_width_m: float, sigma_loc_m: float, *,
                   k: float = 3.0, lateral_m: float = 0.0, heading_rad: float = 0.0) -> bool:
    """Project the padded rectangular footprint onto the aisle normal."""
    _validate(positive=(robot.width_m, robot.length_m, aisle_width_m), signed=(lateral_m, heading_rad))
    padded = replace(robot, clearance_m=effective_clearance(robot.clearance_m, sigma_loc_m, k))
    width = (abs(math.cos(heading_rad)) * padded.required_width_m
             + abs(math.sin(heading_rad)) * padded.required_length_m)
    return width + 2 * abs(lateral_m) <= aisle_width_m + EPS


@dataclass(frozen=True)
class SlipReading:
    left_mps: float
    right_mps: float
    encoder_yaw_rad_s: float
    residual_rad_s: float
    slip_ratio: float
    slip_detected: bool
    recommended_mps: float
    segment_mu: float


class SlipDetector:
    """Debounce a yaw discrepancy using consecutive synchronized samples.

    The dimensionless estimate is unmatched differential wheel speed over
    peak wheel speed. It cannot identify the slipping side, common-mode spin
    or pure lateral drift. Gate the ratio at crawl speeds but retain the
    absolute test (e.g. a sliding pivot). Friction feedback is a conservative
    segment prior during an alarm, not an identification of tire friction.
    """

    def __init__(self, wheel_radius_m: float = 0.08, track_m: float = 0.50, *,
                 yaw_threshold_rad_s: float = 0.12, ratio_threshold: float = 0.10,
                 min_speed_mps: float = 0.08, confirm_samples: int = 3):
        _validate(positive=(wheel_radius_m, track_m, yaw_threshold_rad_s, ratio_threshold,
                            min_speed_mps))
        if type(confirm_samples) is not int or confirm_samples < 1:
            raise ValueError("confirm_samples must be a positive integer")
        self.radius, self.track = wheel_radius_m, track_m
        self.yaw_threshold, self.ratio_threshold = yaw_threshold_rad_s, ratio_threshold
        self.min_speed, self.confirm_samples = min_speed_mps, confirm_samples
        self._count = 0
        self._active = False
        self._severity = 0.0

    def update(self, left_rad_s: float, right_rad_s: float, gyro_rad_s: float,
               requested_mps: float, nominal_mu: float = DRY_EPOXY) -> SlipReading:
        _validate(signed=(left_rad_s, right_rad_s, gyro_rad_s), nonnegative=(requested_mps,),
                  positive=(nominal_mu,))
        left, right = left_rad_s * self.radius, right_rad_s * self.radius
        yaw = (right - left) / self.track
        residual = yaw - gyro_rad_s
        speed = max(abs(left), abs(right))
        ratio = abs(residual) * self.track / max(speed, self.min_speed)
        suspect = (abs(residual) >= self.yaw_threshold
                   or (speed >= self.min_speed and ratio >= self.ratio_threshold))
        self._count = self._count + 1 if suspect != self._active else 0
        if self._count >= self.confirm_samples:
            self._active = suspect
            self._count = 0
        if self._active and suspect:
            self._severity = min(1.0, max(self.ratio_threshold, ratio))
        # Bound the response and retain it through short signal dropouts.
        factor = 1.0 - 0.65 * self._severity if self._active else 1.0
        mu = min(WET_EPOXY, nominal_mu * factor) if self._active else nominal_mu
        return SlipReading(left, right, yaw, residual, ratio, self._active,
                           requested_mps * factor, mu)
