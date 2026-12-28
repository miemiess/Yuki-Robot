"""Exact planar swept envelopes and a quasi-static tip-over envelope.

Swept geometry
    The body is one rigid rectangle, also for a 1x2 or 2x2 team. Clearance is an
    outward offset of all four sides, as in Robot.required_width_m: W = width + 2c
    and L = length + 2c. Every result already contains it, so do not add it again
    per aisle side. All W and L below are these padded sizes. Headings follow the
    path; sideways (crab) motion through a corner is not considered.

Stability
    x points forward, y left and z up. The origin is the centre of the support
    rectangle, on the floor. a_x > 0 speeds up and a_y > 0 is a left turn. Inertia
    moves the zero-moment point (ZMP) against the acceleration:
        x_zmp = x - a_x h / g,    y_zmp = y - a_y h / g
    so a left turn tips the robot over its right side and braking over its front.

    Model limits: rigid body, quasi-static, level floor. Suspension, tyre
    deflection, liquid slosh and yaw acceleration are not modelled. Grip is not
    checked: when mu < a_crit / g the robot slides before it tips, so also apply
    the slip limit of hardware_dynamics.corner_limits.

Masses, centres of mass and support sizes are always supplied by the caller: the
configs do not contain them. The Micron class sizes in configs/robot_classes are
placeholders too, so any number derived from them awaits the official data.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

from .balance_planner import G
from .constraints import EPS, swept_width
from .formation import LAYOUTS
from .hardware_dynamics import _validate
from .models import Robot

# Engineering assumption, not taken from a standard. Calibrate with tilt tests.
SAFETY_FACTOR = 1.5

SAFE = "SAFE"  # the ZMP is inside the support rectangle shrunk by SAFETY_FACTOR
CAUTION = "CAUTION"  # still inside the support, but the reserve is used up
UNSTABLE = "UNSTABLE"  # on or outside the support edge


# Swept geometry


def formation_robot(base: Robot, layout: str) -> Robot:
    """Rigid outer envelope of a team of `base` vehicles, e.g. "1x2" (rows x columns).

    formation.LAYOUTS only lists overall sizes, for the Yuki chassis. The part of
    those sizes not covered by the chassis (gaps and pallet overhang) is kept, and
    the chassis is swapped for `base`. For the Yuki chassis this returns the LAYOUTS
    size. For any other class it is a hypothetical team, not a specified one.
    """
    teams = {team.layout: team.robot for team in LAYOUTS}
    if layout not in teams:
        raise ValueError(f"unknown layout {layout!r}; known layouts: {', '.join(teams)}")
    _validate(positive=(base.width_m, base.length_m))
    if layout == "1x1":
        return base
    rows, columns = map(int, layout.split("x"))
    solo, team = teams["1x1"], teams[layout]
    return replace(
        base,
        id=f"{base.id}_{layout}",
        name=f"{base.name} {layout}",
        width_m=columns * base.width_m + team.width_m - columns * solo.width_m,
        length_m=rows * base.length_m + team.length_m - rows * solo.length_m,
        max_speed_mps=min(base.max_speed_mps, team.max_speed_mps),
        turn_diameter_m=0.0,  # the declared value describes a single chassis
    )


def _padded(robot: Robot, pivot_offset_m: float) -> tuple[float, float]:
    """Padded width W, and the distance a from the pivot to the farther end."""
    _validate(positive=(robot.width_m, robot.length_m), nonnegative=(robot.clearance_m,), signed=(pivot_offset_m,))
    if abs(pivot_offset_m) > robot.length_m / 2:
        raise ValueError("the pivot must lie within the body length")
    return robot.required_width_m, robot.required_length_m / 2 + abs(pivot_offset_m)


@dataclass(frozen=True)
class SweptArc:
    inner_radius_m: float
    outer_radius_m: float
    width_m: float


def swept_arc(robot: Robot, radius_m: float, *, pivot_offset_m: float = 0.0) -> SweptArc:
    """Region swept while the reference point follows a long arc of radius_m.

    The reference point is on the body centre line, pivot_offset_m ahead of the
    middle, and the turning centre is straight to its side. For R >= W/2 the region
    is a ring and its width is r_out - r_in. For R < W/2 the turning centre is under
    the body, so the region is a full disc and the width is its diameter. The width
    therefore jumps from 2 r_out to r_out at R = W/2. That is a change of shape, not
    an error: corner_width_m stays continuous there.
    """
    _validate(nonnegative=(radius_m,))
    width, reach = _padded(robot, pivot_offset_m)
    outer = math.hypot(radius_m + width / 2, reach)
    if radius_m < width / 2:
        return SweptArc(0.0, outer, 2 * outer)
    inner = radius_m - width / 2
    return SweptArc(inner, outer, outer - inner)


def corner_width_m(robot: Robot, radius_m: float, *, pivot_offset_m: float = 0.0) -> float:
    """Free aisle width for a 90 degree corner between two equally wide aisles.

    The path is straight, one arc, straight. The arc centre lies on the corner
    diagonal, as close to the outer walls as the inner corner permits:
    * R >= W/2: it moves r_in / sqrt(2) behind the inner corner, so
      w = r_out - r_in / sqrt(2).
    * R < W/2: the body overlaps the centre by W/2 - R and must still clear the
      inner walls, so the centre stays that far inside the aisle and
      w = r_out + (W/2 - R).
    This is exact for a centred pivot. With an offset pivot it uses the longer end
    for both walls, which is conservative.
    """
    arc = swept_arc(robot, radius_m, pivot_offset_m=pivot_offset_m)
    half = robot.required_width_m / 2
    if radius_m < half:
        return arc.outer_radius_m + half - radius_m
    return arc.outer_radius_m - arc.inner_radius_m / math.sqrt(2)


def best_corner_radius_m(robot: Robot, *, pivot_offset_m: float = 0.0) -> float:
    """Radius that minimises corner_width_m.

    dw/dR = 0 gives R = a - W/2, valid while the turning centre is outside the body
    (a >= W, that is L >= 2W for a centred pivot). Then w = (L + 2W) / (2 sqrt(2)),
    the classic result for a rectangle in a right-angled corridor. A shorter body is
    best at R = W/2, turning about the inner corner itself, with w = hypot(W, a).
    That is the best single arc, hence sufficient. A path that also shifts the
    turning centre during the turn could need less, and is not claimed here.
    """
    width, reach = _padded(robot, pivot_offset_m)
    return max(reach - width / 2, width / 2)


@dataclass(frozen=True)
class CornerComparison:
    radius_m: float
    exact_m: float
    circumscribed_m: float

    @property
    def difference_m(self) -> float:
        """Exact minus existing model; positive when the arc needs more room."""
        return self.exact_m - self.circumscribed_m

    @property
    def difference_pct(self) -> float:
        return 100 * self.difference_m / self.circumscribed_m


def compare_corner(robot: Robot, radius_m: float | None = None) -> CornerComparison:
    """Compare with the planner's rule for a 90 degree turn, at the best radius by default.

    constraints.swept_width assumes a rotation in place at the aisle centre: the
    padded diagonal, or the declared turn_diameter_m if that is larger.
    """
    radius = best_corner_radius_m(robot) if radius_m is None else radius_m
    return CornerComparison(radius, corner_width_m(robot, radius), swept_width(robot, math.pi / 2))


# Stability


@dataclass(frozen=True)
class PointMass:
    mass_kg: float
    x_m: float
    y_m: float
    z_m: float  # height above the floor

    def __post_init__(self) -> None:
        _validate(nonnegative=(self.mass_kg, self.z_m), signed=(self.x_m, self.y_m))


@dataclass(frozen=True)
class Support:
    """Contact rectangle: half the wheelbase by half the track width."""

    half_length_m: float
    half_width_m: float

    def __post_init__(self) -> None:
        _validate(positive=(self.half_length_m, self.half_width_m))


def combine(chassis: PointMass, payload: PointMass) -> PointMass:
    """Total mass at the common centre of mass, which must be above the floor."""
    mass = chassis.mass_kg + payload.mass_kg
    _validate(positive=(mass,))
    x, y, z = ((chassis.mass_kg * c + payload.mass_kg * p) / mass for c, p in (
        (chassis.x_m, payload.x_m), (chassis.y_m, payload.y_m), (chassis.z_m, payload.z_m)))
    _validate(positive=(z,))
    return PointMass(mass, x, y, z)


@dataclass(frozen=True)
class StabilityState:
    x_zmp_m: float
    y_zmp_m: float
    margin_m: float  # signed distance to the support boundary, negative outside
    level: str


def assess(com: PointMass, support: Support, accel_x_mps2: float = 0.0, accel_y_mps2: float = 0.0) -> StabilityState:
    """Judge one ZMP under simultaneous longitudinal and lateral acceleration.

    Inside a rectangle the distance to the boundary is the smaller of the two axis
    margins. Outside a corner both overshoots add up as a Euclidean distance.
    """
    _validate(positive=(com.z_m,), signed=(accel_x_mps2, accel_y_mps2))
    x = com.x_m - accel_x_mps2 * com.z_m / G
    y = com.y_m - accel_y_mps2 * com.z_m / G
    over_x, over_y = abs(x) - support.half_length_m, abs(y) - support.half_width_m
    margin = -min(max(over_x, over_y), 0.0) - math.hypot(max(over_x, 0.0), max(over_y, 0.0))
    used = max(abs(x) / support.half_length_m, abs(y) / support.half_width_m)
    if margin <= 0:
        level = UNSTABLE
    else:
        level = SAFE if used <= 1 / SAFETY_FACTOR + EPS else CAUTION
    return StabilityState(x, y, margin, level)


@dataclass(frozen=True)
class TippingLimits:
    """Critical acceleration magnitudes, without safety factor. All 0 if unstable at rest."""

    left_turn_mps2: float  # tips over the right side
    right_turn_mps2: float  # tips over the left side
    speed_up_mps2: float  # tips over the rear
    brake_mps2: float  # tips over the front

    @property
    def a_lat_max_mps2(self) -> float:
        return min(self.left_turn_mps2, self.right_turn_mps2)

    @property
    def a_long_max_mps2(self) -> float:
        return min(self.speed_up_mps2, self.brake_mps2)


def tipping_limits(com: PointMass, support: Support) -> TippingLimits:
    """Acceleration in each direction, on its own, that puts the ZMP on the support edge."""
    if assess(com, support).level == UNSTABLE:
        return TippingLimits(0.0, 0.0, 0.0, 0.0)
    scale = G / com.z_m
    return TippingLimits(
        (support.half_width_m + com.y_m) * scale,
        (support.half_width_m - com.y_m) * scale,
        (support.half_length_m + com.x_m) * scale,
        (support.half_length_m - com.x_m) * scale,
    )


def corner_speed_limit_mps(
    com: PointMass, support: Support, radius_m: float, max_speed_mps: float, *, accel_x_mps2: float = 0.0
) -> float:
    """Highest speed for which a turn to either side is still rated SAFE.

    The ZMP must stay inside the support shrunk by SAFETY_FACTOR while accel_x_mps2
    acts as well. This gives v = sqrt(a_lat_allow R), capped by the vehicle speed.
    An off-centre load consumes the reserve itself, so its limit is stricter than
    dividing the critical acceleration by the factor. 0 means: no turn at any speed.
    """
    _validate(positive=(radius_m, max_speed_mps))
    if assess(com, support, accel_x_mps2).level != SAFE:
        return 0.0
    lateral_reserve_m = support.half_width_m / SAFETY_FACTOR - abs(com.y_m)
    a_lat_allow = max(0.0, lateral_reserve_m) * G / com.z_m
    return min(max_speed_mps, math.sqrt(a_lat_allow * radius_m))
