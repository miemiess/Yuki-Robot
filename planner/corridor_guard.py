"""Online Expected-Route Corridor Envelope monitor for synthetic observations.

Progress is measured along the active route from its original start, using
mapped metres, linearly interpolated on each chord. Lateral error is signed
left of the active directed chord. At junctions use the outgoing edge.
Assume fresh synchronized observations, stationary world-frame obstacle discs
and an omnidirectional clear range measured from the padded envelope. The
monitor issues speed requests. It cannot instantaneously stop a moving load
or guarantee recovery from an intrusion inside its stopping distance.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .constraints import EPS, ConstraintValidator, distance_to_polygon, swept_width
from .formation import finite_number
from .models import FabMap, Robot

ON_TRACK = "ON_TRACK"
SPEED_CLAMP_BALANCE = "SPEED_CLAMP_BALANCE"
REROUTE_VERIFIED_CORRIDOR = "REROUTE_VERIFIED_CORRIDOR"
BALANCED_SAFE_HOLD = "BALANCED_SAFE_HOLD"


@dataclass(frozen=True)
class Obstacle:
    x: float
    y: float
    radius_m: float


@dataclass(frozen=True)
class Frame:
    progress_m: float
    lateral_error_m: float
    speed_mps: float
    requested_mps: float
    sight_m: float
    blind: bool = False
    keep_out: bool = False
    obstacles: tuple[Obstacle, ...] = ()

    def valid(self) -> bool:
        values = self.progress_m, self.speed_mps, self.requested_mps, self.sight_m
        return (all(finite_number(x) and x >= 0 for x in values)
                and finite_number(self.lateral_error_m)
                and isinstance(self.blind, bool) and isinstance(self.keep_out, bool)
                and isinstance(self.obstacles, tuple)
                and all(isinstance(o, Obstacle) and finite_number(o.x) and finite_number(o.y)
                        and finite_number(o.radius_m) and o.radius_m >= 0 for o in self.obstacles))


@dataclass(frozen=True)
class Audit:
    """Observed clearance and obstacle refer to the route before any switch.

    Path and command cap refer to the route authorized for the next tick.
    """

    frame: Frame
    path: tuple[str, ...]
    action: str
    command_mps: float
    violations: tuple[str, ...]
    stopping_m: float
    available_m: float
    obstacle_m: float | None
    speed_cap_mps: float

    @property
    def on_expected_route(self) -> bool:
        return not self.violations

    @property
    def verified_movement(self) -> bool:
        return self.on_expected_route and 0 < self.command_mps <= self.speed_cap_mps


@dataclass(frozen=True)
class _Segment:
    start: float
    end: float
    x: float
    y: float
    dx: float
    dy: float
    chord: float
    width: float
    speed: float
    turn_width: float
    turn_aisle: float

    def point(self, progress: float, error: float = 0.0) -> tuple[float, float]:
        along = self.chord * (progress - self.start) / (self.end - self.start)
        return self.x + along * self.dx - error * self.dy, self.y + along * self.dy + error * self.dx

    def contact(self, obstacle: Obstacle, padding: float, progress: float) -> float | None:
        """First intersection of the remaining chord with an inflated disc."""
        x, y = obstacle.x - self.x, obstacle.y - self.y
        along = x * self.dx + y * self.dy
        side = abs(y * self.dx - x * self.dy)
        radius = obstacle.radius_m + padding
        if side > radius:
            return None
        reach = math.sqrt((radius - side) * (radius + side))
        scale = (self.end - self.start) / self.chord
        if along - reach > self.chord or self.start + (along + reach) * scale < progress:
            return None
        return max(0.0, self.start + max(0.0, along - reach) * scale - progress)


class CorridorGuard:
    """Audit every observation, including invalid samples and failed holds.

    Ratios use ALL frames as denominator. Verified movement counts authorized
    positive commands, not measured displacement. Empty runs score zero.
    Synthetic defaults assume 10 Hz, 150 ms latency, 0.8 m/s² braking and a
    0.45 m/s² normal slew. Hard safety caps take priority over comfort.
    """

    def __init__(self, fab_map: FabMap, robot: Robot, path: tuple[str, ...], *,
                 e_max: float = 0.1, blind_limit_mps: float = 0.3, dt_s: float = 0.1,
                 reaction_s: float = 0.15, brake_mps2: float = 0.8, slew_mps2: float = 0.45,
                 obstacle_buffer_m: float = 0.30):
        positive = (dt_s, brake_mps2, slew_mps2, robot.width_m, robot.length_m,
                    robot.max_speed_mps, robot.swept_diameter_m)
        nonnegative = (e_max, blind_limit_mps, reaction_s, robot.clearance_m, robot.turn_diameter_m,
                       obstacle_buffer_m)
        if (any(not finite_number(x) or x <= 0 for x in positive)
                or any(not finite_number(x) or x < 0 for x in nonnegative)
                or slew_mps2 > brake_mps2):
            raise ValueError("invalid envelope, timing or speed parameters")
        self.validator = ConstraintValidator(fab_map, robot)
        self.robot, self.map = robot, fab_map
        self.e_max, self.blind_limit = e_max, blind_limit_mps
        self.obstacle_buffer_m = obstacle_buffer_m
        self.dt, self.delay, self.brake, self.slew = dt_s, reaction_s + dt_s, brake_mps2, slew_mps2
        if not isinstance(path, (list, tuple)):
            raise ValueError("expected a sequence of node IDs")
        if any(len(zone.polygon) < 3 or any(not finite_number(x) or not finite_number(y)
                                             for x, y in zone.polygon) for zone in fab_map.keep_out_zones):
            raise ValueError("invalid keep-out polygon")
        self.path = tuple(path)
        self._segments = self._build(self.path)
        self._last_progress: float | None = None
        self.audit: list[Audit] = []

    def _build(self, path: tuple[str, ...]) -> tuple[_Segment, ...]:
        if len(path) < 2 or any(not isinstance(node, str) for node in path):
            raise ValueError("expected a connected route with at least one edge")
        for node in path:
            p = self.map.require_node(node)
            if not finite_number(p.x) or not finite_number(p.y):
                raise ValueError("invalid node position")
        blocked = {i for i, edge in enumerate(self.map.edges) if edge.blocked}
        if self.validator.check_path(path, blocked=blocked):
            raise ValueError("infeasible corridor")
        segments = []
        start = 0.0
        for i, (u, v) in enumerate(zip(path, path[1:])):
            a, b = self.map.nodes[u], self.map.nodes[v]
            edge = self.map.edge_between(u, v)
            chord = math.hypot(b.x - a.x, b.y - a.y)
            end = start + edge.length_m
            if (not all(finite_number(x) and x > 0 for x in
                        (chord, end, edge.speed_limit_mps, edge.aisle_width_m))
                    or end <= start or edge.length_m + EPS < chord):
                raise ValueError("invalid corridor geometry or speed")
            angle = self.validator.turn_angle(path[i - 1], u, v) if i else 0
            aisle = min(segments[-1].width, edge.aisle_width_m) if i else edge.aisle_width_m
            segments.append(_Segment(start, end, a.x, a.y, (b.x - a.x) / chord, (b.y - a.y) / chord,
                                     chord, edge.aisle_width_m, edge.speed_limit_mps,
                                     swept_width(self.robot, angle), aisle))
            start = end
        return tuple(segments)

    def _speed_for(self, distance: float, target: float = 0.0, *, reserve: float = 0.0,
                   comfort: bool = False) -> float:
        """Conservative inverse of v * delay + (v² - target²) / (2b)."""
        brake = self.slew if comfort else self.brake
        lag = brake * (self.delay + reserve)
        return max(target, math.sqrt(lag * lag + 2 * brake * distance + target * target) - lag)

    def _scan(self, f: Frame, segments: tuple[_Segment, ...], index: int) -> tuple[float, float | None, float]:
        free = min(f.sight_m, segments[-1].end - f.progress_m)
        obstacle = None
        cap = min(self.robot.max_speed_mps, self.blind_limit if f.blind else math.inf)
        margin = abs(f.lateral_error_m)
        for s in segments[index:]:
            distance = max(0.0, s.start - f.progress_m)
            cap = min(cap, self._speed_for(distance, s.speed, reserve=self.dt))
            # Maintain room for measured offset through downstream turns.
            at_start = s.start >= f.progress_m
            width = s.turn_width if at_start else self.robot.required_width_m
            aisle = s.turn_aisle if at_start else s.width
            if width + 2 * margin > aisle + EPS:
                free = min(free, distance)
            a = s.point(max(s.start, f.progress_m))
            b = s.point(s.end)
            for zone in self.map.keep_out_zones:
                if (distance_to_polygon(a, b, zone.polygon) < self.robot.required_width_m / 2 + margin
                        or (at_start and distance_to_polygon(a, a, zone.polygon) < width / 2 + margin)):
                    free = min(free, distance)
            for disc in f.obstacles:
                contact = s.contact(disc, self.robot.swept_diameter_m / 2 + margin, f.progress_m)
                if contact is not None:
                    obstacle = contact if obstacle is None else min(obstacle, contact)
        if obstacle is not None:
            free = min(free, obstacle)
            # Keep observed clearance intact for the audit. Limit the target
            # directly from range, since a delayed measurement of speed can
            # lag several previous deceleration requests. Enter a finite
            # stop band one full-speed tick before the synthetic stand-off.
            gap = obstacle - self.obstacle_buffer_m
            if gap <= self.robot.max_speed_mps * self.dt:
                cap = 0.0
            else:
                cap = min(cap, self._speed_for(gap, reserve=self.dt, comfort=True))
        return free, obstacle, min(cap, self._speed_for(free, reserve=self.dt))

    def step(self, frame: Frame, *, alternative: tuple[str, ...] | None = None) -> Audit:
        """Consider a complete replacement suffix only at a stopped junction."""
        f = frame
        if not isinstance(f, Frame) or not f.valid() or f.progress_m > self._segments[-1].end:
            record = Audit(f, self.path, BALANCED_SAFE_HOLD, 0.0, ("invalid_frame",), math.inf, 0, None, 0)
            self.audit.append(record)
            return record

        i = next((k for k, seg in enumerate(self._segments) if f.progress_m < seg.end),
                 len(self._segments) - 1)
        s = self._segments[i]
        violations = []
        if self._last_progress is not None:
            delta = f.progress_m - self._last_progress
            if delta < -EPS or delta > self.robot.max_speed_mps * self.dt + EPS:
                violations.append("progress")
        if "progress" not in violations:
            self._last_progress = f.progress_m
        at_node = f.progress_m == s.start
        width = s.turn_width if at_node else self.robot.required_width_m
        aisle = s.turn_aisle if at_node else s.width
        point = s.point(f.progress_m, f.lateral_error_m)
        if abs(f.lateral_error_m) > self.e_max:
            violations.append("lateral")
        if width + 2 * abs(f.lateral_error_m) > aisle + EPS:
            violations.append("aisle")
        if f.keep_out or any(distance_to_polygon(point, point, z.polygon) < width / 2
                             for z in self.map.keep_out_zones):
            violations.append("keep_out")
        if f.blind and f.speed_mps > self.blind_limit:
            violations.append("blind")
        if f.speed_mps > min(s.speed, self.robot.max_speed_mps):
            violations.append("speed")
        if any(math.dist(point, (o.x, o.y)) <= self.robot.swept_diameter_m / 2 + o.radius_m
               for o in f.obstacles):
            violations.append("intrusion")
        free, obstacle, cap = self._scan(f, self._segments, i)
        stopping = f.speed_mps * (self.delay + f.speed_mps / (2 * self.brake))
        if stopping > free + EPS:
            violations.append("stopping")
        if any(f.speed_mps > self._speed_for(seg.start - f.progress_m, seg.speed) + EPS
               for seg in self._segments[i + 1:]):
            violations.append("approach_speed")

        observed_free = free
        rerouted = False
        if (not violations and at_node and f.speed_mps == f.lateral_error_m == 0
                and f.requested_mps > 0 and obstacle is not None
                and obstacle <= f.sight_m and isinstance(alternative, tuple) and len(alternative) >= 2
                and alternative[0] == self.path[i] and alternative[-1] == self.path[-1]):
            candidate = self.path[:i] + alternative
            try:
                segments = self._build(candidate)
            except ValueError:
                pass
            else:
                new_free, new_obstacle, new_cap = self._scan(f, segments, i)
                if new_obstacle is None and new_cap > 0:
                    self.path, self._segments = candidate, segments
                    free, cap = new_free, new_cap
                    rerouted = True

        target = min(cap, f.requested_mps)
        if violations or target <= 0:
            command, action = 0.0, BALANCED_SAFE_HOLD
        else:
            step = self.slew * self.dt
            # Start slowing at the comfort braking distance. A suddenly
            # tighter hard bound or lower operator request wins immediately.
            comfort = self._speed_for(free, reserve=self.dt, comfort=True)
            command = min(target, f.speed_mps + step, max(f.speed_mps - step, comfort))
            action = ON_TRACK if command == f.requested_mps else SPEED_CLAMP_BALANCE
            if rerouted:
                action = REROUTE_VERIFIED_CORRIDOR
        record = Audit(f, self.path, action, command, tuple(violations), stopping, observed_free, obstacle, cap)
        self.audit.append(record)
        return record

    @property
    def intercept_events(self) -> tuple[Audit, ...]:
        return tuple(a for a in self.audit if a.action != ON_TRACK)

    @property
    def max_lateral_error_m(self) -> float:
        return max((abs(a.frame.lateral_error_m) for a in self.audit
                    if isinstance(a.frame, Frame) and finite_number(a.frame.lateral_error_m)), default=0.0)

    @property
    def observed_lock_ratio(self) -> float:
        return sum(a.on_expected_route for a in self.audit) / max(1, len(self.audit))

    @property
    def verified_movement_ratio(self) -> float:
        return sum(a.verified_movement for a in self.audit) / max(1, len(self.audit))
