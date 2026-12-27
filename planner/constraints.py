"""Spatial feasibility rules. Every algorithm uses these and nothing else.

* Aisle width:  W_aisle >= W_robot + 2c
* Keep-out:     flagged edges, and any edge or turn whose swath touches a polygon
* Swept turn:   the envelope swept while rotating must fit the narrower of the two
                aisles. For a heading change theta the padded W x L rectangle needs
                max(W cos(phi) + L sin(phi)) for phi in [0, theta], which for a
                90 degree corner is D_turn = sqrt((W + 2c)^2 + (L + 2c)^2).

Headings come from node coordinates, so a curved edge is treated as its chord.
"""

from __future__ import annotations

import heapq
import math
from collections import defaultdict
from collections.abc import Collection, Sequence

from .models import (
    EDGE_BLOCKED,
    INSUFFICIENT_AISLE_WIDTH,
    KEEP_OUT_ZONE,
    SWEPT_TURN_VIOLATION,
    Edge,
    FabMap,
    KeepOutZone,
    Robot,
    ShortestPathReport,
    Violation,
)

EPS = 1e-9
Point = tuple[float, float]


def _point_segment_distance(p: Point, a: Point, b: Point) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    length_sq = dx * dx + dy * dy
    t = 0.0 if length_sq == 0 else ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length_sq
    t = min(1.0, max(0.0, t))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def _segments_cross(a: Point, b: Point, c: Point, d: Point) -> bool:
    def side(p: Point, q: Point, r: Point) -> float:
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    return side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0


def _inside(p: Point, polygon: Sequence[Point]) -> bool:
    inside = False
    for (x1, y1), (x2, y2) in zip(polygon, (*polygon[1:], polygon[0])):
        if (y1 > p[1]) != (y2 > p[1]) and p[0] < (x2 - x1) * (p[1] - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside


def distance_to_polygon(a: Point, b: Point, polygon: Sequence[Point]) -> float:
    """Shortest distance from segment a-b to a filled polygon (0 when they touch)."""
    if _inside(a, polygon) or _inside(b, polygon):
        return 0.0
    best = math.inf
    for c, d in zip(polygon, (*polygon[1:], polygon[0])):
        if _segments_cross(a, b, c, d):
            return 0.0
        best = min(
            best,
            _point_segment_distance(a, c, d),
            _point_segment_distance(b, c, d),
            _point_segment_distance(c, a, b),
            _point_segment_distance(d, a, b),
        )
    return best


def swept_width(robot: Robot, turn_rad: float) -> float:
    """Free width needed to rotate by turn_rad; D_turn once the diagonal is swept."""
    w, l = robot.required_width_m, robot.required_length_m
    if turn_rad >= math.atan2(l, w):
        return robot.swept_diameter_m
    return w * math.cos(turn_rad) + l * math.sin(turn_rad)


class ConstraintValidator:
    def __init__(self, fab_map: FabMap, robot: Robot) -> None:
        self.map = fab_map
        self.robot = robot

    def _point(self, node_id: str) -> Point:
        node = self.map.nodes[node_id]
        return node.x, node.y

    def _zone_hit(self, a: Point, b: Point, radius: float) -> KeepOutZone | None:
        for zone in self.map.keep_out_zones:
            distance = distance_to_polygon(a, b, zone.polygon)
            if distance <= EPS or distance + EPS < radius:
                return zone
        return None

    def turn_angle(self, prev: str, at: str, nxt: str) -> float:
        """Heading change in radians, from 0 (straight on) to pi (turn back)."""
        (px, py), (ax, ay), (nx, ny) = self._point(prev), self._point(at), self._point(nxt)
        ux, uy, vx, vy = ax - px, ay - py, nx - ax, ny - ay
        return abs(math.atan2(ux * vy - uy * vx, ux * vx + uy * vy))

    def check_edge(self, edge: Edge) -> list[Violation]:
        """Static rules for driving along an edge. Blockages are handled separately."""
        found = []
        if edge.keep_out:
            found.append(
                Violation(KEEP_OUT_ZONE, edge.id, f"Aisle {edge.id} is a keep-out segment", f"巷道 {edge.id} 为禁行段")
            )
        else:
            zone = self._zone_hit(self._point(edge.u), self._point(edge.v), self.robot.required_width_m / 2)
            if zone:
                found.append(
                    Violation(
                        KEEP_OUT_ZONE,
                        edge.id,
                        f"The robot swath on {edge.id} enters keep-out zone {zone.id}",
                        f"车体在 {edge.id} 的通行带进入禁行区 {zone.id}",
                    )
                )
        required, available = self.robot.required_width_m, edge.aisle_width_m
        if available + EPS < required:
            found.append(
                Violation(
                    INSUFFICIENT_AISLE_WIDTH,
                    edge.id,
                    f"Aisle {edge.id} is {available:.2f} m wide, {self.robot.id} needs {required:.2f} m",
                    f"巷道 {edge.id} 净宽 {available:.2f} m，{self.robot.id} 需要 {required:.2f} m",
                    required,
                    available,
                )
            )
        return found

    def check_turn(self, prev: str, at: str, nxt: str) -> list[Violation]:
        """Swept-envelope rule for going prev -> at -> nxt."""
        angle = self.turn_angle(prev, at, nxt)
        if angle < EPS:
            return []
        location = f"{prev}>{at}>{nxt}"
        required = swept_width(self.robot, angle)
        available = min(self.map.edge_between(prev, at).aisle_width_m, self.map.edge_between(at, nxt).aisle_width_m)
        found = []
        if available + EPS < required:
            degrees = math.degrees(angle)
            found.append(
                Violation(
                    SWEPT_TURN_VIOLATION,
                    location,
                    f"The {degrees:.0f} deg turn {location} sweeps {required:.2f} m, only {available:.2f} m is free",
                    f"{location} 的 {degrees:.0f}° 转角扫掠需要 {required:.2f} m，净空仅 {available:.2f} m",
                    required,
                    available,
                )
            )
        point = self._point(at)
        zone = self._zone_hit(point, point, required / 2)
        if zone:
            found.append(
                Violation(
                    KEEP_OUT_ZONE,
                    location,
                    f"Turning at {at} sweeps into keep-out zone {zone.id}",
                    f"在 {at} 转弯会扫入禁行区 {zone.id}",
                )
            )
        return found

    def check_path(
        self, path: Sequence[str], arrived_from: str | None = None, blocked: Collection[int] = ()
    ) -> list[Violation]:
        """Every violation along a node path. `blocked` holds blocked edge indices."""
        found = []
        previous = arrived_from
        for at, nxt in zip(path, path[1:]):
            if previous is not None:
                found += self.check_turn(previous, at, nxt)
            index = self.map.edge_index(at, nxt)
            edge = self.map.edges[index]
            found += self.check_edge(edge)
            if index in blocked:
                found.append(
                    Violation(EDGE_BLOCKED, edge.id, f"Aisle {edge.id} is blocked", f"巷道 {edge.id} 当前封堵")
                )
            previous = at
        return found


def explain_shortest(
    fab_map: FabMap,
    robot: Robot,
    start: str,
    goal: str,
    arrived_from: str | None = None,
    blocked: Collection[int] = (),
) -> ShortestPathReport | None:
    """Find the geometric shortest path, ignoring the robot, and list what breaks it.

    Among equally short paths the one with the fewest violations wins, so a reported
    rejection means that every geometric shortest path is unusable. Returns None if the
    two nodes are not connected at all.
    """
    validator = ConstraintValidator(fab_map, robot)
    neighbours = defaultdict(list)
    for i, edge in enumerate(fab_map.edges):
        # Integer micrometres make equal-length ties exact.
        cost = round(edge.length_m * 1e6), len(validator.check_edge(edge)) + (i in blocked)
        neighbours[edge.u].append((edge.v, *cost))
        neighbours[edge.v].append((edge.u, *cost))

    queue = [(0, 0, start, arrived_from or "", (start,))]
    done = set()
    while queue:
        length, bad, node, previous, path = heapq.heappop(queue)
        if node == goal:
            violations = validator.check_path(path, arrived_from, blocked)
            distance = sum(fab_map.edge_between(a, b).length_m for a, b in zip(path, path[1:]))
            return ShortestPathReport(path, distance, tuple(violations))
        if (previous, node) in done:
            continue
        done.add((previous, node))
        for nxt, step, step_bad in neighbours[node]:
            if (node, nxt) not in done:
                turn_bad = len(validator.check_turn(previous, node, nxt)) if previous else 0
                heapq.heappush(queue, (length + step, bad + step_bad + turn_bad, nxt, node, (*path, nxt)))
    return None
