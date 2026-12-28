"""Synthetic Yuki support layouts, separate from all fixed Micron classes.

Single and side-by-side chassis/pallet envelopes follow the Yuki demo sizes.
Load budgets, support dimensions, synchronization and steerable/yawing links
(in particular for the two rows of the matrix) are simulation assumptions.
Assume a rigid centered load, level floor and independent module balancing.
A layout stays fixed for the entire trip. No structural rating is implied.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

from .algorithms.astar import AStarPlanner
from .constraints import distance_to_polygon
from .graph import PlanningGraph
from .models import FabMap, PlanResult, Robot


def finite_number(value: object) -> bool:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


@dataclass(frozen=True)
class Payload:
    mass_kg: float
    width_m: float
    length_m: float
    min_vehicles: int = 1

    def __post_init__(self) -> None:
        if not finite_number(self.mass_kg) or self.mass_kg < 0:
            raise ValueError("mass_kg must be finite and nonnegative")
        if any(not finite_number(x) or x <= 0 for x in (self.width_m, self.length_m)):
            raise ValueError("payload dimensions must be positive and finite")
        if type(self.min_vehicles) is not int or self.min_vehicles < 1:
            raise ValueError("min_vehicles must be a positive integer")


@dataclass(frozen=True)
class Formation:
    layout: str
    vehicles: int
    capacity_kg: float
    robot: Robot  # overall envelope, before external clearance


LAYOUTS = (
    Formation("1x1", 1, 0.5, Robot("yuki_1x1", "Narrow light", 0.70, 0.65, 0.2, 1.20, 1.521, "synthetic")),
    Formation("1x2", 2, 3.0, Robot("yuki_1x2", "Linked pallet", 1.90, 1.65, 0.2, 1.05, 3.081, "synthetic")),
    Formation("2x2", 4, 5.0, Robot("yuki_2x2", "Heavy matrix", 2.00, 2.20, 0.2, 0.80, source="synthetic")),
)


@dataclass(frozen=True)
class Recommendation:
    formation: Formation | None
    route: PlanResult | None
    reasons: tuple[str, ...]

    @property
    def feasible(self) -> bool:
        return self.formation is not None


def check_endpoint(fab_map: FabMap, robot: Robot, node_id: str) -> bool:
    """Also protect zero-length queries, where no edge swath gets checked."""
    node = fab_map.require_node(node_id)
    point = node.x, node.y
    return all(distance_to_polygon(point, point, z.polygon) >= robot.required_width_m / 2
               for z in fab_map.keep_out_zones)


def select_formation(
    fab_map: FabMap, start: str, goal: str, payload: Payload, *, available_vehicles: int = 4
) -> Recommendation:
    """Choose the smallest team satisfying load, cooperation and full route.

    Overhang enlarges the centered footprint on each axis. The requester
    specifies the minimum support count required by the load fixture.
    The witness route optimizes drive time only. Use BalancePlanner for ETA.
    """
    if type(available_vehicles) is not int or available_vehicles < 0:
        raise ValueError("available_vehicles must be a nonnegative integer")
    fab_map.require_node(start)
    fab_map.require_node(goal)
    reasons = []
    for team in LAYOUTS:
        label = team.layout
        if payload.mass_kg > team.capacity_kg:
            reasons.append(f"{label}: exceeds {team.capacity_kg:g} kg capacity")
            continue
        if not payload.min_vehicles <= team.vehicles <= available_vehicles:
            reasons.append(f"{label}: needs {team.vehicles} vehicles, "
                           f"required {payload.min_vehicles}, available {available_vehicles}")
            continue
        robot = replace(team.robot, width_m=max(team.robot.width_m, payload.width_m),
                        length_m=max(team.robot.length_m, payload.length_m))
        geometry = (f"{label}: needs {robot.required_width_m:.3f} m straight, "
                    f"{robot.swept_diameter_m:.3f} m for 90 deg")
        if start == goal and not check_endpoint(fab_map, robot, start):
            reasons.append(f"{geometry}, endpoint in keep-out")
            continue
        graph = PlanningGraph(fab_map, robot)
        route = AStarPlanner(graph, start, goal).plan()
        if route.feasible:
            reasons.append(f"{geometry}, smallest feasible team for {payload.mass_kg:g} kg "
                           f"within {team.capacity_kg:g} kg capacity, route {route.distance_m:g} m")
            return Recommendation(replace(team, robot=robot), route, tuple(reasons))
        reasons.append(f"{geometry}, no open route satisfying width, turns and keep-out")
    return Recommendation(None, None, tuple(reasons))
