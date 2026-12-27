"""Plain data structures shared by the loader, constraints, algorithms and CLI."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

# Rejection reason codes.
INSUFFICIENT_AISLE_WIDTH = "INSUFFICIENT_AISLE_WIDTH"
KEEP_OUT_ZONE = "KEEP_OUT_ZONE"
SWEPT_TURN_VIOLATION = "SWEPT_TURN_VIOLATION"
EDGE_BLOCKED = "EDGE_BLOCKED"


@dataclass(frozen=True)
class Node:
    id: str
    x: float
    y: float
    safe_hold: bool = True  # may a robot park here while it waits?
    label: str = ""


@dataclass(frozen=True)
class Edge:
    """A two-way aisle segment."""

    u: str
    v: str
    length_m: float
    aisle_width_m: float
    speed_limit_mps: float
    keep_out: bool = False
    blocked: bool = False
    kind: str = ""

    @property
    def id(self) -> str:
        return f"{self.u}-{self.v}"


@dataclass(frozen=True)
class KeepOutZone:
    id: str
    polygon: tuple[tuple[float, float], ...]
    label: str = ""


@dataclass(frozen=True)
class FabMap:
    name: str
    nodes: dict[str, Node]
    edges: tuple[Edge, ...]
    keep_out_zones: tuple[KeepOutZone, ...] = ()
    _index: dict[tuple[str, str], int] = field(init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        index = {}
        for i, edge in enumerate(self.edges):
            index[edge.u, edge.v] = index[edge.v, edge.u] = i
        object.__setattr__(self, "_index", index)

    def edge_index(self, u: str, v: str) -> int:
        try:
            return self._index[u, v]
        except KeyError:
            raise ValueError(f"no edge between {u!r} and {v!r} on map {self.name!r}") from None

    def edge_between(self, u: str, v: str) -> Edge:
        return self.edges[self.edge_index(u, v)]

    def require_node(self, node_id: str) -> Node:
        try:
            return self.nodes[node_id]
        except KeyError:
            known = ", ".join(sorted(self.nodes)[:30])
            raise ValueError(f"unknown node {node_id!r}; known nodes: {known}") from None


@dataclass(frozen=True)
class Robot:
    id: str
    name: str
    width_m: float
    length_m: float
    clearance_m: float
    max_speed_mps: float
    turn_diameter_m: float = 0.0
    source: str = ""

    @property
    def required_width_m(self) -> float:
        """W + 2c: the free width needed to drive straight."""
        return self.width_m + 2 * self.clearance_m

    @property
    def required_length_m(self) -> float:
        return self.length_m + 2 * self.clearance_m

    @property
    def swept_diameter_m(self) -> float:
        """D_turn = sqrt((W + 2c)^2 + (L + 2c)^2), or the declared value if larger."""
        diagonal = math.hypot(self.required_width_m, self.required_length_m)
        return max(diagonal, self.turn_diameter_m)


@dataclass(frozen=True)
class Violation:
    code: str
    location: str  # "U-V" for an edge, "U>V>W" for a turn
    message: str
    message_zh: str
    required_m: float | None = None
    available_m: float | None = None


@dataclass(frozen=True)
class ShortestPathReport:
    """Why the geometric shortest path is, or is not, usable by a robot."""

    path: tuple[str, ...]
    distance_m: float
    violations: tuple[Violation, ...]

    @property
    def rejected(self) -> bool:
        return bool(self.violations)


@dataclass(frozen=True)
class PlanResult:
    algorithm: str
    start: str
    goal: str
    path: tuple[str, ...]  # empty when infeasible
    distance_m: float  # inf when infeasible
    travel_time_s: float  # inf when infeasible
    expanded: int  # states settled by this solve only
    solve_ms: float  # search and path extraction only

    @property
    def feasible(self) -> bool:
        return bool(self.path)


@dataclass(frozen=True)
class Blockage:
    u: str
    v: str
    clearing_time_s: float | None = None  # None: unknown or permanent
