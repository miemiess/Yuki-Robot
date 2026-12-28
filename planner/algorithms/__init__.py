"""Dijkstra, A*, D* Lite and Corridor-Contracted ALT A* behind one interface.

    planner = make_planner("dstar_lite", graph, start, goal)
    first = planner.plan()
    changed = graph.block("A2", "A3")
    second = planner.replan([changed], start="A2", arrived_from="A1")
"""

from __future__ import annotations

from collections.abc import Callable

from ..graph import PlanningGraph
from .adaptive import adaptive_planner, bind_adaptive_backend
from .astar import AStarPlanner
from .corridor_alt import CorridorAltPlanner
from .dijkstra import DijkstraPlanner
from .dstar_lite import DStarLitePlanner

# The three algorithms compared by /api/compare, the web page and benchmarks.run_all.
ALGORITHMS = {p.name: p for p in (DijkstraPlanner, AStarPlanner, DStarLitePlanner)}
# Everything make_planner and the CLI accept. corridor_alt has its own benchmark
# (benchmarks.benchmark_speed_ace) and builds an index on first use of a graph.
PlannerFactory = Callable[[PlanningGraph, str, str, str | None], DijkstraPlanner | DStarLitePlanner]
PLANNERS: dict[str, PlannerFactory] = {
    **ALGORITHMS, CorridorAltPlanner.name: CorridorAltPlanner, "auto": adaptive_planner,
}


def make_planner(
    name: str | PlannerFactory, graph: PlanningGraph, start: str, goal: str, arrived_from: str | None = None
) -> DijkstraPlanner | DStarLitePlanner:
    """Use a registered algorithm or a caller-supplied planner factory."""
    if not isinstance(name, str):
        return name(graph, start, goal, arrived_from)
    try:
        planner = PLANNERS[name]
    except KeyError:
        raise ValueError(f"unknown algorithm {name!r}; choose from {', '.join(PLANNERS)}") from None
    if planner is adaptive_planner:
        # Skip the registry adapter once the graph's backend is known.
        try:
            planner = graph._adaptive_backend  # type: ignore[attr-defined]  # bound lazily
        except AttributeError:
            planner = bind_adaptive_backend(graph)
    return planner(graph, start, goal, arrived_from)
