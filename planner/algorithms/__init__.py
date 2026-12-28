"""Dijkstra, A*, D* Lite and Corridor-Contracted ALT A* behind one interface.

    planner = make_planner("dstar_lite", graph, start, goal)
    first = planner.plan()
    changed = graph.block("A2", "A3")
    second = planner.replan([changed], start="A2", arrived_from="A1")
"""

from __future__ import annotations

from ..graph import PlanningGraph
from .astar import AStarPlanner
from .corridor_alt import CorridorAltPlanner
from .dijkstra import DijkstraPlanner
from .dstar_lite import DStarLitePlanner

# The three algorithms compared by /api/compare, the web page and benchmarks.run_all.
ALGORITHMS = {p.name: p for p in (DijkstraPlanner, AStarPlanner, DStarLitePlanner)}
# Everything make_planner and the CLI accept. corridor_alt has its own benchmark
# (benchmarks.benchmark_speed_ace) and builds an index on first use of a graph.
PLANNERS = {**ALGORITHMS, CorridorAltPlanner.name: CorridorAltPlanner}


def make_planner(
    name: str, graph: PlanningGraph, start: str, goal: str, arrived_from: str | None = None
) -> DijkstraPlanner | DStarLitePlanner:
    try:
        planner = PLANNERS[name]
    except KeyError:
        raise ValueError(f"unknown algorithm {name!r}; choose from {', '.join(PLANNERS)}") from None
    return planner(graph, start, goal, arrived_from)
