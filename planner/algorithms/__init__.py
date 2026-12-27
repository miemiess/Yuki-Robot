"""Dijkstra, A* and D* Lite behind one interface.

    planner = make_planner("dstar_lite", graph, start, goal)
    first = planner.plan()
    changed = graph.block("A2", "A3")
    second = planner.replan([changed], start="A2", arrived_from="A1")
"""

from __future__ import annotations

from ..graph import PlanningGraph
from .astar import AStarPlanner
from .dijkstra import DijkstraPlanner
from .dstar_lite import DStarLitePlanner

ALGORITHMS = {p.name: p for p in (DijkstraPlanner, AStarPlanner, DStarLitePlanner)}


def make_planner(
    name: str, graph: PlanningGraph, start: str, goal: str, arrived_from: str | None = None
) -> DijkstraPlanner | DStarLitePlanner:
    try:
        planner = ALGORITHMS[name]
    except KeyError:
        raise ValueError(f"unknown algorithm {name!r}; choose from {', '.join(ALGORITHMS)}") from None
    return planner(graph, start, goal, arrived_from)
