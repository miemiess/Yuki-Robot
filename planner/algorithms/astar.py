"""Time-weighted A* with the admissible bound h(n) = d_euclid(n, goal) / v_max."""

from __future__ import annotations

from collections.abc import Callable

from .dijkstra import DijkstraPlanner


class AStarPlanner(DijkstraPlanner):
    name = "astar"

    def _bound(self) -> Callable[[int], float]:
        goal, lower_bound = self.goal_node, self.graph.lower_bound
        return lambda node: lower_bound(node, goal)
