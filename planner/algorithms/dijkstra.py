"""Time-optimal Dijkstra baseline, and the best-first loop it shares with A*."""

from __future__ import annotations

import heapq
import math
import time
from collections.abc import Callable, Collection, Iterable

from ..graph import PlanningGraph
from ..models import PlanResult


def best_first(
    graph: PlanningGraph, start: int, goals: Collection[int], bound: Callable[[int], float] | None = None
) -> tuple[list[int], int]:
    """Return (state path, settled states). Without a bound this is plain Dijkstra."""
    succ, cost, edge_of, node_of = graph.succ, graph.time, graph.state_edge, graph.state_node
    best = [math.inf] * graph.n_states
    parent = [-1] * graph.n_states
    settled = bytearray(graph.n_states)
    best[start] = 0.0
    queue = [(0.0, start)]
    expanded = 0
    while queue:
        state = heapq.heappop(queue)[1]
        if settled[state]:
            continue
        settled[state] = 1
        expanded += 1
        if node_of[state] in goals:
            path = [state]
            while path[-1] != start:
                path.append(parent[path[-1]])
            return path[::-1], expanded
        for nxt in succ[state]:
            total = best[state] + cost[edge_of[nxt]]
            if total < best[nxt]:
                best[nxt] = total
                parent[nxt] = state
                heapq.heappush(queue, (total + bound(node_of[nxt]) if bound else total, nxt))
    return [], expanded


class DijkstraPlanner:
    """Solves from scratch every time; replan() is a full recomputation."""

    name = "dijkstra"

    def __init__(self, graph: PlanningGraph, start: str, goal: str, arrived_from: str | None = None) -> None:
        graph.map.require_node(goal)
        self.graph = graph
        self.goal = goal
        self.goal_node = graph.node_index[goal]
        self.start = graph.start_state(start, arrived_from)

    def _bound(self) -> Callable[[int], float] | None:
        return None

    def plan(self) -> PlanResult:
        began = time.perf_counter_ns()
        path, expanded = best_first(self.graph, self.start, (self.goal_node,), self._bound())
        elapsed = time.perf_counter_ns() - began
        return self.graph.result(self.name, self.start, self.goal, path, expanded, elapsed)

    def replan(
        self, changed_edges: Iterable[int], start: str | None = None, arrived_from: str | None = None
    ) -> PlanResult:
        """Plan again after edge times changed and, optionally, the robot moved."""
        if start is not None:
            self.start = self.graph.start_state(start, arrived_from)
        return self.plan()
