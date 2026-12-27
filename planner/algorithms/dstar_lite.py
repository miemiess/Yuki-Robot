"""D* Lite (Koenig & Likhachev, 2002, optimized version) on the shared state graph.

The search runs backwards from the goal, so g[s] is the time-to-go from state s and
stays valid while the robot moves. After an edge change only the states whose rhs
depended on that edge are touched, and the repair spreads no further than needed.
"""

from __future__ import annotations

import heapq
import math
import time
from collections.abc import Iterable

from ..graph import PlanningGraph
from ..models import PlanResult

INF = math.inf


class DStarLitePlanner:
    name = "dstar_lite"

    def __init__(self, graph: PlanningGraph, start: str, goal: str, arrived_from: str | None = None) -> None:
        graph.map.require_node(goal)
        self.graph = graph
        self.goal = goal
        self.goal_node = graph.node_index[goal]
        self.start = graph.start_state(start, arrived_from)
        self._planned = False

    # -- public interface ------------------------------------------------------------

    def plan(self) -> PlanResult:
        """Initial solve; discards any earlier search tree."""
        began = time.perf_counter_ns()
        n = self.graph.n_states
        self.g = [INF] * n
        self.rhs = [INF] * n
        self.queue: list[tuple[float, float, int]] = []
        self.queued: dict[int, tuple[float, float]] = {}  # live key; other heap entries are stale
        self.km = 0.0
        # Arriving at the goal from any side is a success, so there are several goal states.
        for state, node in enumerate(self.graph.state_node):
            if node == self.goal_node:
                self.rhs[state] = 0.0
                self._sync_queue(state)
        self._planned = True
        path, expanded = self._solve()
        return self._result(path, expanded, began)

    def replan(
        self, changed_edges: Iterable[int], start: str | None = None, arrived_from: str | None = None
    ) -> PlanResult:
        """Repair the previous tree after edge times changed and, optionally, the robot moved.

        `changed_edges` must list every edge whose time changed since the last solve.
        """
        if not self._planned:
            raise RuntimeError("call plan() before replan()")
        new_start = self.start if start is None else self.graph.start_state(start, arrived_from)
        began = time.perf_counter_ns()
        graph = self.graph
        if new_start != self.start:
            self.km += graph.lower_bound(graph.state_node[self.start], graph.state_node[new_start])
            self.start = new_start
            self._recompute(new_start)
        for edge in changed_edges:
            for state in graph.edge_states[edge]:
                for before in self._predecessors(state):
                    self._recompute(before)
        path, expanded = self._solve()
        return self._result(path, expanded, began)

    # -- D* Lite internals -------------------------------------------------------------

    def _result(self, path: list[int], expanded: int, began: int) -> PlanResult:
        elapsed = time.perf_counter_ns() - began
        return self.graph.result(self.name, self.start, self.goal, path, expanded, elapsed)

    def _predecessors(self, state: int) -> list[int]:
        """Headed predecessors, plus the start itself when it has no heading yet."""
        found = self.graph.pred[state]
        if self.graph.state_from[self.start] == -1 and self.graph.state_from[state] == self.start:
            return [*found, self.start]
        return found

    def _key(self, state: int) -> tuple[float, float]:
        g, rhs, node_of = self.g[state], self.rhs[state], self.graph.state_node
        cost = g if g < rhs else rhs
        return cost + self.graph.lower_bound(node_of[self.start], node_of[state]) + self.km, cost

    def _sync_queue(self, state: int) -> None:
        """Queue the state if it is inconsistent, otherwise drop it."""
        if self.g[state] != self.rhs[state]:
            key = self._key(state)
            if self.queued.get(state) != key:
                self.queued[state] = key
                heapq.heappush(self.queue, (*key, state))
        else:
            self.queued.pop(state, None)

    def _recompute(self, state: int) -> None:
        """UpdateVertex: refresh rhs from all successors."""
        graph = self.graph
        if graph.state_node[state] != self.goal_node:
            g, cost, edge_of = self.g, graph.time, graph.state_edge
            self.rhs[state] = min((cost[edge_of[t]] + g[t] for t in graph.succ[state]), default=INF)
        self._sync_queue(state)

    def _solve(self) -> tuple[list[int], int]:
        """ComputeShortestPath, then read the route off the repaired tree."""
        graph, g, rhs = self.graph, self.g, self.rhs
        queue, queued = self.queue, self.queued
        node_of, edge_of, cost = graph.state_node, graph.state_edge, graph.time
        start, km = self.start, self.km
        expanded = 0
        while queue:
            k1, k2, state = queue[0]
            if queued.get(state) != (k1, k2):
                heapq.heappop(queue)  # stale entry
                continue
            to_go = min(g[start], rhs[start])
            if (k1, k2) >= (to_go + km, to_go) and rhs[start] <= g[start]:
                break
            heapq.heappop(queue)
            del queued[state]
            if km and (k1, k2) < self._key(state):  # key grew because the robot moved
                self._sync_queue(state)
                continue
            expanded += 1
            if g[state] > rhs[state]:
                g[state] = rhs[state]
                if edge_of[state] == -1:
                    continue  # nothing leads into a state without a heading
                through = cost[edge_of[state]] + g[state]
                for before in self._predecessors(state):
                    if through < rhs[before] and node_of[before] != self.goal_node:
                        rhs[before] = through
                        self._sync_queue(before)
            else:
                old = g[state]
                g[state] = INF
                self._recompute(state)
                if edge_of[state] == -1:
                    continue
                through = cost[edge_of[state]] + old
                for before in self._predecessors(state):
                    if rhs[before] == through:
                        self._recompute(before)
        return self._route(), expanded

    def _route(self) -> list[int]:
        graph, g = self.graph, self.g
        if self.rhs[self.start] == INF:
            return []
        path = [self.start]
        while graph.state_node[path[-1]] != self.goal_node:
            path.append(min(graph.succ[path[-1]], key=lambda t: graph.time[graph.state_edge[t]] + g[t]))
        return path
