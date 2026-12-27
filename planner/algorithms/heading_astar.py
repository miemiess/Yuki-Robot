"""A* on the shared arrival-state graph, with explicit rotation time."""

from __future__ import annotations

import heapq
import math
import sys
import time
from dataclasses import replace

from ..graph import PlanningGraph
from ..models import PlanResult
from .astar import AStarPlanner


class HeadingAStarPlanner(AStarPlanner):
    """Minimize drive time plus stationary rotation time at constant angular speed."""

    name = "heading_astar"

    def __init__(
        self,
        graph: PlanningGraph,
        start: str,
        goal: str,
        arrived_from: str | None = None,
        *,
        angular_speed_rad_s: float,
    ) -> None:
        if (
            isinstance(angular_speed_rad_s, bool)
            or not isinstance(angular_speed_rad_s, (int, float))
            or not 0 < angular_speed_rad_s <= sys.float_info.max
            or not math.isfinite(math.pi / angular_speed_rad_s)
        ):
            raise ValueError("angular_speed_rad_s must be positive and give a finite half-turn time")
        super().__init__(graph, start, goal, arrived_from)

        # Reuse the statically legal transitions. Only the drive times change on replans.
        angle = graph.validator.turn_angle
        node_of, names = graph.state_node, graph.node_ids
        self._moves: list[tuple[tuple[int, float], ...]] = []
        for state, successors in enumerate(graph.succ):
            previous = graph.state_from[state]
            if previous == -1:
                self._moves.append(tuple((nxt, 0.0) for nxt in successors))
                continue
            origin = names[previous]
            at = names[node_of[state]]
            self._moves.append(tuple(
                (nxt, angle(origin, at, names[node_of[nxt]]) / angular_speed_rad_s)
                for nxt in successors
            ))

    def plan(self) -> PlanResult:
        began = time.perf_counter_ns()
        graph, start, goal = self.graph, self.start, self.goal_node
        node_of, edge_of, drive = graph.state_node, graph.state_edge, graph.time
        bound = self._bound()
        best = [math.inf] * graph.n_states
        parent = [-1] * graph.n_states
        settled = bytearray(graph.n_states)
        best[start] = 0.0
        queue = [(0.0, start)]
        expanded = 0
        states = []
        total_time = math.inf

        while queue:
            _, state = heapq.heappop(queue)
            if settled[state]:
                continue
            settled[state] = 1
            expanded += 1
            if node_of[state] == goal:
                total_time = best[state]
                states = [state]
                while states[-1] != start:
                    states.append(parent[states[-1]])
                states.reverse()
                break
            for nxt, turn_time in self._moves[state]:
                total = best[state] + (drive[edge_of[nxt]] + turn_time)
                if total < best[nxt]:
                    best[nxt] = total
                    parent[nxt] = state
                    heapq.heappush(queue, (total + bound(node_of[nxt]), nxt))

        elapsed = time.perf_counter_ns() - began
        result = graph.result(self.name, start, self.goal, states, expanded, elapsed)
        return replace(result, travel_time_s=total_time)
