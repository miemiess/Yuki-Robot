"""The robot-specific search graph shared by all three algorithms.

Whether a turn is legal depends on the aisle the robot came from, so a search over
plain nodes can return an illegal route or miss a legal one. The search state is
therefore "at node v, having arrived from u", one state per directed edge, plus one
"no heading yet" state per node for fresh starts. Static violations are pruned here,
once per map and robot. Blockages and speed changes only alter edge times.
"""

from __future__ import annotations

import math

from .constraints import ConstraintValidator
from .models import FabMap, PlanResult, Robot, Violation

# Shrinks the heuristic by one part in 1e9 so that rounding can never make it
# overestimate. D* Lite compares keys that tie exactly along a straight aisle.
HEURISTIC_SCALE = 1 - 1e-9


class PlanningGraph:
    def __init__(self, fab_map: FabMap, robot: Robot) -> None:
        self.map = fab_map
        self.robot = robot
        self.validator = ConstraintValidator(fab_map, robot)
        self.node_ids = list(fab_map.nodes)
        self.node_index = {node_id: i for i, node_id in enumerate(self.node_ids)}
        self.xy = [(n.x, n.y) for n in fab_map.nodes.values()]
        self.rejected_edges: dict[int, list[Violation]] = {}

        # Edge times in seconds; inf means blocked. This is the only mutable part.
        self.time = [math.inf if e.blocked else self._time(e.length_m, e.speed_limit_mps) for e in fab_map.edges]

        # States 0..n-1 have no heading; the rest are directed edges.
        n = len(self.node_ids)
        self.state_node = list(range(n))
        self.state_from = [-1] * n
        self.state_edge = [-1] * n
        self.edge_states: list[tuple[int, ...]] = []
        leaving: list[list[int]] = [[] for _ in range(n)]
        for i, edge in enumerate(fab_map.edges):
            violations = self.validator.check_edge(edge)
            if violations:
                self.rejected_edges[i] = violations
                self.edge_states.append(())
                continue
            u, v = self.node_index[edge.u], self.node_index[edge.v]
            first = len(self.state_node)
            self.state_node += (v, u)
            self.state_from += (u, v)
            self.state_edge += (i, i)
            self.edge_states.append((first, first + 1))
            leaving[u].append(first)
            leaving[v].append(first + 1)

        self.n_states = len(self.state_node)
        self.succ: list[list[int]] = [list(states) for states in leaving]
        # Predecessors that carry a heading; D* Lite adds a fresh start itself.
        self.pred: list[list[int]] = [[] for _ in range(self.n_states)]
        for s in range(n, self.n_states):
            prev, at = self.node_ids[self.state_from[s]], self.node_ids[self.state_node[s]]
            allowed = [
                t
                for t in leaving[self.state_node[s]]
                if not self.validator.check_turn(prev, at, self.node_ids[self.state_node[t]])
            ]
            self.succ.append(allowed)
            for t in allowed:
                self.pred[t].append(s)

    def _time(self, length_m: float, limit_mps: float) -> float:
        return length_m / min(self.robot.max_speed_mps, limit_mps)

    # -- dynamic changes; each returns the edge index to pass to replan() ------------

    def block(self, u: str, v: str) -> int:
        index = self.map.edge_index(u, v)
        self.time[index] = math.inf
        return index

    def set_speed_limit(self, u: str, v: str, limit_mps: float) -> int:
        """Set a temporary speed limit. This also reopens a blocked edge."""
        if not (math.isfinite(limit_mps) and limit_mps > 0):
            raise ValueError("limit_mps must be a positive number")
        index = self.map.edge_index(u, v)
        self.time[index] = self._time(self.map.edges[index].length_m, limit_mps)
        return index

    def unblock(self, u: str, v: str) -> int:
        """Reopen an edge at its mapped speed limit."""
        return self.set_speed_limit(u, v, self.map.edge_between(u, v).speed_limit_mps)

    def blocked_edges(self) -> set[int]:
        return {i for i, t in enumerate(self.time) if t == math.inf}

    # -- helpers for the algorithms --------------------------------------------------

    def start_state(self, node: str, arrived_from: str | None = None) -> int:
        self.map.require_node(node)
        if arrived_from is None:
            return self.node_index[node]
        index = self.map.edge_index(arrived_from, node)
        for state in self.edge_states[index]:
            if self.state_node[state] == self.node_index[node]:
                return state
        reasons = "; ".join(v.message for v in self.rejected_edges[index])
        raise ValueError(f"{self.robot.id} cannot have arrived from {arrived_from!r}: {reasons}")

    def lower_bound(self, a: int, b: int) -> float:
        """Admissible and consistent travel-time bound: straight line at top speed."""
        (ax, ay), (bx, by) = self.xy[a], self.xy[b]
        return math.hypot(ax - bx, ay - by) / self.robot.max_speed_mps * HEURISTIC_SCALE

    def result(
        self, algorithm: str, start: int, goal: str, states: list[int], expanded: int, elapsed_ns: int
    ) -> PlanResult:
        edges = [self.state_edge[s] for s in states[1:]]
        return PlanResult(
            algorithm=algorithm,
            start=self.node_ids[self.state_node[start]],
            goal=goal,
            path=tuple(self.node_ids[self.state_node[s]] for s in states),
            distance_m=sum(self.map.edges[e].length_m for e in edges) if states else math.inf,
            travel_time_s=sum(self.time[e] for e in edges) if states else math.inf,
            expanded=expanded,
            solve_ms=elapsed_ns / 1e6,
        )
