"""Choose the search graph once per immutable planning topology."""

from __future__ import annotations

import heapq
import math
import sys
import time
from collections.abc import Iterable
from fractions import Fraction
from weakref import WeakKeyDictionary

from ..graph import HEURISTIC_SCALE, PlanningGraph
from ..models import PlanResult
from .astar import AStarPlanner
from .corridor_alt import FINITE, TIE_TOLERANCE_S, CorridorAltPlanner, CorridorIndex
from .dijkstra import DijkstraPlanner

MIN_NODES = 128
_lattice_limits: WeakKeyDictionary[CorridorIndex, float] = WeakKeyDictionary()


def _choose_backend(graph: PlanningGraph) -> type[DijkstraPlanner]:
    nodes = len(graph.node_ids)
    if nodes < MIN_NODES:
        return AStarPlanner
    # The same test that CorridorIndex uses for a bidirectional through node.
    # Count approaches eliminated by contraction relative to the usable edges,
    # before building hubs or computing any landmark distances.
    succ = graph.succ
    usable = graph.n_states - nodes
    if usable:
        through = 0
        # Directed states are consecutive pairs, relative to the node count.
        for leaving in succ[:nodes]:
            if len(leaving) == 2:
                a, b = leaving
                reverse_a = nodes + ((a - nodes) ^ 1)
                reverse_b = nodes + ((b - nodes) ^ 1)
                through += b in succ[reverse_a] and a in succ[reverse_b]
        if 5 * through >= usable:  # at least 40% fewer corridor moves before ring anchors
            return _PreciseCorridorPlanner
    return AStarPlanner


def bind_adaptive_backend(graph: PlanningGraph) -> type[DijkstraPlanner]:
    """Bind the factory to this topology, independently of live edge times."""
    planner = _choose_backend(graph)
    # Store only the class. Graph snapshots can inherit this choice without
    # inheriting a mutable corridor index or a query's state.
    setattr(graph, "_adaptive_backend", planner)
    return planner


def adaptive_planner(
    graph: PlanningGraph, start: str, goal: str, arrived_from: str | None = None,
) -> DijkstraPlanner:
    """Return the selected backend. Results identify the algorithm that ran."""
    planner = getattr(graph, "_adaptive_backend", None)
    if planner is None:
        planner = bind_adaptive_backend(graph)
    return planner(graph, start, goal, arrived_from)


class _PreciseCorridorPlanner(CorridorAltPlanner):
    def __init__(self, graph: PlanningGraph, start: str, goal: str, arrived_from: str | None = None) -> None:
        super().__init__(graph, start, goal, arrived_from)
        limit = _lattice_limits.get(self.index)
        if limit is None:
            limit = _lattice_limits[self.index] = _lattice_limit(self.index)
        self._lattice_limit = limit

    def _solve(self, changed_edges: Iterable[int]) -> PlanResult:
        graph, index = self.graph, self.index
        began = time.perf_counter_ns()
        index.sync(graph.time, changed_edges)
        xy = graph.xy[self.goal_node]
        limit = self._lattice_limit
        if limit and (not index.off_base or all(index.seen[i] == math.inf for i in index.off_base)):
            path, expanded = index.solve(self.start, self.goal_node, xy)
            elapsed = time.perf_counter_ns() - began
            result = graph.result(self.name, self.start, self.goal, path, expanded, elapsed)
            # Nearby routes on the same lattice point may differ from binary
            # conversion of the mapped costs and rounding the reported sum.
            if result.travel_time_s <= limit or not result.feasible:
                return result
        path, expanded = _search(index, self.start, self.goal_node, xy)
        elapsed = time.perf_counter_ns() - began
        return graph.result(self.name, self.start, self.goal, path, expanded, elapsed)


def _lattice_limit(index: CorridorIndex) -> float:
    """Certify when the legacy ALT tie shortcut can only skip equivalent routes.

    Common mapped travel times are close to rationals with small denominators.
    Distinct rational path costs differ by at least one common tick. The tick
    must dominate the legacy cutoff and worst-case rounding of path, landmark
    and priority sums. The actual ETA then bounds the remaining error between
    expressions of the *same* lattice point. Return a safe ETA ceiling, or zero
    when the certificate fails. Speed overrides use strict search.
    """
    if sys.version_info < (3, 12):  # graph.result uses compensated float sum from 3.12
        return 0.0
    costs = {time for time, corridor in zip(index.base, index.corridor_of) if corridor >= 0}
    if not costs or len(costs) > 32 or not all(math.isfinite(cost) for cost in costs):
        return 0.0
    fractions = [Fraction(cost) for cost in costs]
    nominal = [cost.limit_denominator(1000) for cost in fractions]
    if not all(nominal):
        return 0.0
    tick = 1 / math.lcm(*(cost.denominator for cost in nominal))
    relative = float(max(abs(cost - approx) / cost for cost, approx in zip(fractions, nominal)))
    budget = 2 * sum(index.base)  # any simple heading path uses each edge at most twice
    roundoff = 8 * len(index.state_node) * math.ulp(budget)
    # Leave a margin for both candidate and incumbent, including comparisons
    # in Dijkstra and the ALT landmark arithmetic.
    if tick <= TIE_TOLERANCE_S + 4 * relative * budget + roundoff:
        return 0.0
    # For normal etas ulp(eta) <= eta * epsilon. Bound both route sums in
    # advance, leaving a margin for rounding when computing this ceiling.
    error_per_second = math.nextafter(relative + sys.float_info.epsilon, math.inf)
    return math.nextafter(5e-13 / error_per_second, 0.0)


def _search(index: CorridorIndex, start: int, goal: int, xy: tuple[float, float]) -> tuple[list[int], int]:
    """ALT on the shared index, without dropping sub-100 ps improvements.

    Keep the index's legal hub equivalences, endpoint attachments and
    turn-backs. Bias heuristic values down to allow for rounding of landmark
    distances and the subtraction of two potentials.
    """
    if index.state_node[start] == goal:
        return [start], 1
    inf = math.inf
    length, hub_of, rows = index.length, index.hub_of, index.rows
    place = index.place[goal]
    final_states: dict[int, list[int]] = {}
    ratio = min(index.ratio.values(), default=1.0)
    if place is None:
        exits = index.goal_exits[goal]
        target = index.goal_row.get(goal)
    else:
        exits = {}
        target = None
        move, at = place
        for move, at in (place, (move ^ 1, length[move] - at)):
            if not index.entered_by[move]:
                continue
            cost = index._drive(move, 0, at)
            for hub in index.entered_by[move]:
                if cost < exits.get(hub, inf):
                    exits[hub], final_states[hub] = cost, index.states[move][:at]
        for hub, cost in exits.items():
            row = [p - cost / ratio for p in rows[hub]]
            target = row if target is None else list(map(max, target, row))

    seed_states: dict[int, list[int]] = {}
    best = [inf] * index.n_hubs
    incumbent, direct = inf, []
    if (hub := hub_of[start]) >= 0:
        best[hub], seed_states[hub] = 0.0, []
    else:
        for spent, states, move, at in index._legs(start):
            if place is not None and place[0] // 2 == move // 2:
                end = place[1] if place[0] == move else length[move] - place[1]
                if end > at:
                    cost = spent + index._drive(move, at, end)
                    if cost < incumbent:
                        incumbent, direct = cost, states + index.states[move][at:end]
            hub = hub_of[index.states[move][-1]]
            if hub >= 0:
                cost = spent + index._drive(move, at, length[move])
                if cost < best[hub]:
                    best[hub], seed_states[hub] = cost, states + index.states[move][at:]

    if not exits or not seed_states:
        return ([start, *direct] if direct else []), 0

    chosen = []
    if target:
        first_row = rows[next(iter(seed_states))]
        available = (i for i, value in enumerate(target) if abs(value) < FINITE)
        strongest = sorted(available, key=lambda i: first_row[i] - target[i], reverse=True)[:4]
        # Subtract a rounding allowance relative to both operands of the
        # landmark bound, where cancellation can magnify relative error.
        allowance = math.ulp(max(abs(target[i]) for i in strongest)) * (index.n_hubs + 2) if strongest else 0.0
        chosen = [(index.columns[i], target[i] + allowance) for i in strongest]
    chosen += [(index.no_bound, 0.0)] * (4 - len(chosen))
    (p1, t1), (p2, t2), (p3, t3), (p4, t4) = chosen
    gx, gy = xy
    hub_xy, speed_scale = index.hub_xy, HEURISTIC_SCALE / index.v_max

    def bound(hub: int) -> float:
        x, y = hub_xy[hub]
        landmark = max(p1[hub] - t1, p2[hub] - t2, p3[hub] - t3, p4[hub] - t4) * ratio
        return max(landmark, math.hypot(x - gx, y - gy) * speed_scale)

    parents = [-1] * index.n_hubs
    via = [0] * index.n_hubs
    estimates = [-1.0] * index.n_hubs
    queue = []
    for hub in seed_states:
        estimates[hub] = bound(hub)
        heapq.heappush(queue, (best[hub] + estimates[hub], -best[hub], hub))
    expanded, finish = 0, -1
    links, weight = index.links, index.weight
    while queue:
        score, negative_spent, hub = heapq.heappop(queue)
        if score >= incumbent:
            break
        spent = -negative_spent
        if spent > best[hub]:
            continue
        expanded += 1
        if hub in exits and (cost := spent + exits[hub]) < incumbent:
            incumbent, finish = cost, hub
        for nxt, move in links[hub]:
            cost = spent + weight[move]
            if cost < best[nxt]:
                h = estimates[nxt]
                if h < 0.0:
                    h = estimates[nxt] = bound(nxt)
                score = cost + h
                if score < incumbent:
                    best[nxt], parents[nxt], via[nxt] = cost, hub, move
                    heapq.heappush(queue, (score, -cost, nxt))

    if finish < 0:
        return ([start, *direct] if direct else []), expanded
    moves = []
    hub = finish
    while parents[hub] >= 0:
        moves.append(via[hub])
        hub = parents[hub]
    path = [start, *seed_states[hub]]
    for move in reversed(moves):
        if move < index.turn_base:
            path.extend(index.states[move])
        else:
            move -= index.turn_base
            turn = index.turn_at[move][1]
            path.extend(index.states[move][:turn])
            path.extend(index.states[move ^ 1][length[move] - turn:])
    path.extend(final_states.get(finish, ()))
    return path, expanded
