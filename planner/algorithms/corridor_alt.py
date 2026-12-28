"""Corridor-contracted ALT A*: exact time-optimal search on a much smaller graph.

    planner = CorridorAltPlanner(graph, start, goal)      # same interface as the others
    first = planner.plan()
    second = planner.replan([graph.block("A2", "A3")], start="A2", arrived_from="A1")

Offline, once per PlanningGraph (one map and one robot), `CorridorIndex` builds:

1. Corridors. A node with exactly two usable aisles that can be driven straight through
   both ways is interior; a node with one usable aisle is a tip. Everything else is a
   junction. Each run of aisles between junctions or tips becomes one corridor. A node
   whose through turn breaks the swept-turn rule stays a junction, so no illegal turn is
   ever hidden inside a corridor.
2. Hubs. The shared graph has one state per arrival direction, because a turn may be
   legal from one aisle and not from another. States at a junction with the same set of
   legal departures have the same future, so they are merged into one hub. States with
   different legal departures stay apart, which keeps every turn rule exact.
3. Turn-backs. Reversing inside a corridor or at a tip can be the only way to line up for
   a tight turn. Each corridor mouth keeps its cheapest legal turn-back as a move.
4. Landmarks. Farthest-point junctions L with exact travel times to and from every hub.

Online, a start or goal inside a corridor is attached to the corridor's two ends, and A*
runs over the hubs with h = max(straight line / v_max, landmark bounds).

Why the bounds survive blockages without recomputation: with P(x) = -d(L, x) or
P(x) = d(x, L) on the unblocked map, the triangle inequality gives P(x) - P(y) <= d(x, y).
Blocking or slowing an aisle can only increase d(x, y), so the bound stays admissible. A
temporary limit above the mapped one can shorten times to no less than r times the mapped
ones, r = min(now / mapped); the landmark bounds are then multiplied by r.
Only the corridors that contain a changed aisle are summed again.
"""

from __future__ import annotations

import heapq
import math
import time
from collections.abc import Iterable
from operator import sub
from weakref import WeakKeyDictionary

from ..graph import PlanningGraph
from ..models import PlanResult
from .dijkstra import DijkstraPlanner

INF = math.inf
# Stop once nothing left can improve the route by more than this. It absorbs the rounding
# of summed times and lets A* skip routes that tie with the one already found.
TIE_TOLERANCE_S = 1e-10
UNREACHABLE = 1e18  # stands in for inf in the landmark tables, where inf - inf would be nan
FINITE = 1e17
CHUNK = 256


def landmark_count(junctions: int) -> int:
    return min(16, max(4, junctions // 16))


class CorridorIndex:
    """Everything precomputed for one PlanningGraph, plus the live corridor times.

    A move is a corridor direction m (2c or 2c + 1; m ^ 1 is the opposite one), or
    `turn_base + m` for driving into m, turning back and leaving where it came in.
    Positions along m run from 0 at its tail to `length[m]` at its head.

    The index follows graph.time by itself, so all planners on a graph can share it. Like
    the graph's own edge times it is not safe to use from several threads at once.
    """

    def __init__(self, graph: PlanningGraph, landmarks: int | None = None) -> None:
        began = time.perf_counter_ns()
        self.succ = graph.succ
        self.state_node = graph.state_node
        self.n_nodes = len(graph.node_ids)
        self.v_max = graph.robot.max_speed_mps
        # Mapped times without any blockage: the reference for the landmark tables.
        self.base = [e.length_m / min(self.v_max, e.speed_limit_mps) for e in graph.map.edges]
        self.seen = list(self.base)
        self.off_base: set[int] = set()  # aisles whose time currently differs from the map
        self.ratio: dict[int, float] = {}  # aisles currently faster than mapped

        self._find_corridors(graph)
        self._find_hubs(graph)
        self.weight = [INF] * (2 * self.turn_base)
        for corridor in range(self.turn_base // 2):
            self._reweigh(corridor)
        if landmarks is None:
            landmarks = landmark_count(sum(self.junction))
        self._find_landmarks(landmarks)
        self.refreshed_corridors = 0  # how many corridors live changes have re-summed so far
        self.sync(graph.time)
        # Share the float objects with graph.time: comparing the two lists then takes the
        # identity shortcut and costs a few microseconds even on thousands of aisles.
        self.seen = list(graph.time)
        self.refreshed_corridors = 0
        self.build_ms = (time.perf_counter_ns() - began) / 1e6

    # -- offline: corridors ------------------------------------------------------------

    def _find_corridors(self, graph: PlanningGraph) -> None:
        succ, node_of, n = self.succ, self.state_node, self.n_nodes
        reverse = [-1] * graph.n_states
        for pair in graph.edge_states:
            if pair:
                reverse[pair[0]], reverse[pair[1]] = pair[1], pair[0]

        def passes(node: int) -> bool:
            if len(succ[node]) != 2:
                return False
            a, b = succ[node]
            return b in succ[reverse[a]] and a in succ[reverse[b]]

        self.junction = [len(succ[v]) != 1 and not passes(v) for v in range(n)]
        interior = [len(succ[v]) == 2 and not self.junction[v] for v in range(n)]
        self.states: list[list[int]] = []  # per direction: arrival state at positions 1..length
        self.move_of = [-1] * graph.n_states  # state -> direction and position it belongs to
        self.position = [0] * graph.n_states

        def trace_from(anchor: int) -> None:
            for first in succ[anchor]:
                if self.move_of[first] != -1:
                    continue
                run = [first]
                while interior[node_of[run[-1]]]:
                    a, b = succ[node_of[run[-1]]]
                    run.append(b if a == reverse[run[-1]] else a)
                for states in (run, [reverse[s] for s in reversed(run)]):
                    for i, state in enumerate(states, 1):
                        self.move_of[state], self.position[state] = len(self.states), i
                    self.states.append(states)

        for v in range(n):
            if not interior[v]:
                trace_from(v)
        for v in range(n):
            if interior[v] and self.move_of[succ[v][0]] == -1:  # a closed ring without any junction
                self.junction[v], interior[v] = True, False
                trace_from(v)

        self.turn_base = len(self.states)
        self.length = [len(states) for states in self.states]
        self.edges = [[graph.state_edge[s] for s in states] for states in self.states]
        self.corridor_of = [-1] * len(graph.map.edges)
        for move in range(0, self.turn_base, 2):
            for edge in self.edges[move]:
                self.corridor_of[edge] = move // 2

        # turn_at[m][i]: first position >= i where a robot driving along m may turn back
        # (0 if none). Turning at a junction is a normal hub move and is not listed.
        self.turn_at: list[list[int]] = []
        for states in self.states:
            nearest, found = [0] * (len(states) + 1), 0
            for i in range(len(states), 0, -1):
                state = states[i - 1]
                if not self.junction[node_of[state]] and reverse[state] in succ[state]:
                    found = i
                nearest[i] = found
            self.turn_at.append(nearest)

        # Where a non-junction node sits: (direction, position). Isolated nodes are junctions.
        self.place: list[tuple[int, int] | None] = [None] * n
        for v in range(n):
            if not self.junction[v]:
                leaving = succ[v][0]
                self.place[v] = self.move_of[leaving], self.position[leaving] - 1

    # -- offline: hubs -----------------------------------------------------------------

    def _find_hubs(self, graph: PlanningGraph) -> None:
        succ, node_of, n = self.succ, self.state_node, self.n_nodes
        self.hub_of = [-1] * graph.n_states
        self.hub_xy: list[tuple[float, float]] = []
        self.hub_node: list[int] = []
        departures: list[tuple[int, ...]] = []
        arrivals: list[list[int]] = [[] for _ in range(n)]
        for state in range(n, graph.n_states):
            arrivals[node_of[state]].append(state)
        for v in range(n):
            if not self.junction[v]:
                continue
            groups: dict[tuple[int, ...], int] = {}
            for state in (v, *arrivals[v]):
                key = tuple(sorted(succ[state]))
                if key not in groups:
                    groups[key] = len(departures)
                    departures.append(key)
                    self.hub_node.append(v)
                    self.hub_xy.append(graph.xy[v])
                self.hub_of[state] = groups[key]

        self.n_hubs = len(departures)
        self.entered_by: list[list[int]] = [[] for _ in range(self.turn_base)]
        self.links: list[tuple[tuple[int, int], ...]] = []  # per hub: (next hub, move)
        for hub, leaving in enumerate(departures):
            links = []
            for first in leaving:
                move = self.move_of[first]
                self.entered_by[move].append(hub)
                target = self.hub_of[self.states[move][-1]]
                if target not in (-1, hub):
                    links.append((target, move))
                if self.turn_at[move][1]:
                    # Turning back only helps if it opens a departure this hub lacks.
                    target = self.hub_of[self.states[move ^ 1][-1]]
                    if not set(departures[target]) <= set(leaving):
                        links.append((target, self.turn_base + move))
            self.links.append(tuple(links))
        # A junction goal is reached at any of its arrival hubs with nothing left to drive.
        self.goal_exits = {
            v: dict.fromkeys({self.hub_of[s] for s in arrivals[v]}, 0.0) for v in range(n) if self.junction[v]
        }

    # -- offline: landmarks ------------------------------------------------------------

    def _distances(self, sources: Iterable[int], links: list) -> list[float]:
        best = [INF] * self.n_hubs
        queue = []
        for hub in sources:
            best[hub] = 0.0
            queue.append((0.0, hub))
        weight = self.weight
        while queue:
            cost, hub = heapq.heappop(queue)
            if cost > best[hub]:
                continue
            for target, move in links[hub]:
                total = cost + weight[move]
                if total < best[target]:
                    best[target] = total
                    heapq.heappush(queue, (total, target))
        return best

    def _find_landmarks(self, count: int) -> None:
        backward: list[list[tuple[int, int]]] = [[] for _ in range(self.n_hubs)]
        for hub, links in enumerate(self.links):
            for target, move in links:
                backward[target].append((hub, move))
        hubs_at: dict[int, list[int]] = {}
        for hub, node in enumerate(self.hub_node):
            hubs_at.setdefault(node, []).append(hub)

        def farthest(gap: list[float]) -> int:
            """The junction hub with the largest finite gap (-1 if every gap is 0)."""
            hub = max(range(self.n_hubs), key=lambda h: gap[h] if gap[h] < INF else -1.0, default=-1)
            return hub if hub >= 0 and 0 < gap[hub] < INF else -1

        self.landmarks: list[int] = []
        self.no_bound = [0.0] * self.n_hubs
        self.columns: list[list[float]] = []  # two potentials P per landmark, by hub
        if self.n_hubs:
            # Begin at the edge of the area that the best connected junction can reach.
            seed = max(range(self.n_hubs), key=lambda h: len(self.links[h]))
            gap = self._distances([seed], self.links)
            while len(self.landmarks) < count and (hub := farthest(gap)) >= 0:
                node = self.hub_node[hub]
                away = self._distances([self.hub_of[node]], self.links)
                toward = self._distances(hubs_at[node], backward)
                if not self.landmarks:
                    gap = [INF] * self.n_hubs
                self.landmarks.append(node)
                self.columns.append([-d if d < INF else -UNREACHABLE for d in away])
                self.columns.append([d if d < INF else UNREACHABLE for d in toward])
                gap = [min(g, d) for g, d in zip(gap, toward)]
        self.rows = [tuple(column[h] for column in self.columns) for h in range(self.n_hubs)]
        # max P over the arrival hubs of each junction, used when it is the goal
        self.goal_row = {
            v: [max(values) for values in zip(*(self.rows[h] for h in exits))]
            for v, exits in self.goal_exits.items()
            if exits
        }

    # -- online: live edge times ---------------------------------------------------------

    def _drive(self, move: int, begin: int, end: int) -> float:
        """Current time along a corridor direction between two positions; inf if blocked."""
        now = self.seen
        return sum([now[e] for e in self.edges[move][begin:end]])

    def _reweigh(self, corridor: int) -> None:
        for move in (2 * corridor, 2 * corridor + 1):
            self.weight[move] = self._drive(move, 0, self.length[move])
            turn = self.turn_at[move][1]
            if turn:
                self.weight[self.turn_base + move] = 2 * self._drive(move, 0, turn)

    def sync(self, now: list[float], hint: Iterable[int] = ()) -> None:
        """Catch up with graph.time. `hint` speeds this up but need not be complete."""
        seen = self.seen
        if now == seen:
            return
        changed = {i for i in (*hint, *self.off_base) if now[i] != seen[i]}
        for i in changed:
            seen[i] = now[i]
        if now != seen:
            for low in range(0, len(now), CHUNK):
                if now[low:low + CHUNK] != seen[low:low + CHUNK]:
                    for i in range(low, min(low + CHUNK, len(now))):
                        if now[i] != seen[i]:
                            seen[i] = now[i]
                            changed.add(i)
        for i in changed:
            self.off_base.discard(i)
            self.ratio.pop(i, None)
            if now[i] != self.base[i]:
                self.off_base.add(i)
                if now[i] < self.base[i]:
                    self.ratio[i] = now[i] / self.base[i]
        for corridor in {self.corridor_of[i] for i in changed} - {-1}:
            self._reweigh(corridor)
            self.refreshed_corridors += 1

    # -- online: search ------------------------------------------------------------------

    def _legs(self, start: int) -> list[tuple[float, list[int], int, int]]:
        """Ways to set off from a start inside a corridor: (time, states, direction, position)."""
        if start < self.n_nodes:
            move, at = self.place[start]
            return [(0.0, [], move, at), (0.0, [], move ^ 1, self.length[move] - at)]
        move, at = self.move_of[start], self.position[start]
        legs = [(0.0, [], move, at)]
        turn = self.turn_at[move][at]
        if turn:
            legs.append(
                (self._drive(move, at, turn), self.states[move][at:turn], move ^ 1, self.length[move] - turn)
            )
        return legs

    def solve(self, start: int, goal: int, xy: tuple[float, float]) -> tuple[list[int], int]:
        """Return (state path, expanded hubs) from a start state to a goal node at xy."""
        if self.state_node[start] == goal:
            return [start], 1
        length, hub_of, rows = self.length, self.hub_of, self.rows
        ratio = min(self.ratio.values()) if self.ratio else 1.0
        incumbent, direct = INF, []

        # Goal side: exits[hub] is the time left from that hub straight to the goal.
        place = self.place[goal]
        exit_move: dict[int, tuple[int, int]] = {}
        if place is None:
            exits = self.goal_exits[goal]
            target = self.goal_row.get(goal)
        else:
            exits = {}
            target = None
            for move, at in (place, (place[0] ^ 1, length[place[0]] - place[1])):
                if self.entered_by[move]:
                    left = self._drive(move, 0, at)
                    if left < INF:
                        for hub in self.entered_by[move]:
                            if left < exits.get(hub, INF):
                                exits[hub] = left
                                exit_move[hub] = move, at
            for hub, left in exits.items():
                left /= ratio
                row = [p - left for p in rows[hub]]
                target = row if target is None else list(map(max, target, row))

        # Start side: hubs that can be reached without passing another hub.
        best = [INF] * self.n_hubs
        came = [-1] * self.n_hubs
        seeds: dict[int, list[int]] = {}
        if hub_of[start] >= 0:
            best[hub_of[start]] = 0.0
            seeds[hub_of[start]] = []
        else:
            for spent, states, move, at in self._legs(start):
                if place is not None and place[0] >> 1 == move >> 1:
                    end = place[1] if place[0] == move else length[move] - place[1]
                    if end > at and spent + self._drive(move, at, end) < incumbent:
                        incumbent = spent + self._drive(move, at, end)
                        direct = states + self.states[move][at:end]
                hub = hub_of[self.states[move][-1]]
                if hub >= 0:
                    total = spent + self._drive(move, at, length[move])
                    if total < best[hub]:
                        best[hub] = total
                        seeds[hub] = states + self.states[move][at:]

        end = -1
        expanded = 0
        if exits and seeds:
            # Use the four landmark bounds that say most about this query. Entries that are
            # unreachable at the goal say nothing and are left out.
            chosen = []
            if target:
                gains = list(map(sub, rows[next(iter(seeds))], target))
                for i in sorted(range(len(gains)), key=gains.__getitem__, reverse=True):
                    if -FINITE < target[i] < FINITE:
                        chosen.append((self.columns[i], target[i]))
                        if len(chosen) == 4:
                            break
            chosen += [(self.no_bound, 0.0)] * (4 - len(chosen))
            (p1, t1), (p2, t2), (p3, t3), (p4, t4) = chosen

            gx, gy = xy
            hub_xy, v_max, hypot = self.hub_xy, self.v_max, math.hypot
            links, weight = self.links, self.weight
            push, pop = heapq.heappush, heapq.heappop
            via = [0] * self.n_hubs
            bound = [-1.0] * self.n_hubs
            limit = incumbent - TIE_TOLERANCE_S
            queue: list[tuple[float, float, int]] = []

            def estimate(hub: int) -> float:
                x, y = hub_xy[hub]
                landmark = max(p1[hub] - t1, p2[hub] - t2, p3[hub] - t3, p4[hub] - t4) * ratio
                return max(landmark, hypot(x - gx, y - gy) / v_max)

            for hub in seeds:
                bound[hub] = estimate(hub)
                push(queue, (best[hub] + bound[hub], -best[hub], hub))
            while queue:
                f, spent, hub = pop(queue)
                if f >= limit:
                    break
                spent = -spent
                if spent > best[hub]:
                    continue
                expanded += 1
                if hub in exits:
                    total = spent + exits[hub]
                    if total < incumbent:
                        incumbent, limit, end = total, total - TIE_TOLERANCE_S, hub
                        if f >= limit:
                            break
                for nxt, move in links[hub]:
                    total = spent + weight[move]
                    if total < best[nxt]:
                        h = bound[nxt]
                        if h < 0:
                            h = bound[nxt] = estimate(nxt)
                        best[nxt] = total
                        came[nxt] = hub
                        via[nxt] = move
                        f = total + h
                        if f < limit and f < FINITE:
                            push(queue, (f, -total, nxt))

        if incumbent == INF:
            return [], expanded
        if end < 0:
            return [start, *direct], expanded
        moves = []
        hub = end
        while came[hub] >= 0:
            moves.append(via[hub])
            hub = came[hub]
        path = [start, *seeds[hub]]
        for move in reversed(moves):
            if move < self.turn_base:
                path += self.states[move]
            else:
                move -= self.turn_base
                turn = self.turn_at[move][1]
                path += self.states[move][:turn]
                path += self.states[move ^ 1][length[move] - turn:]
        if end in exit_move:
            move, at = exit_move[end]
            path += self.states[move][:at]
        return path, expanded


_INDEXES: WeakKeyDictionary[PlanningGraph, CorridorIndex] = WeakKeyDictionary()


def corridor_index(graph: PlanningGraph) -> CorridorIndex:
    """The shared index of a graph, built on first use. Call it at start-up to warm up."""
    index = _INDEXES.get(graph)
    if index is None:
        index = _INDEXES[graph] = CorridorIndex(graph)
    return index


class CorridorAltPlanner(DijkstraPlanner):
    """Solves from scratch on the contracted graph; preprocessing is never repeated."""

    name = "corridor_alt"

    def __init__(self, graph: PlanningGraph, start: str, goal: str, arrived_from: str | None = None) -> None:
        super().__init__(graph, start, goal, arrived_from)
        self.index = corridor_index(graph)

    def plan(self) -> PlanResult:
        return self._solve(())

    def replan(
        self, changed_edges: Iterable[int], start: str | None = None, arrived_from: str | None = None
    ) -> PlanResult:
        """Plan again after edge times changed and, optionally, the robot moved."""
        if start is not None:
            self.start = self.graph.start_state(start, arrived_from)
        return self._solve(changed_edges)

    def _solve(self, changed_edges: Iterable[int]) -> PlanResult:
        graph, index = self.graph, self.index
        began = time.perf_counter_ns()
        index.sync(graph.time, changed_edges)
        path, expanded = index.solve(self.start, self.goal_node, graph.xy[self.goal_node])
        elapsed = time.perf_counter_ns() - began
        return graph.result(self.name, self.start, self.goal, path, expanded, elapsed)
