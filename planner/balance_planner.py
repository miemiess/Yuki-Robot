"""Time/balance routing on the shared legal heading graph.

Synthetic rolling-corner model. The velocity vector changes direction over
a nominal 1 m chord (shortened on short edges). This gives an equivalent
radius, not a claim that the chassis follows an exact circular fillet.
Drive distances stay those of the map. Reversals stop and pivot at 1 rad/s.
Each mode fixes a velocity policy, then optimizes over paths exactly under
that policy. No continuous trajectory optimization or servo model is implied.
"""

from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass

from .constraints import EPS
from .formation import Formation, check_endpoint, finite_number
from .graph import PlanningGraph
from .models import FabMap, PlanResult

FASTEST = "fastest"
ABSOLUTE_BALANCE = "absolute_balance"
G = 9.80665  # m/s²


@dataclass(frozen=True)
class Leg:
    u: str
    v: str
    distance_m: float
    entry_mps: float
    peak_mps: float
    exit_mps: float
    time_s: float  # includes any pivot at v
    turn_rad: float
    lateral_mps2: float
    repeated_turn: bool
    shock: float
    flatness: float
    balance_cost: float

    @property
    def tilt_deg(self) -> float:
        return math.degrees(math.atan(self.lateral_mps2 / G))


@dataclass(frozen=True)
class BalancePlan(PlanResult):
    legs: tuple[Leg, ...]
    balance_cost: float
    objective: float

    @property
    def peak_lateral_mps2(self) -> float:
        return max((leg.lateral_mps2 for leg in self.legs), default=0.0)

    @property
    def peak_tilt_deg(self) -> float:
        return max((leg.tilt_deg for leg in self.legs), default=0.0)

    @property
    def balance_score(self) -> float:
        """Bounded trip score. Ten penalty units halve an ideal score."""
        return 100 / (1 + self.balance_cost / 10)


# The directed edge about to be driven, its entry speed and whether the
# preceding junction turned. The edge cost is known only at the next junction.
_State = tuple[int, float, bool]
_FINISH = (-1, 0.0, False)


class BalancePlanner:
    """Dijkstra over edge, speed and turn history. Build once, solve many.

    J = w_t * travel_time_s + w_b * balance_cost. w_t is dimensionless,
    w_b is seconds per penalty unit. Baseline fastest has zero balance weight.
    Acceleration bounds (m/s²) are synthetic and symmetric for braking.
    """

    def __init__(self, fab_map: FabMap, formation: Formation, mode: str = ABSOLUTE_BALANCE,
                 *, w_t: float = 1.0, w_b: float | None = None) -> None:
        if mode not in (FASTEST, ABSOLUTE_BALANCE):
            raise ValueError("unknown balance mode")
        if w_b is None:
            w_b = 0.0 if mode == FASTEST else 4.0
        if not finite_number(w_t) or w_t <= 0 or not finite_number(w_b) or w_b < 0:
            raise ValueError("weights must be finite with w_t > 0 and w_b >= 0")
        if mode == FASTEST and w_b:
            raise ValueError("fastest requires zero balance weight")
        self.mode, self.w_t, self.w_b = mode, w_t, w_b
        self.formation = formation
        self.graph = PlanningGraph(fab_map, formation.robot)
        self.accel_mps2 = 0.8 if mode == FASTEST else 0.45
        self.lateral_limit_mps2 = (1.5 if mode == FASTEST else 0.35) / math.sqrt(formation.vehicles)

    def _leg(self, state: _State, nxt: int) -> Leg:
        directed, entry, previous_turn = state
        g = self.graph
        i = g.state_edge[directed]
        length = g.map.edges[i].length_m
        u, v = g.node_ids[g.state_from[directed]], g.node_ids[g.state_node[directed]]
        limit = length / g.time[i]
        a = self.accel_mps2
        angle = lateral = exit_speed = pivot = 0.0
        if nxt != -1:
            j = g.state_edge[nxt]
            other = g.map.edges[j].length_m
            angle = g.validator.turn_angle(u, v, g.node_ids[g.state_node[nxt]])
            # Reserve enough distance on either side to reach rest if needed.
            exit_speed = min(limit, other / g.time[j], math.sqrt(2 * a * min(length, other)))
            if angle >= math.pi - EPS:
                exit_speed, pivot = 0.0, math.pi
            elif angle > EPS:
                radius = min(1.0, length / 2, other / 2) / (2 * math.sin(angle / 2))
                exit_speed = min(exit_speed, math.sqrt(self.lateral_limit_mps2 * radius))
                lateral = exit_speed * exit_speed / radius

        # Trapezoidal speed profile, triangular if the cruise limit is unreachable.
        peak = min(limit, math.sqrt(a * length + (entry**2 + exit_speed**2) / 2))
        ramp_distance = (2 * peak**2 - entry**2 - exit_speed**2) / (2 * a)
        seconds = (2 * peak - entry - exit_speed) / a + max(0, length - ramp_distance) / peak + pivot

        # Dimensionless proxies normalized by 1 m/s, 1 m/s² and a right angle.
        # Shock counts both ramps. Differential support errors grow with the
        # number of links, lateral loading and changes in longitudinal velocity.
        shock = a * ((peak - entry)**2 + (peak - exit_speed)**2)
        flatness = 0.25 * (self.formation.vehicles - 1) * (lateral**2 + shock)
        repeated = previous_turn and angle > EPS
        cost = lateral**2 + (angle / (math.pi / 2))**2 * (1 + repeated) + shock + flatness
        return Leg(u, v, length, entry, peak, exit_speed, seconds, angle, lateral,
                   repeated, shock, flatness, cost)

    def plan(self, start: str, goal: str) -> BalancePlan:
        g = self.graph
        source = g.start_state(start)
        g.map.require_node(goal)
        began = time.perf_counter_ns()
        best: dict[_State, float] = {}
        parent: dict[_State, tuple[_State, Leg]] = {}
        queue = []
        if start == goal:
            if check_endpoint(g.map, g.robot, start):
                best[_FINISH] = 0.0
                queue.append((0.0, _FINISH))
        else:
            for directed in g.succ[source]:
                if math.isfinite(g.time[g.state_edge[directed]]):
                    state = directed, 0.0, False
                    best[state] = 0.0
                    heapq.heappush(queue, (0.0, state))

        expanded = 0
        legs = []
        while queue:
            total, state = heapq.heappop(queue)
            if total != best[state]:
                continue
            if state == _FINISH:
                while state in parent:
                    state, leg = parent[state]
                    legs.append(leg)
                legs.reverse()
                break
            expanded += 1
            directed = state[0]
            at_goal = g.node_ids[g.state_node[directed]] == goal
            for nxt in ([-1] if at_goal else g.succ[directed]):
                if nxt != -1 and not math.isfinite(g.time[g.state_edge[nxt]]):
                    continue
                leg = self._leg(state, nxt)
                target = _FINISH if at_goal else (nxt, leg.exit_mps, leg.turn_rad > EPS)
                candidate = total + self.w_t * leg.time_s + self.w_b * leg.balance_cost
                if candidate < best.get(target, math.inf):
                    best[target] = candidate
                    parent[target] = state, leg
                    heapq.heappush(queue, (candidate, target))

        elapsed = (time.perf_counter_ns() - began) / 1e6
        if _FINISH not in best:
            return BalancePlan(self.mode, start, goal, (), math.inf, math.inf, expanded,
                               elapsed, (), math.inf, math.inf)
        return BalancePlan(self.mode, start, goal, (start, *(leg.v for leg in legs)),
                           sum(leg.distance_m for leg in legs), sum(leg.time_s for leg in legs),
                           expanded, elapsed, tuple(legs), sum(leg.balance_cost for leg in legs),
                           best[_FINISH])


def compare_modes(fab_map: FabMap, formation: Formation, start: str, goal: str) -> tuple[BalancePlan, BalancePlan]:
    """Return fastest and absolute-balance solutions for the same team."""
    return (BalancePlanner(fab_map, formation, FASTEST).plan(start, goal),
            BalancePlanner(fab_map, formation, ABSOLUTE_BALANCE).plan(start, goal))
