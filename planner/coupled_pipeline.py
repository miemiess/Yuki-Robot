"""Receding, node-to-node planning with a live local corridor observer.

Dispatch requires a measured stop at a localized junction. Between junctions
the guard can clamp or stop the committed motion. A new routing decision needs
another verified node fix. The caller executes steering/pivots and expresses
sensor observations in the active chord's frame. ETAs describe the nominal
balance profile and the clearing forecast at dispatch.
"""

from __future__ import annotations

import math
from copy import copy
from dataclasses import dataclass, replace

from .algorithms.dijkstra import DijkstraPlanner
from .balance_planner import ABSOLUTE_BALANCE, BalancePlan, BalancePlanner, G, Leg
from .constraints import EPS, ConstraintValidator, _point_segment_distance, swept_width
from .corridor_guard import BALANCED_SAFE_HOLD, REROUTE_VERIFIED_CORRIDOR, Audit, CorridorGuard, Frame, Obstacle
from .decision import CONTINUE, DETOUR, SAFE_HOLD, WAIT, Decision, decide
from .formation import Formation, finite_number
from .graph import PlanningGraph
from .hardware_dynamics import DRY_EPOXY, aisle_feasible, corner_limits, effective_clearance
from .models import Blockage, FabMap, Robot
from .risk_decision import ClearingTime, RiskDecision, decide_risk
from .sensor_fusion import CorridorEstimator, Scan


@dataclass(frozen=True)
class Intrusion:
    """One observed world-frame disc with an optional clearing forecast."""

    obstacle: Obstacle
    clearing: ClearingTime | None = None


@dataclass(frozen=True)
class Observation:
    speed_mps: float = 0.0
    sight_m: float = 10.0
    blind: bool = False
    keep_out: bool = False
    intrusions: tuple[Intrusion, ...] = ()


@dataclass(frozen=True)
class Dispatch:
    action: str
    route: BalancePlan | None  # WAIT includes the route conditional on clearance
    eta_s: float
    affected_edges: tuple[int, ...]
    sigma_m: float
    clearance_m: float
    audit: Audit | None
    candidate_decision: Decision | RiskDecision  # policy result before live motion authorization

    @property
    def command_mps(self) -> float:
        return self.audit.command_mps if self.action in (CONTINUE, DETOUR) and self.audit else 0.0


@dataclass(frozen=True)
class Execution:
    audit: Audit | None
    leg: Leg | None
    requested_mps: float
    sigma_m: float
    clearance_m: float

    @property
    def command_mps(self) -> float:
        return self.audit.command_mps if self.audit else 0.0


class _BalanceQuery(DijkstraPlanner):
    """Expose balance solves to the existing blockage decision transaction."""

    def __init__(self, balance: BalancePlanner, graph: PlanningGraph, start: str, goal: str) -> None:
        super().__init__(graph, start, goal)
        self.balance = balance

    def plan(self) -> BalancePlan:
        balance = copy(self.balance)
        balance.graph = self.graph
        return balance.plan(self.graph.node_ids[self.start], self.goal)


class CoupledPipeline:
    """Owns the observer and the authorized route for one formation and goal."""

    def __init__(self, fab_map: FabMap, formation: Formation, goal: str, *,
                 mode: str = ABSOLUTE_BALANCE, w_b: float | None = None,
                 dt_s: float = 0.1, reaction_s: float = 0.15, mu: float = DRY_EPOXY,
                 payload_kg: float = 0.0, payload_height_m: float = 0.60,
                 support_width_m: float = 0.50, risk_sensitivity: float = 0.5) -> None:
        fab_map.require_node(goal)
        if not finite_number(payload_kg) or not 0 <= payload_kg <= formation.capacity_kg:
            raise ValueError("payload exceeds the formation's modeled capacity")
        if (not finite_number(dt_s) or dt_s <= 0 or not finite_number(reaction_s) or reaction_s < 0
                or not finite_number(risk_sensitivity) or not 0 <= risk_sensitivity <= 1):
            raise ValueError("invalid timing or risk sensitivity")
        limits = corner_limits(1.0, mu, 0.0, chassis_kg=13.0 * formation.vehicles,
                               payload_kg=payload_kg, payload_height_m=payload_height_m,
                               support_width_m=support_width_m)
        self.map, self.formation, self.goal = fab_map, formation, goal
        self.estimator = CorridorEstimator()
        self.mode, self.w_b = mode, w_b
        self.dt_s, self.reaction_s, self.risk_sensitivity = dt_s, reaction_s, risk_sensitivity
        self.com_height_m = limits.com_height_m
        self.lateral_limit_mps2 = limits.cap_mps**2  # v²/r at the unit design radius
        self.brake_mps2 = min(0.8, mu * G)
        self._route: BalancePlan | None = None
        self._accel_mps2 = 0.0
        self._last_progress = 0.0

    def update_localization(self, speed_mps: float, wheel_yaw_rad_s: float,
                            gyro_rad_s: float | None = None, *, slip_ratio: float = 0.0,
                            scan: Scan | None = None) -> None:
        """Predict from odometry and optionally apply a synchronized wall scan."""
        self.estimator.predict(speed_mps, wheel_yaw_rad_s, gyro_rad_s, self.dt_s, slip_ratio)
        if scan is not None:
            self.estimator.correct(scan)

    @property
    def clearance_m(self) -> float:
        return effective_clearance(self.formation.robot.clearance_m, self.estimator.covariance.sigma_m)

    def _robot(self) -> Robot:
        base = self.formation.robot
        clearance = self.clearance_m
        # A measured turn diameter already includes the original clearance.
        diameter = base.turn_diameter_m
        if diameter:
            diameter += 2 * (clearance - base.clearance_m)
        return replace(base, clearance_m=clearance, turn_diameter_m=diameter)

    def _guard(self, robot: Robot, path: tuple[str, ...], accel: float) -> CorridorGuard:
        return CorridorGuard(self.map, robot, path, dt_s=self.dt_s, reaction_s=self.reaction_s,
                             brake_mps2=self.brake_mps2, slew_mps2=accel)

    def _frame(self, observation: Observation, progress: float, request: float) -> Frame:
        return Frame(progress, self.estimator.pose.lateral_m, observation.speed_mps, request,
                     observation.sight_m, observation.blind, observation.keep_out,
                     tuple(item.obstacle for item in observation.intrusions))

    def _intersections(self, graph: PlanningGraph, observation: Observation) -> dict[int, list[Intrusion]]:
        """Apply the guard's swept-disc padding to every usable chord."""
        hits: dict[int, list[Intrusion]] = {}
        padding = graph.robot.swept_diameter_m / 2 + abs(self.estimator.pose.lateral_m)
        for i, edge in enumerate(self.map.edges):
            if not graph.edge_states[i] or not math.isfinite(graph.time[i]):
                continue
            u, v = self.map.nodes[edge.u], self.map.nodes[edge.v]
            for item in observation.intrusions:
                disc = item.obstacle
                distance = _point_segment_distance((disc.x, disc.y), (u.x, u.y), (v.x, v.y))
                if distance <= disc.radius_m + padding:
                    hits.setdefault(i, []).append(item)
        return hits

    def _entry_fits(self, validator: ConstraintValidator, start: str, next_node: str,
                    arrived_from: str | None) -> bool:
        robot = validator.robot
        pose = self.estimator.pose
        edge = self.map.edge_between(start, next_node)
        if not aisle_feasible(robot, edge.aisle_width_m, 0.0,
                             lateral_m=pose.lateral_m, heading_rad=pose.heading_rad):
            return False
        if arrived_from is None:
            return True
        incoming = self.map.edge_between(arrived_from, start)
        turn = validator.turn_angle(arrived_from, start, next_node)
        if turn < EPS:
            return True
        required = swept_width(robot, turn) + 2 * abs(pose.lateral_m)
        aisle = min(incoming.aisle_width_m, edge.aisle_width_m)
        return required <= aisle + EPS and not validator.check_turn(arrived_from, start, next_node)

    def dispatch(self, start: str, observation: Observation = Observation(), *,
                 arrived_from: str | None = None) -> Dispatch:
        """Plan from a measured stop and use guarded observations for wait/detour.

        A deterministic detector time is a degenerate ClearingTime. Several
        simultaneous hits on an edge all have to clear. Multi-edge decisions
        use each forecast's upper bound, or an indefinite closure if unknown.
        """
        self.map.require_node(start)
        if arrived_from is not None:
            self.map.edge_index(arrived_from, start)
        robot = self._robot()
        frame = self._frame(observation, 0.0, robot.max_speed_mps)
        if not frame.valid() or frame.speed_mps != 0.0:
            raise ValueError("dispatch requires a valid observation at a stopped node; use follow in motion")
        balance = BalancePlanner(self.map, replace(self.formation, robot=robot), self.mode, w_b=self.w_b)
        balance.lateral_limit_mps2 = min(balance.lateral_limit_mps2, self.lateral_limit_mps2)
        balance.accel_mps2 = min(balance.accel_mps2, self.brake_mps2)
        graph = balance.graph
        for i, edge in enumerate(self.map.edges):
            if graph.xy[graph.node_index[edge.u]] == graph.xy[graph.node_index[edge.v]]:
                graph.time[i] = math.inf  # a chord of zero extent cannot be followed by the guard
        source = graph.start_state(start)
        # Test the actual incoming heading even when the previous aisle is
        # unsuitable for another traversal under the latest uncertainty.
        graph.succ[source] = [
            state for state in graph.succ[source]
            if self._entry_fits(graph.validator, start, graph.node_ids[graph.state_node[state]], arrived_from)
        ]

        def query(graph: PlanningGraph, u: str, v: str, _incoming: str | None) -> _BalanceQuery:
            return _BalanceQuery(balance, graph, u, v)

        # Probe the original policy route with the same envelope used by the
        # planner. Include off-route hits so alternatives cannot drive into them.
        original = query(graph, start, self.goal, arrived_from).plan()
        guard = self._guard(robot, original.path, balance.accel_mps2) if original.legs else None
        probe = guard.step(frame) if guard else None
        hits = self._intersections(graph, observation) if observation.intrusions else {}
        clearing = []
        for i, items in hits.items():
            edge = self.map.edges[i]
            seconds = max(item.clearing.t_max if item.clearing else math.inf for item in items)
            clearing.append(Blockage(edge.u, edge.v, seconds))

        decision: Decision | RiskDecision
        if len(clearing) == 1 and len(items := next(iter(hits.values()))) == 1 and items[0].clearing is not None:
            decision = decide_risk(graph, start, self.goal, clearing[0], items[0].clearing,
                                   sensitivity=self.risk_sensitivity, arrived_from=arrived_from,
                                   algorithm=query)  # type: ignore[arg-type]  # make_planner accepts a factory
        else:
            decision = decide(graph, start, self.goal, clearing, arrived_from,
                              query)  # type: ignore[arg-type]  # make_planner accepts a factory

        action, route, eta = decision.action, decision.route, decision.eta_s
        assert route is None or isinstance(route, BalancePlan)
        audit = probe
        if route and route.legs:
            # Gate the first tick with the profile's initial acceleration.
            request = min(route.legs[0].peak_mps, balance.accel_mps2 * self.dt_s)
            frame = replace(frame, requested_mps=0.0 if action == WAIT else request)
            if action == DETOUR and guard is not None:
                audit = guard.step(frame, alternative=route.path)
            elif action in (CONTINUE, WAIT) and guard is not None:
                audit = guard.step(frame)
        if (observation.keep_out or (audit and audit.violations)
                or (action == DETOUR and (audit is None or audit.action != REROUTE_VERIFIED_CORRIDOR))
                or (action == CONTINUE and route and route.legs and (audit is None or audit.command_mps <= 0))):
            action, route, eta = SAFE_HOLD, None, math.inf
        if audit is not None and action == SAFE_HOLD:
            audit = replace(audit, action=BALANCED_SAFE_HOLD, command_mps=0.0)
        self._route = route if action in (CONTINUE, DETOUR) else None
        self._accel_mps2 = balance.accel_mps2
        self._last_progress = 0.0
        self.estimator.pose = replace(self.estimator.pose, progress_m=0.0)
        return Dispatch(action, route, eta, tuple(hits), self.estimator.covariance.sigma_m,
                        robot.clearance_m, audit, decision)

    def follow(self, observation: Observation, *, progress_m: float | None = None,
               cruise_mps: float = math.inf) -> Execution:
        """Apply the current physical profile and envelope to one measured tick.

        Optional map-matched progress overrides local odometric progress.
        Zero command requests braking or a hold. Actuator dynamics determine
        the measured stopping distance, which is audited on subsequent ticks.
        """
        robot = self._robot()
        sigma = self.estimator.covariance.sigma_m
        route = self._route
        if route is None or not route.legs:
            return Execution(None, None, 0.0, sigma, robot.clearance_m)
        if cruise_mps != math.inf and (not finite_number(cruise_mps) or cruise_mps < 0):
            raise ValueError("cruise speed must be nonnegative")
        progress = self.estimator.pose.progress_m if progress_m is None else progress_m
        frame = self._frame(observation, progress, 0.0)
        if not frame.valid() or progress > route.distance_m or not (
            self._last_progress - EPS <= progress <= self._last_progress + robot.max_speed_mps * self.dt_s + EPS
        ):
            return Execution(None, None, 0.0, sigma, robot.clearance_m)
        self._last_progress = progress
        begin = 0.0
        for leg in route.legs:
            end = begin + leg.distance_m
            if progress < end or leg is route.legs[-1]:
                break
            begin = end
        try:
            guard = self._guard(robot, route.path, self._accel_mps2)
        except ValueError:  # a new posterior can invalidate the committed corridor
            return Execution(None, leg, 0.0, sigma, robot.clearance_m)
        pose = self.estimator.pose
        edge = self.map.edge_between(leg.u, leg.v)
        fit = aisle_feasible(robot, edge.aisle_width_m, 0.0, lateral_m=pose.lateral_m, heading_rad=pose.heading_rad)
        accel = self._accel_mps2
        forward = math.sqrt(leg.entry_mps**2 + 2 * accel * (progress - begin)) + accel * self.dt_s
        remaining = max(0.0, end - progress)
        braking = guard._speed_for(remaining, leg.exit_mps, reserve=self.dt_s, comfort=True)
        # A measured overspeed on approach to a corner requires braking,
        # even when the map's straight-aisle speed limit would allow it.
        overspeed = observation.speed_mps > guard._speed_for(remaining, leg.exit_mps) + EPS
        request = min(cruise_mps, leg.peak_mps, forward, braking) if fit and not overspeed else 0.0
        audit = guard.step(replace(frame, requested_mps=request))
        if overspeed:
            audit = replace(audit, violations=(*audit.violations, "balance_approach"))
        return Execution(audit, leg, request, sigma, robot.clearance_m)
