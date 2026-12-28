"""Risk-adjusted wait-or-detour decisions for a single blocked aisle."""

from __future__ import annotations

import math
import sys
from copy import copy
from dataclasses import dataclass

from .decision import CONTINUE, DETOUR, SAFE_HOLD, WAIT, decide
from .graph import PlanningGraph
from .models import Blockage, PlanResult


@dataclass(frozen=True)
class ClearingTime:
    """Parameters in seconds of a triangular clearing-time forecast."""

    t_min: float
    t_mode: float
    t_max: float

    def __post_init__(self) -> None:
        values = (self.t_min, self.t_mode, self.t_max)
        if (
            not all(isinstance(t, (int, float)) and not isinstance(t, bool) for t in values)
            or not 0 <= self.t_min <= self.t_mode <= self.t_max <= sys.float_info.max
        ):
            raise ValueError("clearing forecast must be finite, nonnegative and ordered min <= mode <= max")

    @property
    def expected_s(self) -> float:
        return self.t_min + (self.t_max - self.t_min) / 3 + (self.t_mode - self.t_min) / 3

    @property
    def p90_s(self) -> float:
        span = self.t_max - self.t_min
        if span == 0:
            return self.t_min
        mode_fraction = (self.t_mode - self.t_min) / span
        if 0.9 <= mode_fraction:
            return self.t_min + span * math.sqrt(0.9 * mode_fraction)
        return self.t_max - span * math.sqrt(0.1 * (1.0 - mode_fraction))


@dataclass(frozen=True)
class EtaRisk:
    expected_eta_s: float
    p90_eta_s: float
    score_s: float


@dataclass(frozen=True)
class RiskDecision:
    action: str
    original: PlanResult
    route: PlanResult | None
    detour: PlanResult | None
    hold_node: str | None
    wait_risk: EtaRisk | None
    detour_risk: EtaRisk | None

    @property
    def eta_s(self) -> float:
        """Expected ETA of the selected action, including any wait."""
        if self.action == WAIT and self.wait_risk is not None:
            return self.wait_risk.expected_eta_s
        return self.route.travel_time_s if self.route is not None else math.inf


def decide_risk(
    graph: PlanningGraph,
    start: str,
    goal: str,
    blockage: Blockage,
    forecast: ClearingTime | None = None,
    *,
    sensitivity: float = 0.5,
    arrived_from: str | None = None,
    algorithm: str = "astar",
) -> RiskDecision:
    """Choose the smaller (1-sensitivity)*E[ETA] + sensitivity*P90(ETA).

    A forecast supersedes the blockage's point estimate. With no forecast use
    planner.decision unchanged. The robot waits only at a safe start node and
    only before driving. The detour ETA is deterministic and a tie within 1e-9 s
    favors WAIT, as in planner.decision.
    """
    if (
        isinstance(sensitivity, bool)
        or not isinstance(sensitivity, (int, float))
        or not 0 <= sensitivity <= 1
    ):
        raise ValueError("sensitivity must be between 0 and 1")

    effective = blockage if forecast is None else Blockage(blockage.u, blockage.v)
    # The deterministic solver temporarily edits edge times when evaluating alternatives.
    snapshot = copy(graph)
    snapshot.time = graph.time.copy()
    baseline = decide(snapshot, start, goal, [effective], arrived_from, algorithm)
    action, route, hold = baseline.action, baseline.route, baseline.hold_node
    detour_risk = None
    if baseline.detour is not None and baseline.detour.feasible:
        eta = baseline.t_detour_s
        detour_risk = EtaRisk(eta, eta, eta)

    wait_risk = None
    if forecast is None:
        if action != CONTINUE and math.isfinite(baseline.t_wait_s):
            eta = baseline.t_wait_s
            wait_risk = EtaRisk(eta, eta, eta)
    elif action in (DETOUR, SAFE_HOLD) and baseline.original.feasible and graph.map.nodes[start].safe_hold:
        # Once this single blockage clears, the original optimal route is available again.
        drive = baseline.original.travel_time_s
        mean = drive + forecast.expected_s
        p90 = drive + forecast.p90_s
        if math.isfinite(mean) and math.isfinite(p90):
            score = mean + sensitivity * (p90 - mean)
            wait_risk = EtaRisk(mean, p90, score)
            if score <= baseline.t_detour_s + 1e-9:
                action, route, hold = WAIT, baseline.original, start

    return RiskDecision(action, baseline.original, route, baseline.detour, hold, wait_risk, detour_risk)
