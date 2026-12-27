"""Wait-vs-detour decision for a robot stopped at a node in front of a blockage.

    T_wait   = T_direct_remaining + T_clear
    T_detour = travel time of the best route that avoids every blockage
    T_clear* = T_detour - T_direct_remaining   (wait while T_clear <= T_clear*)

With several blockages, each known clearing time t is tried as "wait t, then drive on
whatever has cleared by then". For a single blockage this is exactly the formula above.
T_wait is conservative: the robot does not move until the aisle is clear.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from .algorithms import make_planner
from .algorithms.dijkstra import best_first
from .graph import PlanningGraph
from .models import Blockage, PlanResult

CONTINUE = "CONTINUE"  # the blockage is not on the planned route
WAIT = "WAIT"
DETOUR = "DETOUR"
SAFE_HOLD = "SAFE_HOLD"


@dataclass(frozen=True)
class Decision:
    action: str
    original: PlanResult  # best route before the blockage
    route: PlanResult | None  # route to drive after acting; None for SAFE_HOLD
    detour: PlanResult | None  # None for CONTINUE and when nothing was ever feasible
    eta_s: float
    t_direct_remaining_s: float
    t_clear_s: float  # inf when unknown
    t_wait_s: float  # inf when waiting is not possible
    t_detour_s: float  # inf when there is no detour
    critical_clearing_time_s: float | None  # None when it is undefined
    hold_node: str | None  # where to park for WAIT and SAFE_HOLD
    explanation: str
    explanation_zh: str


def _nearest_hold(graph: PlanningGraph, state: int) -> str | None:
    goals = {graph.node_index[n.id] for n in graph.map.nodes.values() if n.safe_hold}
    path, _ = best_first(graph, state, goals)
    return graph.node_ids[graph.state_node[path[-1]]] if path else None


def decide(
    graph: PlanningGraph,
    start: str,
    goal: str,
    blockages: Sequence[Blockage],
    arrived_from: str | None = None,
    algorithm: str = "astar",
) -> Decision:
    """Choose an action for the robot at `start`. The graph is left unchanged."""
    clearing: dict[int, float] = {}
    for b in blockages:
        t = math.inf if b.clearing_time_s is None else b.clearing_time_s
        if math.isnan(t) or t < 0:
            raise ValueError(f"clearing time for {b.u}-{b.v} must be zero or more")
        index = graph.map.edge_index(b.u, b.v)
        clearing[index] = max(t, clearing.get(index, 0.0))

    planner = make_planner(algorithm, graph, start, goal, arrived_from)
    original = planner.plan()
    inf = math.inf
    if not original.feasible:
        hold = _nearest_hold(graph, planner.start)
        return Decision(
            SAFE_HOLD, original, None, None, inf, inf, inf, inf, inf, None, hold,
            f"No feasible route from {start} to {goal} for {graph.robot.id}, even without the blockage. "
            f"Hold at {hold or start} and escalate.",
            f"即使没有封堵，{graph.robot.id} 从 {start} 到 {goal} 也无可行路线。请在 {hold or start} 安全停靠并上报。",
        )

    on_route = {graph.map.edge_index(a, b) for a, b in zip(original.path, original.path[1:])}
    if not on_route & clearing.keys():
        t = original.travel_time_s
        return Decision(
            CONTINUE, original, original, None, t, t, 0.0, t, t, None, None,
            f"The blockage is not on the planned route. Continue, ETA {t:.1f} s.",
            f"封堵不在当前路线上，继续行驶，预计 {t:.1f} s 到达。",
        )

    mapped = {i: graph.time[i] for i in clearing}
    can_hold = graph.map.nodes[start].safe_hold
    wait_route, t_clear, t_wait = None, inf, inf
    try:
        for i in clearing:
            graph.time[i] = inf
        detour = planner.replan(clearing)
        for t in sorted({t for t in clearing.values() if t < inf}):
            cleared = [i for i in clearing if clearing[i] == t]
            for i in cleared:
                graph.time[i] = mapped[i]
            option = planner.replan(cleared)
            if t + option.travel_time_s < t_wait:
                wait_route, t_clear, t_wait = option, t, t + option.travel_time_s
        for i in clearing:
            graph.time[i] = inf
        hold = start if can_hold else _nearest_hold(graph, planner.start)
    finally:
        for i, t in mapped.items():
            graph.time[i] = t

    t_detour = detour.travel_time_s
    t_direct = wait_route.travel_time_s if wait_route else original.travel_time_s
    critical = t_detour - t_direct if detour.feasible else None
    common = (t_direct, t_clear, t_wait if can_hold else inf, t_detour, critical)

    if can_hold and wait_route and t_wait <= t_detour + 1e-9:
        if detour.feasible:
            en = f"is no later than the detour ({t_detour:.1f} s). Break-even clearing time is {critical:.1f} s."
            zh = f"不晚于绕行（{t_detour:.1f} s）。临界清障时间 {critical:.1f} s。"
        else:
            en, zh = "is the only option: there is no feasible detour.", "是唯一选择，当前没有可行绕行路线。"
        return Decision(
            WAIT, original, wait_route, detour, t_wait, *common, start,
            f"Wait at {start}: {t_clear:.1f} s clearing + {t_direct:.1f} s driving = {t_wait:.1f} s. This {en}",
            f"在 {start} 等待：清障 {t_clear:.1f} s + 行驶 {t_direct:.1f} s = {t_wait:.1f} s，{zh}",
        )

    if detour.feasible:
        if not can_hold:
            en, zh = f"{start} is not a safe holding point.", f"{start} 不是安全停靠点，不能原地等待。"
        elif wait_route:
            en = f"Waiting would take {t_wait:.1f} s; clearing {t_clear:.1f} s exceeds the {critical:.1f} s break-even."
            zh = f"等待需 {t_wait:.1f} s，清障 {t_clear:.1f} s 超过临界值 {critical:.1f} s。"
        else:
            en, zh = "The clearing time is unknown, so waiting has no ETA.", "清障时间未知，等待没有可预计的到达时间。"
        return Decision(
            DETOUR, original, detour, detour, t_detour, *common, None,
            f"Detour now, ETA {t_detour:.1f} s. {en}",
            f"立即绕行，预计 {t_detour:.1f} s 到达。{zh}",
        )

    if wait_route:
        en, zh = f"{start} is not a safe holding point", f"{start} 不是安全停靠点"
    else:
        en, zh = "the clearing time is unknown", "清障时间未知"
    return Decision(
        SAFE_HOLD, original, None, detour, inf, *common, hold,
        f"No feasible detour and {en}. Hold at {hold or start} and escalate; replan when an aisle reopens.",
        f"没有可行绕行路线，且{zh}。请在 {hold or start} 安全停靠并上报，巷道恢复后重新规划。",
    )
