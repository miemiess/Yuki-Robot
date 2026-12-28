"""Point-to-point query from the command line.

    python -m planner.cli --map configs/maps/sample_fab.json --robot class_b --start S1 --goal G4
    python -m planner.cli --robot class_b --start A2 --goal G1 --block-edge A2-A3 --clearing-time 30

Exit code: 0 route found, 1 no usable route (or SAFE_HOLD), 2 invalid input.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import asdict
from pathlib import Path

from .algorithms import PLANNERS, make_planner
from .constraints import explain_shortest
from .decision import CONTINUE, SAFE_HOLD, Decision, decide
from .graph import PlanningGraph
from .map_loader import load_map, load_robots
from .models import Blockage, FabMap, PlanResult, ShortestPathReport

CONFIGS = Path(__file__).resolve().parent.parent / "configs"

TEXT = {
    "en": {
        "robot": "Robot", "needs": "needs {w:.2f} m straight, {t:.2f} m for a 90 deg turn",
        "route": "Route", "none": "NO FEASIBLE ROUTE", "distance": "Distance", "time": "Travel time",
        "solve": "Solve time", "states": "states expanded", "shortest": "Geometric shortest", "rejected": "REJECTED",
        "accepted": "passes all constraints", "unconnected": "start and goal are not connected",
        "before": "Route before blockage", "after": "Route after decision", "decision": "Decision", "none_s": "n/a",
        "replan": "Replan time",
    },
    "zh": {
        "robot": "车型", "needs": "直行需 {w:.2f} m，90° 转弯需 {t:.2f} m",
        "route": "路线", "none": "无可行路线", "distance": "距离", "time": "行驶时间",
        "solve": "求解耗时", "states": "个展开状态", "shortest": "几何最短路", "rejected": "被拒绝",
        "accepted": "满足全部约束", "unconnected": "起终点不连通",
        "before": "封堵前路线", "after": "决策后路线", "decision": "决策", "none_s": "无",
        "replan": "重规划耗时",
    },
}


def parse_edge(text: str, fab_map: FabMap) -> tuple[str, str]:
    """Split U-V, trying every dash because node ids may contain dashes."""
    parts = text.split("-")
    for i in range(1, len(parts)):
        u, v = "-".join(parts[:i]), "-".join(parts[i:])
        if u in fab_map.nodes and v in fab_map.nodes:
            fab_map.edge_index(u, v)
            return u, v
    raise ValueError(f"--block-edge {text!r} is not of the form U-V with two known nodes")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="python -m planner.cli", description="Plan a route for one robot.")
    parser.add_argument("--map", default=str(CONFIGS / "maps" / "sample_fab.json"), help="map JSON file")
    parser.add_argument(
        "--robots", default=str(CONFIGS / "robot_classes" / "micron_placeholder.json"), help="robot classes JSON file"
    )
    parser.add_argument("--robot", required=True, help="robot id, for example class_b")
    parser.add_argument("--start", required=True, help="start node, or the robot's current node when re-planning")
    parser.add_argument("--goal", required=True, help="goal node")
    parser.add_argument("--arrived-from", help="previous node; fixes the initial heading so the first turn is checked")
    parser.add_argument("--algo", "--algorithm", dest="algo", choices=list(PLANNERS), default="astar",
                        help="search algorithm (auto selects a backend for the graph)")
    parser.add_argument("--block-edge", action="append", default=[], metavar="U-V", help="blocked aisle; repeatable")
    parser.add_argument(
        "--clearing-time", action="append", default=[], type=float, metavar="S",
        help="seconds until clear: one value for all blockages or one per --block-edge; omit if unknown",
    )
    parser.add_argument("--lang", choices=list(TEXT), default="en", help="language of the text output")
    parser.add_argument("--json", action="store_true", help="print machine-readable JSON")
    return parser


def read_blockages(args: argparse.Namespace, fab_map: FabMap) -> list[Blockage]:
    edges = [parse_edge(text, fab_map) for text in args.block_edge]
    times: list[float | None] = list(args.clearing_time) or [None]
    if args.clearing_time and not edges:
        raise ValueError("--clearing-time needs --block-edge")
    if any(t is not None and not (math.isfinite(t) and t >= 0) for t in times):
        raise ValueError("--clearing-time must be zero or more; omit it when unknown")
    if len(times) == 1:
        times *= len(edges)
    if len(times) != len(edges):
        raise ValueError("give one --clearing-time for all blockages or one per --block-edge")
    return [Blockage(u, v, t) for (u, v), t in zip(edges, times)]


def to_json(value):
    """Make dataclass output strict JSON: infinities become null."""
    if isinstance(value, dict):
        return {k: to_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [to_json(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def plan_dict(result: PlanResult | None) -> dict | None:
    return None if result is None else {"feasible": result.feasible, **asdict(result)}


def print_plan(result: PlanResult, text: dict[str, str], title: str, solve: str) -> None:
    if result.feasible:
        print(f"{title}: {' -> '.join(result.path)}")
        print(f"  {text['distance']}: {result.distance_m:.2f} m | {text['time']}: {result.travel_time_s:.2f} s")
    else:
        print(f"{title}: {text['none']}")
    print(f"  {solve} ({result.algorithm}): {result.solve_ms:.3f} ms | {result.expanded} {text['states']}")


def print_text(
    graph: PlanningGraph, plan: PlanResult, report: ShortestPathReport | None, decision: Decision | None, lang: str
) -> None:
    text, robot = TEXT[lang], graph.robot
    needs = text["needs"].format(w=robot.required_width_m, t=robot.swept_diameter_m)
    print(f"{text['robot']}: {robot.name} [{robot.source}], {needs}")
    print_plan(plan, text, text["before"] if decision else text["route"], text["solve"])
    if report is None:
        print(f"{text['shortest']}: {text['unconnected']}")
    else:
        verdict = text["rejected"] if report.rejected else text["accepted"]
        print(f"{text['shortest']}: {' -> '.join(report.path)} ({report.distance_m:.2f} m) {verdict}")
        for v in report.violations:
            print(f"  [{v.code}] {v.message if lang == 'en' else v.message_zh}")
    if decision:
        print(f"{text['decision']}: {decision.action}")
        print(f"  {decision.explanation if lang == 'en' else decision.explanation_zh}")
        if decision.action != CONTINUE:
            values = {
                "T_direct": decision.t_direct_remaining_s, "T_clear": decision.t_clear_s,
                "T_wait": decision.t_wait_s, "T_detour": decision.t_detour_s,
                "T_clear*": decision.critical_clearing_time_s,
            }
            shown = (
                f"{k}={v:.2f} s" if v is not None and math.isfinite(v) else f"{k}={text['none_s']}"
                for k, v in values.items()
            )
            print("  " + " | ".join(shown))
        if decision.route and decision.action != CONTINUE:
            print_plan(decision.route, text, text["after"], text["replan"])


def main(argv: list[str] | None = None) -> int:
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8", errors="replace")  # Windows consoles default to a legacy code page
    args = build_parser().parse_args(argv)
    try:
        fab_map, robots = load_map(args.map), load_robots(args.robots)
        if args.robot not in robots:
            raise ValueError(f"unknown robot {args.robot!r}; choose from {', '.join(robots)}")
        blockages = read_blockages(args, fab_map)
        graph = PlanningGraph(fab_map, robots[args.robot])
        decision = None
        if blockages:
            decision = decide(graph, args.start, args.goal, blockages, args.arrived_from, args.algo)
            plan = decision.original
        else:
            plan = make_planner(args.algo, graph, args.start, args.goal, args.arrived_from).plan()
        report = explain_shortest(
            fab_map, graph.robot, args.start, args.goal, args.arrived_from, graph.blocked_edges()
        )
    except ValueError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    if args.json:
        output = {
            "map": fab_map.name,
            "robot": asdict(graph.robot),
            "plan": plan_dict(plan),
            "geometric_shortest": report and {"rejected": report.rejected, **asdict(report)},
            "decision": decision
            and {
                **asdict(decision),
                **{key: plan_dict(getattr(decision, key)) for key in ("original", "route", "detour")},
            },
        }
        print(json.dumps(to_json(output), ensure_ascii=False, indent=2, allow_nan=False))
    else:
        print_text(graph, plan, report, decision, args.lang)
    if decision:
        return 1 if decision.action == SAFE_HOLD else 0
    return 0 if plan.feasible else 1


if __name__ == "__main__":
    sys.exit(main())
