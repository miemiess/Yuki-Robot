"""Compare Dijkstra, A* and D* Lite on the official scenarios and on random queries.

    python -m benchmarks.run_all --runs 100 --export benchmarks/results/latest.csv
    python -m benchmarks.run_all --runs 100 --map configs/maps/medium_fab.json

With --map the random queries run on that map instead of the two default ones, and the
output goes to benchmarks/results/<map file name>.csv unless --export says otherwise.

Writes the CSV plus a .json and a .md with the same stem. Timing covers the solve only
(search and path extraction, time.perf_counter_ns); loading, constraint precomputation
and output are outside it, and precomputation is reported separately. All algorithms
answer the same queries on the same graph, and the run aborts if their travel times or
decisions disagree. Typical is P50 (median), worst case is P100 (observed maximum).
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import platform
import random
import statistics
import subprocess
import time
from pathlib import Path

from planner.algorithms import ALGORITHMS, make_planner
from planner.constraints import explain_shortest
from planner.decision import decide
from planner.graph import PlanningGraph
from planner.map_loader import ConfigError, load_map, load_scenarios, parse_map
from planner.models import FabMap, PlanResult, Robot

CONFIGS = Path(__file__).resolve().parent.parent / "configs"
GRID_SIDE = 30
WARM_UP_RUNS = 20
FIELDS = [
    "section", "name", "robot", "algorithm", "runs", "decision", "feasible", "distance_m", "travel_time_s", "eta_s",
    "initial_p50_ms", "initial_p100_ms", "replan_p50_ms", "replan_p100_ms",
    "initial_expanded_p50", "initial_expanded_p100", "replan_expanded_p50", "replan_expanded_p100",
    "replan_infeasible", "path",
]


def grid_map(side: int, seed: int) -> FabMap:
    """A synthetic side x side aisle grid with mixed widths and speeds, for scaling tests."""
    rng = random.Random(seed)
    spacing = 8
    nodes = [{"id": f"R{r}C{c}", "x": c * spacing, "y": r * spacing} for r in range(side) for c in range(side)]
    edges = [
        {
            "from": f"R{r}C{c}", "to": f"R{r + dr}C{c + dc}", "length_m": spacing,
            "aisle_width_m": rng.choice([1.35, 2.4, 3.4, 3.4, 3.6]), "speed_limit_mps": rng.choice([0.6, 1.0, 1.2, 1.5]),
        }
        for r in range(side)
        for c in range(side)
        for dr, dc in ((0, 1), (1, 0))
        if r + dr < side and c + dc < side
    ]
    return parse_map({"name": f"synthetic_grid_{side}x{side}", "nodes": nodes, "edges": edges})


def cpu_name() -> str:
    try:
        if platform.system() == "Windows":
            import winreg

            with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DESCRIPTION\System\CentralProcessor\0") as key:
                return winreg.QueryValueEx(key, "ProcessorNameString")[0].strip()
        if platform.system() == "Darwin":
            return subprocess.check_output(["sysctl", "-n", "machdep.cpu.brand_string"], text=True).strip()
        for line in Path("/proc/cpuinfo").read_text().splitlines():
            if line.startswith("model name"):
                return line.split(":", 1)[1].strip()
    except (OSError, subprocess.SubprocessError):
        pass
    return platform.processor() or platform.machine()


def spread(values: list[float]) -> tuple[float, float]:
    return statistics.median(values), max(values)


def timing_columns(initial: list[PlanResult], replans: list[PlanResult]) -> dict:
    row = {}
    for phase, results in (("initial", initial), ("replan", replans)):
        if results:
            row[f"{phase}_p50_ms"], row[f"{phase}_p100_ms"] = spread([r.solve_ms for r in results])
            row[f"{phase}_expanded_p50"], row[f"{phase}_expanded_p100"] = spread([r.expanded for r in results])
    return row


def require_agreement(where: str, values: list[float]) -> None:
    if any(v != values[0] and not math.isclose(v, values[0], rel_tol=1e-9) for v in values):
        raise RuntimeError(f"algorithms disagree on {where}: {values}")


def scenario_rows(runs: int) -> list[dict]:
    rows = []
    for name in ("rejected_shortest", "wait_vs_detour"):
        fab_map, robots, cases = load_scenarios(CONFIGS / "scenarios" / f"{name}.json")
        for case in cases:
            graph = PlanningGraph(fab_map, robots[case["robot"]])
            arrived_from = case.get("arrived_from")
            report = explain_shortest(fab_map, graph.robot, case["start"], case["goal"], arrived_from)
            reasons = "+".join(sorted({v.code for v in report.violations}))
            shortest = f"REJECTED:{reasons}" if report.rejected else "SHORTEST_OK"
            case_rows = []
            for algorithm in ALGORITHMS:
                initial, replans = [], []
                for _ in range(runs):
                    if case["blockages"]:
                        decision = decide(
                            graph, case["start"], case["goal"], case["blockages"], arrived_from, algorithm
                        )
                        initial.append(decision.original)
                        replans.append(decision.detour)
                        label, route, eta = decision.action, decision.route, decision.eta_s
                    else:
                        route = make_planner(algorithm, graph, case["start"], case["goal"], arrived_from).plan()
                        initial.append(route)
                        label, eta = shortest, route.travel_time_s
                case_rows.append({
                    "section": "scenario", "name": case["id"], "robot": case["robot"], "algorithm": algorithm,
                    "runs": runs, "decision": label, "feasible": bool(route and route.feasible),
                    "distance_m": route.distance_m if route else math.inf,
                    "travel_time_s": route.travel_time_s if route else math.inf,
                    "eta_s": eta, "path": ">".join(route.path) if route else "",
                    **timing_columns(initial, replans),
                })
            require_agreement(case["id"], [r["eta_s"] for r in case_rows])
            if len({r["decision"] for r in case_rows}) != 1:
                raise RuntimeError(f"algorithms disagree on the decision for {case['id']}")
            rows += case_rows
    return rows


def random_suite(fab_map: FabMap, robots: dict[str, Robot], runs: int, seed: int) -> tuple[list[dict], dict]:
    """Random legal queries, each followed by a blockage ahead of the moving robot."""
    rng = random.Random(seed)
    build_ms = []
    graphs = {}
    for robot in robots.values():
        for _ in range(3):
            began = time.perf_counter_ns()
            graphs[robot.id] = PlanningGraph(fab_map, robot)
            build_ms.append((time.perf_counter_ns() - began) / 1e6)

    nodes = list(fab_map.nodes)
    algorithms = list(ALGORITHMS)
    initial = {a: [] for a in algorithms}
    replans = {a: [] for a in algorithms}
    robot_runs = dict.fromkeys(robots, 0)
    sampled = done = 0
    while done < runs + WARM_UP_RUNS:
        sampled += 1
        if sampled > 100 * (runs + WARM_UP_RUNS):
            raise RuntimeError(f"map {fab_map.name} has too few legal queries")
        graph = graphs[rng.choice(list(graphs))]
        start, goal = rng.sample(nodes, 2)
        probe = make_planner("dijkstra", graph, start, goal).plan()
        if not probe.feasible:
            continue
        # The robot has reached path[at] when an aisle still ahead of it gets blocked.
        path = probe.path
        at = rng.randrange(len(path) - 1)
        ahead = rng.randrange(at, len(path) - 1)
        position, arrived_from = path[at], path[at - 1] if at else None
        blocked = path[ahead], path[ahead + 1]

        costs = []
        shift = done % len(algorithms)  # rotate the order so no algorithm always runs first
        for algorithm in algorithms[shift:] + algorithms[:shift]:
            planner = make_planner(algorithm, graph, start, goal)
            first = planner.plan()
            edge = graph.block(*blocked)
            second = planner.replan([edge], position, arrived_from)
            graph.unblock(*blocked)
            costs.append((first.travel_time_s, second.travel_time_s))
            if done >= WARM_UP_RUNS:
                initial[algorithm].append(first)
                replans[algorithm].append(second)
        for phase, values in zip(("plan", "replan"), zip(*costs)):
            require_agreement(f"{fab_map.name} {graph.robot.id} {start}->{goal} {phase}", list(values))
        if done >= WARM_UP_RUNS:
            robot_runs[graph.robot.id] += 1
        done += 1

    rows = [
        {
            "section": "random", "name": fab_map.name, "robot": "mixed", "algorithm": a, "runs": runs,
            "replan_infeasible": sum(not r.feasible for r in replans[a]), **timing_columns(initial[a], replans[a]),
        }
        for a in algorithms
    ]
    p50, p100 = spread(build_ms)
    info = {
        "name": fab_map.name, "nodes": len(fab_map.nodes), "edges": len(fab_map.edges), "queries": runs,
        "queries_per_robot": robot_runs, "graph_build_p50_ms": p50, "graph_build_p100_ms": p100,
    }
    return rows, info


def show(value, digits: int = 3) -> str:
    if value is None or value == "" or (isinstance(value, float) and not math.isfinite(value)):
        return "—"
    return f"{value:.{digits}f}" if isinstance(value, float) else str(value)


def markdown(report: dict) -> str:
    env = report["environment"]
    map_option = f" --map {report['map_file']}" if "map_file" in report else ""
    lines = [
        "# Benchmark summary / 基准摘要",
        "",
        f"- CPU: {env['cpu']}; OS: {env['os']}; Python: {env['python']}",
        f"- Command: `python -m benchmarks.run_all --runs {report['runs']} --seed {report['seed']}{map_option}`",
        "- Typical = P50, Worst = P100 (observed maximum), pure solve time in ms / 纯求解耗时，单位 ms",
        "- Maps and Micron Class A/B/C are synthetic placeholders until the 2027-02-18 briefing / 地图与三类车型均为占位数据",
        "",
        "## Scenarios / 核心场景",
        "",
        "| Scenario | Robot | Algorithm | Result | Feasible | Distance (m) | Travel (s) | ETA (s) "
        "| Initial P50 / P100 | Replan P50 / P100 | Expanded (initial / replan) |",
        "|---|---|---|---|---|---:|---:|---:|---:|---:|---:|",
    ]
    for r in (r for r in report["rows"] if r["section"] == "scenario"):
        lines.append(
            f"| {r['name']} | {r['robot']} | {r['algorithm']} | {r['decision']} | {'yes' if r['feasible'] else 'no'} "
            f"| {show(r['distance_m'], 2)} | {show(r['travel_time_s'], 2)} | {show(r['eta_s'], 2)} "
            f"| {show(r['initial_p50_ms'])} / {show(r['initial_p100_ms'])} "
            f"| {show(r.get('replan_p50_ms'))} / {show(r.get('replan_p100_ms'))} "
            f"| {show(r['initial_expanded_p50'], 0)} / {show(r.get('replan_expanded_p50'), 0)} |"
        )
    lines += [
        "",
        "Replan is the first re-solve after the blockage appears (the detour search). ETA includes waiting.",
        "",
        "## Random queries with a live blockage / 随机起终点 + 动态封堵",
        "",
        "| Map | Nodes / edges | Algorithm | N | Initial P50 | Initial P100 | Replan P50 | Replan P100 "
        "| Expanded P50 (initial / replan) | No route after blockage |",
        "|---|---|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    maps = {m["name"]: m for m in report["maps"]}
    for r in (r for r in report["rows"] if r["section"] == "random"):
        m = maps[r["name"]]
        lines.append(
            f"| {r['name']} | {m['nodes']} / {m['edges']} | {r['algorithm']} | {r['runs']} "
            f"| {show(r['initial_p50_ms'])} | {show(r['initial_p100_ms'])} "
            f"| {show(r['replan_p50_ms'])} | {show(r['replan_p100_ms'])} "
            f"| {show(float(r['initial_expanded_p50']), 0)} / {show(float(r['replan_expanded_p50']), 0)} "
            f"| {r['replan_infeasible']} |"
        )
    lines += ["", "Constraint precomputation, once per map and robot, not part of the solve times / 约束预计算（每图每车型一次）：", ""]
    lines += [
        f"- {m['name']}: P50 {m['graph_build_p50_ms']:.3f} ms, P100 {m['graph_build_p100_ms']:.3f} ms"
        for m in report["maps"]
    ]
    return "\n".join(lines) + "\n"


def export(report: dict, csv_path: Path) -> list[Path]:
    csv_path.parent.mkdir(parents=True, exist_ok=True)

    def clean(value):
        return None if isinstance(value, float) and not math.isfinite(value) else value

    rows = [{k: clean(row.get(k)) for k in FIELDS} for row in report["rows"]]
    json_path, md_path = csv_path.with_suffix(".json"), csv_path.with_suffix(".md")
    with csv_path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, FIELDS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    text = json.dumps({**report, "rows": rows}, ensure_ascii=False, indent=2, allow_nan=False)
    json_path.write_text(text + "\n", encoding="utf-8", newline="\n")
    md_path.write_text(markdown(report), encoding="utf-8", newline="\n")
    return [csv_path, json_path, md_path]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m benchmarks.run_all", description=__doc__.splitlines()[0])
    parser.add_argument("--runs", type=int, default=100, help="random queries per map and repeats per scenario")
    parser.add_argument("--seed", type=int, default=2027)
    parser.add_argument("--map", type=Path, help="run the random queries on this map file instead of the default maps")
    parser.add_argument("--export", type=Path, help="CSV output path (default: benchmarks/results/latest.csv)")
    args = parser.parse_args(argv)
    if args.export is None:
        args.export = Path("benchmarks/results") / f"{args.map.stem if args.map else 'latest'}.csv"
    if args.runs < 1:
        parser.error("--runs must be at least 1")
    if args.export.suffix.lower() != ".csv":
        parser.error("--export must end in .csv")

    fab_map, robots, _ = load_scenarios(CONFIGS / "scenarios" / "wait_vs_detour.json")
    if args.map:
        try:
            suite_maps = [load_map(args.map)]
        except ConfigError as exc:
            parser.error(str(exc))
    else:
        suite_maps = [fab_map, grid_map(GRID_SIDE, args.seed)]
    rows, maps = scenario_rows(args.runs), []
    for suite_map in suite_maps:
        suite_rows, info = random_suite(suite_map, robots, args.runs, args.seed)
        rows += suite_rows
        maps.append(info)
    report = {
        "runs": args.runs,
        "seed": args.seed,
        **({"map_file": args.map.as_posix()} if args.map else {}),
        "environment": {
            "cpu": cpu_name(),
            "logical_cpus": os.cpu_count(),
            "os": platform.platform(),
            "python": f"{platform.python_implementation()} {platform.python_version()}",
        },
        "maps": maps,
        "rows": rows,
    }
    paths = export(report, args.export)
    for path in paths:
        print(f"wrote {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
