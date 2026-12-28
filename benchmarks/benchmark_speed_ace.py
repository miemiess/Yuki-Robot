"""Speed of Corridor-Contracted ALT A* against Dijkstra, A* and D* Lite.

    python -m benchmarks.benchmark_speed_ace
    python -m benchmarks.benchmark_speed_ace --queries 200 --repeats 5 --maps fab_3600

Each query plans a route, lets the robot drive part of it, blocks an aisle still ahead and
replans. Every solve is repeated with fresh planners and the algorithm order rotates, so
no algorithm always runs first. Times cover the solve only (time.perf_counter_ns, garbage
collector paused), including the time corridor_alt needs to notice changed aisles. Map
loading, the shared constraint graph and the corridor index are reported separately.

P50, P95 (nearest rank) and P100 are taken over the queries, where a query counts with the
median of its repeats. "Raw max" is the slowest single solve, which on a desktop is mostly
noise from other processes. The run aborts if any travel time differs from Dijkstra by 1e-9 s or more
or if any corridor_alt route breaks a rule.

The maps are synthetic placeholders, not Micron layouts. fab_1200 and fab_3600 have long
aisles with a station every 4 m, which is what corridor contraction is made for. grid_30x30
has no corridors at all and shows what is left of the gain without them.

Known limit: corridor_alt pays a fixed cost per query, so on maps of up to about 100 nodes
plain A* has the better or an equal P50 even though it expands more states.
"""

from __future__ import annotations

import argparse
import gc
import math
import platform
import random
import statistics
import time
from collections.abc import Callable
from pathlib import Path

from benchmarks.run_all import cpu_name, grid_map
from planner.algorithms import ALGORITHMS
from planner.algorithms.corridor_alt import CorridorAltPlanner, corridor_index
from planner.graph import PlanningGraph
from planner.map_loader import load_map, load_robots, parse_map
from planner.models import FabMap

CONFIGS = Path(__file__).resolve().parent.parent / "configs"
ROBOT_IDS = ("class_a", "class_b", "class_c")
PLANNERS = {**ALGORITHMS, CorridorAltPlanner.name: CorridorAltPlanner}
OURS = CorridorAltPlanner.name
MAX_ERROR_S = 1e-9
WARM_UP_QUERIES = 5


def corridor_fab(rows: int, cols: int, seed: int, name: str) -> FabMap:
    """A fab-like floor: east-west aisles, north-south bays and a station every 4 m.

    Some bays are narrow shortcuts or too tight for a class C turn, a few segments are
    missing, flagged keep-out or crossed by a keep-out polygon, and some stations have a
    dead-end tool bay.
    """
    rng = random.Random(seed)
    step, across, down = 4, 10, 8  # metres per aisle piece, pieces per segment
    nodes: dict[str, tuple[int, int]] = {
        f"J{r}_{c}": (c * across * step, r * down * step) for r in range(rows) for c in range(cols)
    }
    edges = []
    zones = []

    def segment(tag: str, a: str, b: str, pieces: int, width: float, speed: float) -> None:
        if rng.random() < 0.06:
            return
        (ax, ay), (bx, by) = nodes[a], nodes[b]
        dx, dy = (bx - ax) // pieces, (by - ay) // pieces
        chain = [a, *(f"{tag}_{i}" for i in range(1, pieces)), b]
        for i, node in enumerate(chain[1:-1], 1):
            nodes[node] = ax + i * dx, ay + i * dy
        shut = rng.randrange(pieces) if rng.random() < 0.03 else -1
        for i, (u, v) in enumerate(zip(chain, chain[1:])):
            edges.append({
                "from": u, "to": v, "length_m": step, "aisle_width_m": width, "speed_limit_mps": speed,
                "keep_out": i == shut,
            })
        if rng.random() < 0.25:
            mouth = rng.randrange(1, pieces)
            x, y = nodes[chain[mouth]]
            nodes[f"{tag}_bay"] = (x, y + 4) if dx else (x + 4, y)
            edges.append({
                "from": chain[mouth], "to": f"{tag}_bay", "length_m": 4,
                "aisle_width_m": rng.choice([2.4, 3.0, 3.4]), "speed_limit_mps": 0.6,
            })
        elif rng.random() < 0.03:
            x, y = nodes[chain[pieces // 2]]
            zones.append({"id": f"Z_{tag}", "polygon": [[x - 1, y - 1], [x + 1, y - 1], [x + 1, y + 1], [x - 1, y + 1]]})

    for r in range(rows):
        trunk = r in (0, rows // 2, rows - 1)
        for c in range(cols - 1):
            segment(f"E{r}_{c}", f"J{r}_{c}", f"J{r}_{c + 1}", across, 3.6 if trunk else 3.4, 1.5 if trunk else 1.2)
    for r in range(rows - 1):
        for c in range(cols):
            width, speed = rng.choice([(3.4, 1.2), (3.4, 1.2), (3.0, 1.0), (3.0, 1.0), (2.4, 0.8), (1.35, 0.8)])
            segment(f"N{r}_{c}", f"J{r}_{c}", f"J{r + 1}_{c}", down, width, speed)
    return parse_map({
        "name": name,
        "nodes": [{"id": k, "x": x, "y": y} for k, (x, y) in nodes.items()],
        "edges": edges,
        "keep_out_zones": zones,
    })


MAPS: dict[str, Callable[[], FabMap]] = {
    "sample_fab": lambda: load_map(CONFIGS / "maps" / "sample_fab.json"),
    "medium_fab": lambda: load_map(CONFIGS / "maps" / "medium_fab.json"),
    "grid_30x30": lambda: grid_map(30, 2027),
    "fab_1200": lambda: corridor_fab(8, 10, 2027, "fab_1200"),
    "fab_3600": lambda: corridor_fab(13, 18, 2027, "fab_3600"),
}


def check(where: str, times: dict[str, float]) -> dict[str, float]:
    """Difference from Dijkstra per algorithm; raises if one reaches MAX_ERROR_S."""
    truth = times["dijkstra"]
    errors = {}
    for name, value in times.items():
        error = 0.0 if value == truth else abs(value - truth)
        if not error < MAX_ERROR_S:
            raise RuntimeError(f"{name} disagrees with dijkstra on {where}: {value} != {truth}")
        errors[name] = error
    return errors


def percentile(values: list[float], percent: int) -> float:
    """Nearest-rank percentile: always one of the measured values."""
    return sorted(values)[math.ceil(len(values) * percent / 100) - 1]


def run_map(fab_map: FabMap, queries: int, repeats: int, seed: int) -> dict:
    robots = load_robots(CONFIGS / "robot_classes" / "micron_placeholder.json")
    graphs = []
    graph_ms = []
    for robot_id in ROBOT_IDS:
        began = time.perf_counter_ns()
        graphs.append(PlanningGraph(fab_map, robots[robot_id]))
        graph_ms.append((time.perf_counter_ns() - began) / 1e6)
    indexes = [corridor_index(graph) for graph in graphs]

    rng = random.Random(seed)
    nodes = list(fab_map.nodes)
    names = list(PLANNERS)
    phases = ("initial", "replan")
    typical = {p: {n: [] for n in names} for p in phases}
    raw_max = {p: dict.fromkeys(names, 0.0) for p in phases}
    expanded = {p: dict.fromkeys(names, 0) for p in phases}
    worst_error = {p: dict.fromkeys(names, 0.0) for p in phases}
    no_route = done = sampled = 0
    while done < queries + WARM_UP_QUERIES:
        sampled += 1
        if sampled > 100 * (queries + WARM_UP_QUERIES):
            raise RuntimeError(f"map {fab_map.name} has too few legal queries")
        graph = graphs[sampled % len(graphs)]
        start, goal = rng.sample(nodes, 2)
        route = PLANNERS["dijkstra"](graph, start, goal).plan().path
        if not route:
            continue
        at = rng.randrange(len(route) - 1)
        ahead = rng.randrange(at, len(route) - 1)
        position, arrived_from = route[at], route[at - 1] if at else None
        blocked = route[ahead], route[ahead + 1]
        where = f"{fab_map.name} {graph.robot.id} {start}->{goal} blocked {blocked}"

        spent = {p: {n: [] for n in names} for p in phases}
        for turn in range(repeats):
            shift = (done + turn) % len(names)
            results = {p: {} for p in phases}
            gc.disable()
            for name in names[shift:] + names[:shift]:
                planner = PLANNERS[name](graph, start, goal)
                results["initial"][name] = planner.plan()
                edge = graph.block(*blocked)
                results["replan"][name] = planner.replan([edge], position, arrived_from)
                graph.unblock(*blocked)
            gc.enable()
            for phase in phases:
                for name, result in results[phase].items():
                    spent[phase][name].append(result.solve_ms)
                errors = check(f"{where} {phase}", {n: r.travel_time_s for n, r in results[phase].items()})
                for name, error in errors.items():
                    worst_error[phase][name] = max(worst_error[phase][name], error)
        first, second = results["initial"][OURS], results["replan"][OURS]
        broken = graph.validator.check_path(first.path)
        broken += graph.validator.check_path(second.path, arrived_from, {edge})
        if broken:
            raise RuntimeError(f"{OURS} broke a rule on {where}: {broken[0].message}")

        done += 1
        if done <= WARM_UP_QUERIES:
            continue
        no_route += not second.feasible
        for phase in phases:
            for name in names:
                typical[phase][name].append(statistics.median(spent[phase][name]))
                raw_max[phase][name] = max(raw_max[phase][name], *spent[phase][name])
                expanded[phase][name] += results[phase][name].expanded

    return {
        "map": fab_map, "queries": queries, "no_route": no_route,
        "graph_ms": statistics.median(graph_ms), "index_ms": statistics.median(i.build_ms for i in indexes),
        "states": max(g.n_states for g in graphs), "hubs": max(i.n_hubs for i in indexes),
        "landmarks": max(len(i.landmarks) for i in indexes),
        "rows": {
            phase: {
                name: {
                    "p50": statistics.median(typical[phase][name]), "p95": percentile(typical[phase][name], 95),
                    "p100": max(typical[phase][name]), "raw_max": raw_max[phase][name],
                    "expanded": expanded[phase][name] / queries, "error_s": worst_error[phase][name],
                }
                for name in names
            }
            for phase in phases
        },
    }


def report(result: dict) -> str:
    fab_map = result["map"]
    lines = [
        f"## {fab_map.name}: {len(fab_map.nodes)} nodes / {len(fab_map.edges)} edges",
        "",
        f"- {result['queries']} queries, {result['no_route']} without a route after the blockage; "
        f"all {OURS} routes legal",
        f"- Search states {result['states']} -> hubs {result['hubs']}, {result['landmarks']} landmarks; "
        f"offline per robot: shared graph {result['graph_ms']:.1f} ms, corridor index {result['index_ms']:.1f} ms",
        "",
        f"| Phase | Algorithm | P50 ms | P95 ms | P100 ms | Raw max ms | Mean expanded | Max error s "
        f"| {OURS} speedup P50 / P95 / P100 | {OURS} expands less by |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for phase, rows in result["rows"].items():
        ours = rows[OURS]
        for name, row in rows.items():
            gain = fewer = "-"
            if name != OURS:
                gain = " / ".join(f"{row[p] / ours[p]:.2f}x" for p in ("p50", "p95", "p100"))
                if row["expanded"]:
                    fewer = f"{100 * (1 - ours['expanded'] / row['expanded']):.1f}%"
            lines.append(
                f"| {phase} | {name} | {row['p50']:.4f} | {row['p95']:.4f} | {row['p100']:.4f} "
                f"| {row['raw_max']:.4f} | {row['expanded']:.1f} | {row['error_s']:.1e} | {gain} | {fewer} |"
            )
    return "\n".join(lines) + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--queries", type=int, default=100, help="timed queries per map")
    parser.add_argument("--repeats", type=int, default=3, help="solves per query and algorithm")
    parser.add_argument("--seed", type=int, default=2027)
    parser.add_argument("--maps", nargs="+", choices=MAPS, default=list(MAPS))
    args = parser.parse_args()
    if args.queries < 1 or args.repeats < 1:
        parser.error("--queries and --repeats must be at least 1")
    print("# Corridor-Contracted ALT A* speed benchmark\n")
    print(f"- CPU: {cpu_name()}; OS: {platform.platform()}; Python: {platform.python_version()}")
    print(f"- {args.queries} queries per map, {args.repeats} repeats, seed {args.seed}; synthetic placeholder maps\n")
    for name in args.maps:
        print(report(run_map(MAPS[name](), args.queries, args.repeats, args.seed)), flush=True)


if __name__ == "__main__":
    main()
