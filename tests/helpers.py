"""Shared fixtures and an independent optimality oracle."""

import math
import random
from pathlib import Path

from planner.constraints import ConstraintValidator
from planner.map_loader import load_map, load_robots, parse_map

ROOT = Path(__file__).resolve().parent.parent
CONFIGS = ROOT / "configs"
MAP_PATH = CONFIGS / "maps" / "sample_fab.json"
ROBOTS_PATH = CONFIGS / "robot_classes" / "micron_placeholder.json"

FAB = load_map(MAP_PATH)
ROBOTS = load_robots(ROBOTS_PATH)


def small_map(nodes, edges, zones=()):
    """nodes: {id: (x, y)}; edges: (u, v, width[, extra fields])."""
    return parse_map({
        "nodes": [{"id": k, "x": x, "y": y} for k, (x, y) in nodes.items()],
        "edges": [
            {
                "from": u, "to": v, "aisle_width_m": width, "speed_limit_mps": 1.0,
                "length_m": math.dist(nodes[u], nodes[v]), **(extra[0] if extra else {}),
            }
            for u, v, width, *extra in edges
        ],
        "keep_out_zones": [{"id": f"Z{i}", "polygon": polygon} for i, polygon in enumerate(zones)],
    })


def random_map(rng: random.Random, side: int = 5):
    """A jittered grid with missing edges, mixed widths and mixed speeds."""
    nodes = {
        f"{r}_{c}": (c * 10 + rng.uniform(-3, 3), r * 10 + rng.uniform(-3, 3)) for r in range(side) for c in range(side)
    }
    edges = []
    for r in range(side):
        for c in range(side):
            for dr, dc in ((0, 1), (1, 0), (1, 1)):
                if r + dr < side and c + dc < side and rng.random() < (0.85 if dr + dc == 1 else 0.25):
                    speed = {"speed_limit_mps": rng.choice([0.5, 0.8, 1.2, 1.5])}
                    edges.append((f"{r}_{c}", f"{r + dr}_{c + dc}", rng.choice([1.0, 1.35, 1.8, 2.4, 3.4]), speed))
    return small_map(nodes, edges)


def oracle_time(fab_map, robot, start, goal, arrived_from=None, times=None):
    """Bellman-Ford straight from the validator, sharing no code with the planners.

    `times` maps an edge index to an overriding travel time (inf for blocked).
    """
    validator = ConstraintValidator(fab_map, robot)
    moves = []
    for i, e in enumerate(fab_map.edges):
        if not validator.check_edge(e):
            t = e.length_m / min(robot.max_speed_mps, e.speed_limit_mps)
            t = (times or {}).get(i, t)
            moves += [(e.u, e.v, t), (e.v, e.u, t)]
    best = {(arrived_from, start): 0.0}
    changed = True
    while changed:
        changed = False
        for (prev, at), cost in list(best.items()):
            for u, v, t in moves:
                if u == at and cost + t < best.get((u, v), math.inf):
                    if prev is None or not validator.check_turn(prev, at, v):
                        best[u, v] = cost + t
                        changed = True
    return min((c for (_, at), c in best.items() if at == goal), default=math.inf)
