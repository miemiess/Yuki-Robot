"""Load and validate map, robot and scenario JSON files."""

from __future__ import annotations

import json
import math
from pathlib import Path

from .models import Blockage, Edge, FabMap, KeepOutZone, Node, Robot

SCHEMA_VERSION = 1
LENGTH_TOLERANCE_M = 1e-3


class ConfigError(ValueError):
    """A configuration file is missing, malformed or inconsistent."""


def _read(path: str | Path) -> dict:
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    except OSError as exc:
        raise ConfigError(f"cannot read {path}: {exc.strerror}") from exc
    except ValueError as exc:
        raise ConfigError(f"{path} is not valid JSON: {exc}") from exc
    if not isinstance(data, dict):
        raise ConfigError(f"{path}: top level must be an object")
    if data.get("schema_version") != SCHEMA_VERSION:
        raise ConfigError(f"{path}: schema_version must be {SCHEMA_VERSION}")
    return data


def _get(obj: dict, key: str, where: str):
    if not isinstance(obj, dict) or key not in obj:
        raise ConfigError(f"{where}: missing field {key!r}")
    return obj[key]


def _list(obj: dict, key: str, where: str) -> list:
    value = _get(obj, key, where)
    if not isinstance(value, list) or not value:
        raise ConfigError(f"{where}: {key!r} must be a non-empty list")
    return value


def _text(obj: dict, key: str, where: str) -> str:
    value = _get(obj, key, where)
    if not isinstance(value, str) or not value:
        raise ConfigError(f"{where}: {key!r} must be a non-empty string")
    return value


def _flag(obj: dict, key: str, default: bool, where: str) -> bool:
    value = obj.get(key, default)
    if not isinstance(value, bool):
        raise ConfigError(f"{where}: {key!r} must be true or false")
    return value


def _number(value, where: str, *, minimum: float = -math.inf, positive: bool = False) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ConfigError(f"{where}: expected a finite number, got {value!r}")
    if value < minimum or (positive and value <= 0):
        raise ConfigError(f"{where}: {value!r} is out of range")
    return float(value)


def parse_map(data: dict, where: str = "map") -> FabMap:
    nodes: dict[str, Node] = {}
    for item in _list(data, "nodes", where):
        node_id = _text(item, "id", f"{where} node")
        at = f"{where} node {node_id}"
        if node_id in nodes:
            raise ConfigError(f"{at}: duplicate id")
        nodes[node_id] = Node(
            node_id,
            _number(_get(item, "x", at), f"{at}.x"),
            _number(_get(item, "y", at), f"{at}.y"),
            _flag(item, "safe_hold", True, at),
            item.get("label", ""),
        )

    edges: list[Edge] = []
    seen: set[frozenset[str]] = set()
    for item in _list(data, "edges", where):
        u, v = _text(item, "from", f"{where} edge"), _text(item, "to", f"{where} edge")
        at = f"{where} edge {u}-{v}"
        if u not in nodes or v not in nodes:
            raise ConfigError(f"{at}: unknown endpoint")
        if u == v or frozenset((u, v)) in seen:
            raise ConfigError(f"{at}: self-loop or duplicate edge; split parallel aisles with a node")
        seen.add(frozenset((u, v)))
        length = _number(_get(item, "length_m", at), f"{at}.length_m", positive=True)
        straight = math.hypot(nodes[u].x - nodes[v].x, nodes[u].y - nodes[v].y)
        if length < straight - LENGTH_TOLERANCE_M:
            # A shorter-than-straight edge would break the A* / D* Lite lower bound.
            raise ConfigError(f"{at}: length_m {length} is shorter than the straight line {straight:.3f}")
        status = item.get("status", "open")
        if status not in ("open", "blocked"):
            raise ConfigError(f"{at}: status must be 'open' or 'blocked'")
        edges.append(
            Edge(
                u,
                v,
                max(length, straight),
                _number(_get(item, "aisle_width_m", at), f"{at}.aisle_width_m", positive=True),
                _number(_get(item, "speed_limit_mps", at), f"{at}.speed_limit_mps", positive=True),
                _flag(item, "keep_out", False, at),
                status == "blocked",
                item.get("kind", ""),
            )
        )

    zones = []
    for item in data.get("keep_out_zones", []):
        zone_id = _text(item, "id", f"{where} keep_out_zone")
        at = f"{where} keep_out_zone {zone_id}"
        points = _list(item, "polygon", at)
        if len(points) < 3 or any(not isinstance(p, list) or len(p) != 2 for p in points):
            raise ConfigError(f"{at}: polygon needs at least three [x, y] points")
        polygon = tuple((_number(x, at), _number(y, at)) for x, y in points)
        zones.append(KeepOutZone(zone_id, polygon, item.get("label", "")))

    return FabMap(data.get("name", where), nodes, tuple(edges), tuple(zones))


def load_map(path: str | Path) -> FabMap:
    return parse_map(_read(path), str(path))


def load_robots(path: str | Path) -> dict[str, Robot]:
    robots: dict[str, Robot] = {}
    for item in _list(_read(path), "robots", str(path)):
        robot_id = _text(item, "id", f"{path} robot")
        at = f"{path} robot {robot_id}"
        if robot_id in robots:
            raise ConfigError(f"{at}: duplicate id")
        robots[robot_id] = Robot(
            robot_id,
            item.get("name", robot_id),
            _number(_get(item, "width_m", at), f"{at}.width_m", positive=True),
            _number(_get(item, "length_m", at), f"{at}.length_m", positive=True),
            _number(_get(item, "clearance_m", at), f"{at}.clearance_m", minimum=0),
            _number(_get(item, "max_speed_mps", at), f"{at}.max_speed_mps", positive=True),
            _number(_get(item, "turn_diameter_m", at), f"{at}.turn_diameter_m", minimum=0),
            item.get("source", ""),
        )
    return robots


def parse_blockages(items: list[dict], where: str) -> list[Blockage]:
    result = []
    for item in items:
        edge = _get(item, "edge", where)
        if not isinstance(edge, list) or len(edge) != 2:
            raise ConfigError(f"{where}: blockage edge must be [from, to]")
        clearing = item.get("clearing_time_s")
        if clearing is not None:
            clearing = _number(clearing, f"{where}.clearing_time_s", minimum=0)
        result.append(Blockage(edge[0], edge[1], clearing))
    return result


def load_scenarios(path: str | Path) -> tuple[FabMap, dict[str, Robot], list[dict]]:
    """Return the map, the robots and the cases, with blockages parsed.

    The map and robot paths inside the file are relative to the file itself.
    """
    path = Path(path)
    data = _read(path)
    fab_map = load_map(path.parent / _text(data, "map", str(path)))
    robots = load_robots(path.parent / _text(data, "robots", str(path)))
    cases = []
    for item in _list(data, "cases", str(path)):
        at = f"{path} case {_text(item, 'id', f'{path} case')}"
        if _text(item, "robot", at) not in robots:
            raise ConfigError(f"{at}: unknown robot {item['robot']!r}")
        blockages = parse_blockages(item.get("blockages", []), at)
        try:
            for key in ("start", "goal"):
                fab_map.require_node(_text(item, key, at))
            for b in blockages:
                fab_map.edge_index(b.u, b.v)
            if "arrived_from" in item:
                fab_map.edge_index(item["arrived_from"], item["start"])
        except ConfigError:
            raise
        except ValueError as exc:
            raise ConfigError(f"{at}: {exc}") from exc
        cases.append({**item, "blockages": blockages})
    return fab_map, robots, cases
