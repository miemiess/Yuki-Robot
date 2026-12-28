"""Map-frame message contracts and topology decisions without ROS imports."""

from __future__ import annotations

import json
import math
import time
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

from planner.algorithms import make_planner
from planner.decision import CONTINUE, DETOUR, WAIT, Decision, decide
from planner.graph import PlanningGraph
from planner.map_loader import load_map, load_robots
from planner.models import Blockage, PlanResult

MAP_FRAME = "map"
PREVIEW_MAX_MPS = 0.2
PREVIEW_LEASE_S = 3.0
Stamp = tuple[int, int]


@dataclass(frozen=True)
class BridgeOutput:
    path: dict                 # nav_msgs/Path
    twist: dict                # geometry_msgs/Twist
    decision_status: dict      # std_msgs/String containing strict JSON


@dataclass(frozen=True)
class Closure:
    estimate_s: float | None
    deadline_s: float | None


def _finite(value: object) -> float:
    if type(value) not in (float, int):
        raise ValueError("expected a finite number")
    try:
        value = float(value)
    except OverflowError as exc:
        raise ValueError("expected a finite number") from exc
    if not math.isfinite(value):
        raise ValueError("expected a finite number")
    return value


def _header(stamp: Stamp) -> dict:
    return {"frame_id": MAP_FRAME, "stamp": {"sec": stamp[0], "nanosec": stamp[1]}}


def _quaternion(yaw: float) -> dict:
    return {"x": 0.0, "y": 0.0, "z": math.sin(yaw / 2), "w": math.cos(yaw / 2)}


def _unique_object(pairs: list[tuple[str, object]]) -> dict:
    result = dict(pairs)
    if len(result) != len(pairs):
        raise ValueError("duplicate JSON field")
    return result


class BridgeCore:
    """Single-robot, single-threaded bridge from a configured topological start."""

    def __init__(
        self,
        graph: PlanningGraph,
        start_node: str,
        arrived_from: str | None = None,
        *,
        goal_snap_m: float = 0.25,
        simulation_preview: bool = False,
        monotonic: Callable[[], float] = time.monotonic,
    ) -> None:
        graph.start_state(start_node, arrived_from)
        self.goal_snap_m = _finite(goal_snap_m)
        if self.goal_snap_m <= 0:
            raise ValueError("goal_snap_m must be positive")
        self.graph = graph
        self.start_node = start_node
        self.arrived_from = arrived_from
        self.simulation_preview = simulation_preview
        self._monotonic = monotonic
        self._goal: str | None = None
        self._goal_yaw = 0.0
        self._goal_error: str | None = None
        self._closure_error: str | None = None
        self._closures: dict[int, Closure] = {}
        self._next_deadline: float | None = None
        self._preview_until = -math.inf
        self._speed = 0.0

    @classmethod
    def from_files(
        cls, map_file: str | Path, robots_file: str | Path, robot_id: str,
        start_node: str, arrived_from: str | None = None, **options,
    ) -> BridgeCore:
        fab_map = load_map(map_file)
        robots = load_robots(robots_file)
        if robot_id not in robots:
            raise ValueError(f"unknown robot {robot_id!r}")
        return cls(PlanningGraph(fab_map, robots[robot_id]), start_node, arrived_from, **options)

    def _read_goal(self, message: dict) -> tuple[str, float]:
        header = message["header"]
        if header["frame_id"] != MAP_FRAME:
            raise ValueError("goal frame_id must be map")
        stamp = header["stamp"]
        sec, nanosec = stamp["sec"], stamp["nanosec"]
        if (type(sec) is not int or not -(2**31) <= sec < 2**31
                or type(nanosec) is not int or not 0 <= nanosec < 10**9):
            raise ValueError("invalid goal timestamp")

        position = message["pose"]["position"]
        x, y, z = (_finite(position[axis]) for axis in "xyz")
        if abs(z) > 1e-3:
            raise ValueError("goal must be on the map plane")
        orientation = message["pose"]["orientation"]
        qx, qy, qz, qw = (_finite(orientation[axis]) for axis in "xyzw")
        if (abs(qx) > 1e-6 or abs(qy) > 1e-6
                or not math.isclose(math.hypot(qx, qy, qz, qw), 1.0, abs_tol=1e-6)):
            raise ValueError("goal orientation must be a unit planar quaternion")
        yaw = math.atan2(2 * qw * qz, qw * qw - qz * qz)

        nearest = sorted(
            (math.hypot(node.x - x, node.y - y), node.id) for node in self.graph.map.nodes.values()
        )
        if nearest[0][0] > self.goal_snap_m:
            raise ValueError("no map node within goal_snap_m")
        if len(nearest) > 1 and math.isclose(nearest[0][0], nearest[1][0], rel_tol=0.0, abs_tol=1e-9):
            raise ValueError("goal is equidistant from two map nodes")
        return nearest[0][1], yaw

    def set_goal(self, message: dict, stamp: Stamp) -> BridgeOutput:
        self._preview_until = -math.inf
        try:
            self._goal, self._goal_yaw = self._read_goal(message)
        except (KeyError, TypeError, ValueError) as exc:
            self._goal = None
            self._goal_error = f"invalid goal pose: {exc}"
        else:
            self._goal_error = None
            if self.simulation_preview and self._closure_error is None:
                self._preview_until = self._monotonic() + PREVIEW_LEASE_S
        return self.refresh(stamp)

    def _read_closures(self, data: str, now: float) -> dict[int, Closure]:
        if not isinstance(data, str) or len(data) > 65_536:
            raise ValueError("expected a JSON string of at most 65536 characters")
        message = json.loads(data, object_pairs_hook=_unique_object)
        if not isinstance(message, dict) or set(message) != {"edges"} or not isinstance(message["edges"], list):
            raise ValueError('expected {"edges": [...]}')
        closures: dict[int, Closure] = {}
        for item in message["edges"]:
            if not isinstance(item, dict) or set(item) != {"edge", "clearing_time_s"}:
                raise ValueError("each blockage needs edge and clearing_time_s")
            pair = item["edge"]
            if not isinstance(pair, list) or len(pair) != 2 or not all(isinstance(node, str) for node in pair):
                raise ValueError("edge must be a pair of node IDs")
            index = self.graph.map.edge_index(*pair)
            estimate = item["clearing_time_s"]
            if estimate is not None:
                estimate = _finite(estimate)
                if estimate < 0:
                    raise ValueError("clearing_time_s must be nonnegative or null")
            if index in closures and closures[index].estimate_s != estimate:
                raise ValueError("conflicting estimates for the same undirected edge")
            previous = self._closures.get(index)
            if previous is not None and previous.estimate_s == estimate:
                closures[index] = previous
            else:
                closures[index] = Closure(estimate, now + estimate if estimate else None)
        return closures

    def set_blocked_edges(self, data: str, stamp: Stamp) -> BridgeOutput:
        try:
            self._closures = self._read_closures(data, self._monotonic())
        except (ValueError, RecursionError) as exc:
            self._closure_error = f"invalid blockage snapshot: {exc}"
            self._preview_until = -math.inf
        else:
            self._closure_error = None
        return self.refresh(stamp)

    def _blockages(self) -> list[Blockage]:
        now = self._monotonic()
        pending = []
        blockages = []
        for index, closure in sorted(self._closures.items()):
            edge = self.graph.map.edges[index]
            deadline = closure.deadline_s
            remaining = None
            if deadline is not None and deadline > now:
                pending.append(deadline)
                remaining = deadline - now
            blockages.append(Blockage(edge.u, edge.v, remaining))
        self._next_deadline = min(pending, default=None)
        return blockages

    def tick(self, stamp: Stamp) -> BridgeOutput | None:
        """Replan when an estimate expires. An expired estimate never opens an aisle."""
        if self._next_deadline is not None and self._monotonic() >= self._next_deadline:
            return self.refresh(stamp)
        return None

    def twist(self) -> dict:
        speed = self._speed if self._monotonic() < self._preview_until else 0.0
        return {
            "linear": {"x": speed, "y": 0.0, "z": 0.0},
            "angular": {"x": 0.0, "y": 0.0, "z": 0.0},
        }

    def _path_message(self, route: tuple[str, ...], stamp: Stamp) -> dict:
        nodes = [self.graph.map.nodes[node_id] for node_id in route]
        poses = []
        for index, node in enumerate(nodes):
            yaw = self._goal_yaw
            if index + 1 < len(nodes):
                following = nodes[index + 1]
                yaw = math.atan2(following.y - node.y, following.x - node.x)
            poses.append({
                "header": _header(stamp),
                "pose": {
                    "position": {"x": node.x, "y": node.y, "z": 0.0},
                    "orientation": _quaternion(yaw),
                },
            })
        return {"header": _header(stamp), "poses": poses}

    def refresh(self, stamp: Stamp) -> BridgeOutput:
        """Plan from the configured start and replace all previously issued output."""
        self._speed = 0.0
        blockages = self._blockages()
        decision: Decision | None = None
        original: PlanResult | None = None
        active: PlanResult | None = None
        detail = self._closure_error or self._goal_error
        detail_zh = None
        if detail:
            action = "INVALID_INPUT"
        elif self._goal is None:
            action = "IDLE"
        elif self._goal == self.start_node or not blockages:
            original = make_planner("auto", self.graph, self.start_node, self._goal, self.arrived_from).plan()
            if original.feasible:
                active = original
                action = "ARRIVED" if self._goal == self.start_node else CONTINUE
            else:
                action = "NO_ROUTE"
        else:
            decision = decide(self.graph, self.start_node, self._goal, blockages, self.arrived_from, "auto")
            original = decision.original
            action = decision.action if original.feasible else "NO_ROUTE"
            if action in (CONTINUE, DETOUR):
                active = decision.route
            detail, detail_zh = decision.explanation, decision.explanation_zh

        route = active.path if active else ()
        if self.simulation_preview and len(route) > 1:
            edge = self.graph.map.edge_between(*route[:2])
            self._speed = min(PREVIEW_MAX_MPS, edge.speed_limit_mps, self.graph.robot.max_speed_mps)

        eta = decision.eta_s if decision else (active.travel_time_s if active else None)
        status = {
            "header": _header(stamp),
            "action": action,
            "start_node": self.start_node,
            "goal_node": self._goal,
            "route": list(route),
            "original_route": list(original.path) if original else [],
            "algorithm": original.algorithm if original else None,
            "eta_s": eta if eta is not None and math.isfinite(eta) else None,
            "hold_node": decision.hold_node if decision else None,
            "detail": detail,
            "detail_zh": detail_zh,
        }
        if action == WAIT:
            status["wait_s"] = decision.t_clear_s
        return BridgeOutput(self._path_message(route, stamp), self.twist(), {"data": json.dumps(status, allow_nan=False)})
