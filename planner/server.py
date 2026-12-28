"""Local JSON API in front of the planner, for the web demo.

    python -m planner.server
    python -m planner.server --port 8765 --map configs/maps/medium_fab.json --robots configs/robot_classes/micron_placeholder.json

The defaults are the map and robots of simulation/index.html. The page falls back to its
built-in planner when the server runs anything else.

    GET  /api/health    status, Python version, loaded map and robots
    GET  /api/config    the full map (same field names as the map file) and robot specs
    POST /api/plan      {robot, start, goal, algo?, blocked_edges?, clearing_time_s?, arrived_from?}
    POST /api/compare   same body; answers with dijkstra, astar and dstar_lite

`algo` is one of those three or corridor_alt, which prepares its index on the first query
per robot; that time is not part of `solve_ms`.

`blocked_edges` is a list of ["A2", "A3"] pairs or "A2-A3" strings. `clearing_time_s` is
one value for all of them or a list with one value each; null means unknown. Values that
do not exist (no route, unknown time) are null. Errors are {"error": {"code", "message"}}.

The server only listens on 127.0.0.1. Browsers may call it from pages on localhost and
from files opened directly; other sites need --allow-origin.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import platform
import sys
import threading
from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

from .algorithms import ALGORITHMS, make_planner
from .cli import CONFIGS, parse_edge, plan_dict, to_json
from .constraints import explain_shortest
from .decision import decide
from .graph import PlanningGraph
from .map_loader import load_map, load_robots
from .models import Blockage, FabMap, Robot

HOST = "127.0.0.1"
DEFAULT_PORT = 8765
MAX_BODY_BYTES = 64 * 1024
LOCAL_NAMES = {"127.0.0.1", "localhost", "::1"}
REQUEST_FIELDS = {"robot", "start", "goal", "algo", "blocked_edges", "clearing_time_s", "arrived_from"}


class ApiError(Exception):
    def __init__(self, status: int, code: str, message: str) -> None:
        super().__init__(message)
        self.status, self.code = status, code


def _name(body: dict, key: str, default: str | None = None) -> str:
    value = body.get(key, default)
    if not isinstance(value, str) or not value:
        raise ValueError(f"{key!r} must be a non-empty string")
    return value


def _clearing_time(value) -> float | None:
    if value is None:
        return None
    # The upper bound also catches inf, nan and integers too large for a float.
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not 0 <= value <= sys.float_info.max:
        raise ValueError("'clearing_time_s' must be zero or more; use null when unknown")
    return float(value)


def read_blockages(body: dict, fab_map: FabMap) -> list[Blockage]:
    items = body.get("blocked_edges")
    items = [] if items is None else items
    if not isinstance(items, list):
        raise ValueError("'blocked_edges' must be a list")
    edges = []
    for item in items:
        if isinstance(item, str):
            try:
                edges.append(parse_edge(item, fab_map))
            except ValueError:
                raise ValueError(f"blocked edge {item!r} is not an aisle 'from-to' on this map") from None
        elif isinstance(item, list) and len(item) == 2 and all(isinstance(n, str) for n in item):
            fab_map.edge_index(*item)
            edges.append(tuple(item))
        else:
            raise ValueError(f"blocked edge {item!r} must be [from, to] or 'from-to'")

    times = body.get("clearing_time_s")
    times = [_clearing_time(t) for t in times] if isinstance(times, list) else [_clearing_time(times)] * len(edges)
    if len(times) != len(edges):
        raise ValueError("'clearing_time_s' must be one value or a list as long as 'blocked_edges'")
    return [Blockage(u, v, t) for (u, v), t in zip(edges, times)]


class PlanService:
    """The API without HTTP: plain dicts in and out, ValueError on bad input."""

    def __init__(self, fab_map: FabMap, robots: dict[str, Robot]) -> None:
        self.map = fab_map
        self.robots = robots
        self.graphs = {robot.id: PlanningGraph(fab_map, robot) for robot in robots.values()}
        # decide() changes edge times while it works, and parallel solves would spoil the timing.
        self.lock = threading.Lock()

    def health(self) -> dict:
        return {
            "status": "ok",
            "python": platform.python_version(),
            "map": {"name": self.map.name, "nodes": len(self.map.nodes), "edges": len(self.map.edges)},
            "robots": [{"id": r.id, "name": r.name} for r in self.robots.values()],
            "algorithms": list(ALGORITHMS),
        }

    def config(self) -> dict:
        return {
            "map": {
                "name": self.map.name,
                "nodes": [asdict(n) for n in self.map.nodes.values()],
                "edges": [
                    {
                        "id": e.id, "from": e.u, "to": e.v, "length_m": e.length_m, "aisle_width_m": e.aisle_width_m,
                        "speed_limit_mps": e.speed_limit_mps, "keep_out": e.keep_out,
                        "status": "blocked" if e.blocked else "open", "kind": e.kind,
                    }
                    for e in self.map.edges
                ],
                "keep_out_zones": [asdict(z) for z in self.map.keep_out_zones],
            },
            "robots": [
                {**asdict(r), "required_width_m": r.required_width_m, "swept_diameter_m": r.swept_diameter_m}
                for r in self.robots.values()
            ],
        }

    def plan(self, body: dict) -> dict:
        return self._answer(body, lambda query: self._solve(_name(body, "algo", "astar"), *query))

    def compare(self, body: dict) -> dict:
        def solve_all(query: tuple) -> dict:
            results = [self._solve(name, *query) for name in ALGORITHMS]
            etas = [r["eta_s"] for r in results]
            return {"results": results, "agree": all(math.isclose(t, etas[0], rel_tol=1e-9) for t in etas)}

        return self._answer(body, solve_all)

    def _answer(self, body: dict, solve) -> dict:
        """Read the query, solve it, and add the part that does not depend on the algorithm."""
        unknown = body.keys() - REQUEST_FIELDS
        if unknown:
            raise ValueError(f"unknown field {min(unknown)!r}; allowed: {', '.join(sorted(REQUEST_FIELDS))}")
        robot, start, goal = (_name(body, key) for key in ("robot", "start", "goal"))
        arrived_from = None if body.get("arrived_from") is None else _name(body, "arrived_from")
        if robot not in self.graphs:
            raise ValueError(f"unknown robot {robot!r}; choose from {', '.join(self.graphs)}")
        graph = self.graphs[robot]
        blockages = read_blockages(body, self.map)
        with self.lock:
            solved = solve((graph, start, goal, arrived_from, blockages))
            # As in the CLI, only static rules reject the shortest path; `decision` covers live blockages.
            report = explain_shortest(self.map, graph.robot, start, goal, arrived_from, graph.blocked_edges())
        return {
            "map": self.map.name, "robot": robot, "start": start, "goal": goal, "arrived_from": arrived_from,
            **solved,
            "geometric_shortest": report and {"rejected": report.rejected, **asdict(report)},
        }

    @staticmethod
    def _solve(
        algorithm: str, graph: PlanningGraph, start: str, goal: str, arrived_from: str | None,
        blockages: list[Blockage],
    ) -> dict:
        """One algorithm's answer. The top-level route is the one to drive after the decision."""
        decision = replan_ms = None
        if blockages:
            decision = decide(graph, start, goal, blockages, arrived_from, algorithm)
            first, route, eta = decision.original, decision.route, decision.eta_s
            replan_ms = decision.detour.solve_ms if decision.detour else None
        else:
            first = route = make_planner(algorithm, graph, start, goal, arrived_from).plan()
            eta = route.travel_time_s
        feasible = route is not None and route.feasible
        return {
            "algo": algorithm,
            "feasible": feasible,
            "path": route.path if feasible else (),
            "distance_m": route.distance_m if feasible else math.inf,
            "travel_time_s": route.travel_time_s if feasible else math.inf,
            "eta_s": eta,
            "solve_ms": first.solve_ms,
            "replan_ms": replan_ms,
            "expanded": first.expanded,
            "decision": decision
            and {
                **asdict(decision),
                **{key: plan_dict(getattr(decision, key)) for key in ("original", "route", "detour")},
            },
        }


class PlannerServer(ThreadingHTTPServer):
    daemon_threads = True
    # On Windows this option would let a second server share the port without any error.
    allow_reuse_address = os.name != "nt"

    def __init__(self, service: PlanService, port: int = DEFAULT_PORT, allow_origins: tuple[str, ...] = ()) -> None:
        self.service = service
        self.allow_origins = frozenset(origin.rstrip("/") for origin in allow_origins)
        super().__init__((HOST, port), Handler)

    def origin_allowed(self, origin: str) -> bool:
        if origin == "null" or origin in self.allow_origins:  # "null" is a page opened from disk
            return True
        try:
            parts = urlsplit(origin)
            return parts.scheme in ("http", "https") and parts.hostname in LOCAL_NAMES
        except ValueError:
            return False


class Handler(BaseHTTPRequestHandler):
    server: PlannerServer
    timeout = 10
    routes = {
        "/api/health": ("GET", PlanService.health),
        "/api/config": ("GET", PlanService.config),
        "/api/plan": ("POST", PlanService.plan),
        "/api/compare": ("POST", PlanService.compare),
    }

    def do_GET(self) -> None:
        self._handle("GET")

    def do_POST(self) -> None:
        self._handle("POST")

    def do_OPTIONS(self) -> None:
        self._handle("OPTIONS")

    def _handle(self, method: str) -> None:
        try:
            raw = self._read_body() if method == "POST" else b""
            self._check_caller()
            if method == "OPTIONS":
                self._reply(204, None)
                return
            path = urlsplit(self.path).path
            if path not in self.routes:
                raise ApiError(404, "NOT_FOUND", f"no such endpoint; try {', '.join(self.routes)}")
            expected, action = self.routes[path]
            if method != expected:
                raise ApiError(405, "METHOD_NOT_ALLOWED", f"{path} needs {expected}")
            args = (self._parse(raw),) if method == "POST" else ()
            try:
                answer = action(self.server.service, *args)
            except ValueError as exc:
                raise ApiError(400, "INVALID_REQUEST", str(exc)) from exc
            self._reply(200, answer)
        except ApiError as exc:
            self._reply_error(exc.status, exc.code, str(exc))
        except (ConnectionError, TimeoutError):
            self.close_connection = True  # the client went away
        except Exception as exc:  # keep serving, and keep the answer JSON
            self.log_error("internal error: %r", exc)
            self._reply_error(500, "INTERNAL_ERROR", "internal error; see the server log")

    def _check_caller(self) -> None:
        """Refuse foreign sites, including ones that point their own host name at 127.0.0.1."""
        host, origin = self.headers.get("Host"), self.headers.get("Origin")
        try:
            local = host is None or urlsplit(f"//{host}").hostname in LOCAL_NAMES
        except ValueError:
            local = False
        if not local:
            raise ApiError(403, "FORBIDDEN_HOST", "this API only answers to localhost")
        if origin is not None and not self.server.origin_allowed(origin):
            raise ApiError(403, "FORBIDDEN_ORIGIN", f"origin {origin} is not allowed; see --allow-origin")

    def _read_body(self) -> bytes:
        try:
            length = int(self.headers.get("Content-Length", ""))
        except ValueError:
            length = -1
        if length < 0:
            raise ApiError(411, "LENGTH_REQUIRED", "a valid Content-Length is required")
        if length > MAX_BODY_BYTES:
            # Read a moderate excess, otherwise the closing socket can discard our answer.
            self.rfile.read(min(length, 16 * MAX_BODY_BYTES))
            raise ApiError(413, "BODY_TOO_LARGE", f"the body may be at most {MAX_BODY_BYTES} bytes")
        return self.rfile.read(length)

    @staticmethod
    def _parse(raw: bytes) -> dict:
        try:
            body = json.loads(raw)
        except (ValueError, RecursionError) as exc:
            raise ApiError(400, "INVALID_JSON", f"the body is not valid JSON: {exc}") from exc
        if not isinstance(body, dict):
            raise ApiError(400, "INVALID_JSON", "the body must be a JSON object")
        return body

    def _reply_error(self, status: int, code: str, message: str) -> None:
        self._reply(status, {"error": {"code": code, "message": message}})

    def _reply(self, status: int, payload: dict | None) -> None:
        data = b""
        if payload is not None:
            data = json.dumps(to_json(payload), ensure_ascii=False, allow_nan=False).encode("utf-8", "replace")
        self.send_response(status)
        headers = getattr(self, "headers", None)  # missing when the request line itself was bad
        origin = headers.get("Origin") if headers else None
        self.send_header("Vary", "Origin")
        if origin is not None and self.server.origin_allowed(origin):
            self.send_header("Access-Control-Allow-Origin", origin)
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            if headers.get("Access-Control-Request-Private-Network") == "true":
                self.send_header("Access-Control-Allow-Private-Network", "true")
        if status == 405:
            self.send_header("Allow", f"{self.routes[urlsplit(self.path).path][0]}, OPTIONS")
        if payload is not None:
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(data)

    def send_error(self, code: int, message: str | None = None, explain: str | None = None) -> None:
        """Errors raised by http.server itself (bad request line, unknown method), as JSON."""
        self._reply_error(int(code), "HTTP_ERROR", message or "bad request")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="python -m planner.server", description=__doc__.splitlines()[0])
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help="TCP port on 127.0.0.1; 0 picks a free one")
    parser.add_argument("--map", default=str(CONFIGS / "maps" / "web_demo.json"), help="map JSON file")
    parser.add_argument(
        "--robots", default=str(CONFIGS / "robot_classes" / "web_demo.json"), help="robot classes JSON file"
    )
    parser.add_argument(
        "--allow-origin", action="append", default=[], metavar="URL",
        help="extra web origin that may call the API, for example https://user.github.io; repeatable",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8", errors="replace")  # Windows consoles default to a legacy code page
    args = build_parser().parse_args(argv)
    try:
        service = PlanService(load_map(args.map), load_robots(args.robots))
        server = PlannerServer(service, args.port, tuple(args.allow_origin))
    except (ValueError, OverflowError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    except OSError as exc:
        print(f"error: cannot listen on {HOST}:{args.port}: {exc.strerror}", file=sys.stderr)
        return 2
    with server:
        print(f"Serving {service.map.name} on http://{HOST}:{server.server_port}/api/health (Ctrl+C stops)", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
