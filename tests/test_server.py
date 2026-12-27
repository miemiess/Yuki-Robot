"""Loopback tests of the JSON API over real sockets."""

import http.client
import json
import platform
import subprocess
import sys
import threading
import unittest
from concurrent.futures import ThreadPoolExecutor
from unittest import mock

from helpers import CONFIGS, FAB, ROBOTS, ROOT
from planner.algorithms import ALGORITHMS
from planner.map_loader import parse_map
from planner.server import MAX_BODY_BYTES, Handler, PlannerServer, PlanService

TRUNK = {"robot": "class_b", "start": "A2", "goal": "G1", "arrived_from": "A1"}
CUT = [["A2", "A3"], ["P1", "P2"], ["M2", "M3"], ["N2", "N3"]]
PAGES = "https://demo.example"


class ServerTestCase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        quiet = mock.patch.object(Handler, "log_message")
        quiet.start()
        cls.addClassCleanup(quiet.stop)
        cls.server = PlannerServer(PlanService(FAB, ROBOTS), 0, (PAGES,))
        cls.port = cls.server.server_port
        threading.Thread(target=cls.server.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True).start()

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()

    def request(self, method, path, body=None, headers=None):
        """Return (status, headers, parsed JSON or None)."""
        connection = http.client.HTTPConnection("127.0.0.1", self.port, timeout=30)
        try:
            if body is not None and not isinstance(body, bytes):
                body = json.dumps(body).encode()
            connection.request(method, path, body, headers or {})
            response = connection.getresponse()
            raw = response.read()
            return response.status, response.headers, json.loads(raw, parse_constant=self.fail) if raw else None
        finally:
            connection.close()

    def post(self, path, body):
        status, _, data = self.request("POST", path, body)
        self.assertEqual(status, 200, data)
        return data

    def assert_error(self, answer, status, code, message=""):
        self.assertEqual((answer[0], answer[2]["error"]["code"]), (status, code), answer[2])
        self.assertIn(message, answer[2]["error"]["message"])


class ReadEndpointsTest(ServerTestCase):
    def test_listens_on_loopback_only(self):
        self.assertEqual(self.server.server_address[0], "127.0.0.1")

    def test_health(self):
        status, headers, data = self.request("GET", "/api/health")
        self.assertEqual((status, data["status"], data["python"]), (200, "ok", platform.python_version()))
        self.assertEqual(data["map"], {"name": "sample_fab", "nodes": 21, "edges": 32})
        self.assertEqual([r["id"] for r in data["robots"]], list(ROBOTS))
        self.assertEqual(headers["Content-Type"], "application/json; charset=utf-8")

    def test_config_round_trips_through_the_map_loader(self):
        data = self.request("GET", "/api/config")[2]
        self.assertEqual(parse_map(data["map"]), FAB)
        self.assertEqual([r["id"] for r in data["robots"]], list(ROBOTS))
        for robot in data["robots"]:
            self.assertEqual(robot["swept_diameter_m"], ROBOTS[robot["id"]].swept_diameter_m)


class PlanEndpointTest(ServerTestCase):
    def test_plain_route(self):
        for algorithm in ALGORITHMS:
            data = self.post("/api/plan", {"robot": "class_b", "start": "S3", "goal": "G2", "algo": algorithm})
            self.assertEqual(data["path"], ["S3", "M1", "M2", "M3", "M4", "G2"])
            self.assertEqual((data["feasible"], data["distance_m"], data["algo"]), (True, 40, algorithm))
            self.assertEqual(data["eta_s"], data["travel_time_s"])
            self.assertGreater(data["solve_ms"], 0)
            self.assertFalse(data["geometric_shortest"]["rejected"])
            self.assertIsNone(data["decision"])

    def test_rejected_shortest_path(self):
        data = self.post("/api/plan", {"robot": "class_c", "start": "S3", "goal": "G2"})
        self.assertEqual((data["algo"], data["feasible"]), ("astar", True))
        shortest = data["geometric_shortest"]
        self.assertTrue(shortest["rejected"])
        self.assertEqual(shortest["violations"][0]["code"], "INSUFFICIENT_AISLE_WIDTH")
        self.assertTrue(shortest["violations"][0]["message_zh"])

    def test_decisions(self):
        cases = (
            ([["A2", "A3"]], 8, "WAIT", 28),
            (["A2-A3"], 20, "WAIT", 40),
            ([["A3", "A2"]], 45, "DETOUR", 40),
            ([["A2", "A3"]], None, "DETOUR", 40),
            ([["S2", "N1"]], 5, "CONTINUE", 20),
            (CUT, None, "SAFE_HOLD", None),
            (CUT, [100, 10, None, None], "WAIT", 50),
        )
        for blocked, clearing, action, eta in cases:
            with self.subTest(blocked=blocked, clearing=clearing):
                data = self.post("/api/plan", {**TRUNK, "blocked_edges": blocked, "clearing_time_s": clearing})
                self.assertEqual((data["decision"]["action"], data["feasible"]), (action, action != "SAFE_HOLD"))
                if eta is None:
                    self.assertEqual((data["eta_s"], data["path"]), (None, []))
                else:
                    self.assertAlmostEqual(data["eta_s"], eta)
                self.assertEqual(data["replan_ms"] is None, action == "CONTINUE")

    def test_edge_queries(self):
        same = self.post("/api/plan", {"robot": "class_a", "start": "S1", "goal": "S1"})
        self.assertEqual((same["path"], same["eta_s"], same["feasible"]), (["S1"], 0, True))
        stuck = self.post("/api/plan", {"robot": "yuki_1x2", "start": "S1", "goal": "P1"})
        self.assertEqual((stuck["feasible"], stuck["path"], stuck["eta_s"], stuck["distance_m"]), (False, [], None, None))
        self.assertTrue(stuck["geometric_shortest"]["rejected"])

    def test_requests_do_not_leak_into_each_other(self):
        plain = {"robot": "class_b", "start": "A2", "goal": "G1"}
        blocked = {**plain, "blocked_edges": CUT}

        def ask(i):
            return self.post("/api/plan", blocked if i % 2 else {**plain, "algo": list(ALGORITHMS)[i % 3]})

        with ThreadPoolExecutor(8) as pool:
            for i, data in enumerate(pool.map(ask, range(40))):
                self.assertEqual(data["feasible"], i % 2 == 0)
                self.assertEqual(data["path"], [] if i % 2 else ["A2", "A3", "A4", "G1"])


class CompareEndpointTest(ServerTestCase):
    def test_three_algorithms(self):
        for extra in ({}, {"blocked_edges": [["A2", "A3"]], "clearing_time_s": 45}, {"blocked_edges": CUT}):
            data = self.post("/api/compare", {**TRUNK, **extra})
            self.assertEqual([r["algo"] for r in data["results"]], list(ALGORITHMS))
            self.assertTrue(data["agree"])
            self.assertEqual(len({json.dumps(r["path"]) for r in data["results"]}), 1)
            for result in data["results"]:
                self.assertGreater(result["solve_ms"], 0)
                self.assertEqual(result["replan_ms"] is not None, bool(extra))


class ErrorTest(ServerTestCase):
    def test_invalid_requests(self):
        cases = (
            ({"robot": "class_z"}, "unknown robot"),
            ({"robot": None}, "'robot' must be"),
            ({"start": "Q9"}, "unknown node"),
            ({"goal": 5}, "'goal' must be"),
            ({"algo": "bfs"}, "unknown algorithm"),
            ({"arrived_from": "G4"}, "no edge between"),
            ({"blocked_edges": "A2-A3"}, "must be a list"),
            ({"blocked_edges": ["A2A3"]}, "not an aisle"),
            ({"blocked_edges": [["S1", "G1"]]}, "no edge between"),
            ({"blocked_edges": [["A2"]]}, "must be [from, to]"),
            ({"blocked_edges": [["A2", ["A3"]]]}, "must be [from, to]"),
            ({"blocked_edges": [["A2", "A3"]], "clearing_time_s": -1}, "zero or more"),
            ({"blocked_edges": [["A2", "A3"]], "clearing_time_s": "8"}, "zero or more"),
            ({"blocked_edges": [["A2", "A3"]], "clearing_time_s": True}, "zero or more"),
            ({"blocked_edges": [["A2", "A3"]], "clearing_time_s": float("nan")}, "zero or more"),
            ({"blocked_edges": [["A2", "A3"]], "clearing_time_s": 10**400}, "zero or more"),
            ({"blocked_edges": [["A2", "A3"]], "clearing_time_s": [1, 2]}, "as long as"),
            ({"blockedEdges": []}, "unknown field"),
        )
        for path in ("/api/plan", "/api/compare"):
            for change, message in cases:
                if path == "/api/compare" and "algo" in change:
                    continue  # ignored there
                with self.subTest(path, change=str(change)[:60]):
                    self.assert_error(self.request("POST", path, {**TRUNK, **change}), 400, "INVALID_REQUEST", message)

    def test_bad_bodies(self):
        for body in (b"", b"{", b"\xff", b"[1]", b"null", b"[" * 60000):
            with self.subTest(body[:5]):
                self.assert_error(self.request("POST", "/api/plan", body), 400, "INVALID_JSON")
        self.assert_error(self.request("POST", "/api/plan", b" " * (MAX_BODY_BYTES + 1)), 413, "BODY_TOO_LARGE")
        self.assert_error(self.request("POST", "/api/plan", headers={"Content-Length": "x"}), 411, "LENGTH_REQUIRED")

    def test_wrong_path_or_method(self):
        self.assert_error(self.request("GET", "/"), 404, "NOT_FOUND")
        self.assert_error(self.request("GET", "/../planner/server.py"), 404, "NOT_FOUND")
        answer = self.request("GET", "/api/plan")
        self.assert_error(answer, 405, "METHOD_NOT_ALLOWED")
        self.assertEqual(answer[1]["Allow"], "POST, OPTIONS")
        self.assert_error(self.request("POST", "/api/health", {}), 405, "METHOD_NOT_ALLOWED")
        self.assert_error(self.request("DELETE", "/api/plan"), 501, "HTTP_ERROR")


class CorsTest(ServerTestCase):
    def test_local_pages_files_and_listed_sites(self):
        for origin in ("http://localhost:5500", "http://127.0.0.1:8000", "http://[::1]:80", "null", PAGES):
            with self.subTest(origin):
                status, headers, _ = self.request("GET", "/api/health", headers={"Origin": origin})
                self.assertEqual((status, headers["Access-Control-Allow-Origin"]), (200, origin))
                self.assertEqual(headers["Vary"], "Origin")

    def test_preflight(self):
        headers = {
            "Origin": PAGES, "Access-Control-Request-Method": "POST", "Access-Control-Request-Headers": "content-type",
            "Access-Control-Request-Private-Network": "true",
        }
        status, answer, body = self.request("OPTIONS", "/api/plan", headers=headers)
        self.assertEqual((status, body), (204, None))
        self.assertIn("POST", answer["Access-Control-Allow-Methods"])
        self.assertEqual(answer["Access-Control-Allow-Headers"], "Content-Type")
        self.assertEqual(answer["Access-Control-Allow-Private-Network"], "true")

    def test_errors_stay_readable_for_the_page(self):
        answer = self.request("POST", "/api/plan", {}, {"Origin": "null"})
        self.assertEqual((answer[0], answer[1]["Access-Control-Allow-Origin"]), (400, "null"))

    def test_foreign_sites_are_refused(self):
        for origin in ("https://evil.example", "http://localhost.evil.example", "http://[", "file://"):
            with self.subTest(origin):
                for method in ("GET", "OPTIONS"):
                    answer = self.request(method, "/api/config", headers={"Origin": origin})
                    self.assert_error(answer, 403, "FORBIDDEN_ORIGIN")
                    self.assertIsNone(answer[1]["Access-Control-Allow-Origin"])
        self.assert_error(self.request("GET", "/api/config", headers={"Host": "evil.example"}), 403, "FORBIDDEN_HOST")


class CommandLineTest(unittest.TestCase):
    def test_serves_the_chosen_map(self):
        command = [
            sys.executable, "-m", "planner.server", "--port", "0", "--map", str(CONFIGS / "maps" / "medium_fab.json"),
            "--robots", str(CONFIGS / "robot_classes" / "micron_placeholder.json"),
        ]
        with subprocess.Popen(
            command, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, encoding="utf-8"
        ) as process:
            try:
                line = process.stdout.readline()
                self.assertIn("http://127.0.0.1:", line)
                port = int(line.split("127.0.0.1:")[1].split("/")[0])
                connection = http.client.HTTPConnection("127.0.0.1", port, timeout=30)
                connection.request("GET", "/api/health")
                self.assertEqual(json.loads(connection.getresponse().read())["map"]["name"], "medium_fab")
                connection.close()

                taken = subprocess.run(
                    [sys.executable, "-m", "planner.server", "--port", str(port)],
                    cwd=ROOT, capture_output=True, encoding="utf-8", timeout=30,
                )
                self.assertEqual(taken.returncode, 2)
                self.assertIn("cannot listen", taken.stderr)
            finally:
                process.terminate()

    def test_bad_arguments(self):
        for extra, message in ((("--map", "missing.json"), "cannot read"), (("--port", "99999"), "port")):
            done = subprocess.run(
                [sys.executable, "-m", "planner.server", *extra],
                cwd=ROOT, capture_output=True, encoding="utf-8", timeout=30,
            )
            self.assertEqual(done.returncode, 2, done.stderr)
            self.assertIn(message, done.stderr)
            self.assertNotIn("Traceback", done.stderr)


if __name__ == "__main__":
    unittest.main()
