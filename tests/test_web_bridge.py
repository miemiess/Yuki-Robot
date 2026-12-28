"""simulation/index.html and planner/server.py must agree on map, robots, ids and answer fields."""

import math
import re
import unittest

from helpers import CONFIGS, ROOT
from planner.algorithms import ALGORITHMS
from planner.cli import to_json
from planner.map_loader import load_map, load_robots
from planner.server import PlanService, build_parser

PAGE = (ROOT / "simulation" / "index.html").read_text(encoding="utf-8")
FAB = load_map(CONFIGS / "maps" / "web_demo.json")
ROBOTS = load_robots(CONFIGS / "robot_classes" / "web_demo.json")


def js_dict(name):
    """A flat {key: "text"} object literal of the page."""
    return dict(re.findall(r'(\w+): "(\w+)"', re.search(rf"const {name} = \{{(.*?)\}};", PAGE)[1]))


class SameDataTest(unittest.TestCase):
    def test_server_defaults_are_the_page_data(self):
        args = build_parser().parse_args([])
        self.assertEqual((load_map(args.map), load_robots(args.robots)), (FAB, ROBOTS))

    def test_map(self):
        scale = float(re.search(r"const mapScale = ([\d.]+);", PAGE)[1])
        nodes = re.findall(r"^  (\w+): \{ x: (\d+),\s*y: (\d+),", PAGE, re.M)
        self.assertEqual([n for n, _, _ in nodes], list(FAB.nodes))
        for name, x, y in nodes:
            self.assertAlmostEqual(FAB.nodes[name].x, int(x) * scale)
            self.assertAlmostEqual(FAB.nodes[name].y, int(y) * scale)

        corridors = re.findall(
            r'\{ id: "([\w-]+)", a: "(\w+)", b: "(\w+)", width: ([\d.]+), limit: ([\d.]+),(.*?)\}', PAGE
        )
        self.assertEqual(len(corridors), len(FAB.edges))
        for (name, a, b, width, limit, rest), edge in zip(corridors, FAB.edges):
            with self.subTest(name):
                self.assertEqual((name, a, b), (edge.id, edge.u, edge.v))
                self.assertEqual((float(width), float(limit)), (edge.aisle_width_m, edge.speed_limit_mps))
                self.assertEqual("keepOut: true" in rest, edge.keep_out)
                u, v = FAB.nodes[a], FAB.nodes[b]
                self.assertAlmostEqual(edge.length_m, math.dist((u.x, u.y), (v.x, v.y)))

    def test_robots(self):
        ids = js_dict("PYTHON_ROBOT_IDS")
        vehicles = re.findall(
            r'^    id: "(\w+)",.*?pythonSupported: (\w+),'
            r'.*?width: ([\d.]+),\s+length: ([\d.]+),\s+clearance: ([\d.]+),\s+speed: ([\d.]+)',
            PAGE, re.M | re.S,
        )
        # The 2x2 showcase runs only in the page's built-in engine and is never sent to the server.
        self.assertEqual([v[0] for v in vehicles if v[1] == "false"], ["yuki_quad"])
        vehicles = [(v[0], *v[2:]) for v in vehicles if v[1] == "true"]
        self.assertEqual([ids.get(v[0], v[0]) for v in vehicles], list(ROBOTS))
        for (_, *numbers), robot in zip(vehicles, ROBOTS.values()):
            self.assertEqual(
                [float(n) for n in numbers],
                [robot.width_m, robot.length_m, robot.clearance_m, robot.max_speed_mps],
            )
            self.assertEqual(robot.swept_diameter_m, math.hypot(robot.required_width_m, robot.required_length_m))

    def test_algorithms(self):
        self.assertEqual(list(js_dict("PYTHON_ALGO_IDS").values()), list(ALGORITHMS))


class AnswerFieldsTest(unittest.TestCase):
    """The fields the page reads, for a request in the page's own format."""

    @classmethod
    def setUpClass(cls):
        cls.service = PlanService(FAB, ROBOTS)

    def ask(self, **change):
        body = {"robot": "class_b", "start": "W0", "goal": "E0", "algo": "dstar_lite", "blocked_edges": [],
                "clearing_time_s": 8, **change}
        plan = to_json(self.service.plan(body))
        rows = to_json(self.service.compare(body))["results"]
        self.assertEqual([r["algo"] for r in rows], list(ALGORITHMS))
        for row in (plan, *rows):
            self.assertTrue({"feasible", "path", "distance_m", "travel_time_s", "eta_s", "expanded"} <= row.keys())
            self.assertIsInstance(row["solve_ms"], float)
        self.assertIsInstance(plan["geometric_shortest"]["violations"], list)
        return plan

    def test_plain_query(self):
        plan = self.ask()
        self.assertEqual((plan["decision"], plan["replan_ms"], plan["path"]), (None, None, ["W0", "N1", "E0"]))

    def test_rejected_shortest_path(self):
        violation = self.ask(start="S1", goal="G1")["geometric_shortest"]["violations"][0]
        self.assertEqual((violation["code"], violation["location"]), ("INSUFFICIENT_AISLE_WIDTH", "W1-M1"))
        self.assertEqual((round(violation["required_m"], 9), violation["available_m"]), (1.59, 1.35))
        self.assertTrue(violation["message"] and violation["message_zh"])

    def test_decisions(self):
        cut = ["W0-N1", "W2-B1"]
        cases = (
            (["W0-N1"], 8, "WAIT"), (["W0-N1"], None, "DETOUR"), (cut, None, "SAFE_HOLD"), (["S1-W1"], 8, "CONTINUE"),
        )
        for blocked, clearing, action in cases:
            with self.subTest(action):
                plan = self.ask(blocked_edges=blocked, clearing_time_s=clearing)
                decision = plan["decision"]
                self.assertEqual(decision["action"], action)
                self.assertEqual(decision["original"]["path"], ["W0", "N1", "E0"])
                self.assertEqual(decision["route"] is None, action == "SAFE_HOLD")
                # The page shows a replanning time exactly when there was a detour search.
                self.assertEqual(plan["replan_ms"], decision["detour"] and decision["detour"]["solve_ms"])
                self.assertEqual(plan["replan_ms"] is None, action == "CONTINUE")
                self.assertEqual(decision["critical_clearing_time_s"] is None, action in ("CONTINUE", "SAFE_HOLD"))
                self.assertTrue(decision["explanation"] and decision["explanation_zh"])
                if action == "WAIT":
                    self.assertEqual((decision["t_clear_s"], decision["hold_node"]), (8, "W0"))
                    self.assertAlmostEqual(plan["eta_s"], decision["t_direct_remaining_s"] + 8)


if __name__ == "__main__":
    unittest.main()
