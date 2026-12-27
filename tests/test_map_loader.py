import copy
import json
import math
import tempfile
import unittest
from pathlib import Path

from helpers import CONFIGS, FAB, MAP_PATH, ROBOTS
from planner.map_loader import ConfigError, load_map, load_robots, load_scenarios, parse_map


class SampleConfigTest(unittest.TestCase):
    def test_sample_map_scale(self):
        self.assertTrue(16 <= len(FAB.nodes) <= 25)
        self.assertEqual(len(FAB.edges), 32)
        self.assertTrue(any(e.keep_out for e in FAB.edges))

    def test_robot_classes_are_marked_as_placeholders(self):
        self.assertEqual(list(ROBOTS), ["class_a", "class_b", "class_c", "yuki_1x1", "yuki_1x2"])
        for robot_id in ("class_a", "class_b", "class_c"):
            self.assertEqual(ROBOTS[robot_id].source, "placeholder_until_2027_02_18_briefing")

    def test_declared_turn_diameter_matches_formula(self):
        for robot in ROBOTS.values():
            w = robot.width_m + 2 * robot.clearance_m
            l = robot.length_m + 2 * robot.clearance_m
            self.assertAlmostEqual(robot.turn_diameter_m, math.sqrt(w * w + l * l), delta=1e-3)

    def test_scenarios_load(self):
        for name, count in (("rejected_shortest", 5), ("wait_vs_detour", 3)):
            self.assertEqual(len(load_scenarios(CONFIGS / "scenarios" / f"{name}.json")[2]), count)


class ValidationTest(unittest.TestCase):
    def setUp(self):
        self.data = json.loads(MAP_PATH.read_text(encoding="utf-8"))

    def assert_rejected(self, change, message):
        data = copy.deepcopy(self.data)
        change(data)
        with self.assertRaisesRegex(ConfigError, message):
            parse_map(data)

    def test_bad_maps(self):
        cases = {
            "missing field 'nodes'": lambda d: d.pop("nodes"),
            "duplicate id": lambda d: d["nodes"].append(d["nodes"][0]),
            "unknown endpoint": lambda d: d["edges"][0].update({"to": "XX"}),
            "duplicate edge": lambda d: d["edges"].append({**d["edges"][0], "from": "A1", "to": "S1"}),
            "missing field 'aisle_width_m'": lambda d: d["edges"][0].pop("aisle_width_m"),
            "shorter than the straight line": lambda d: d["edges"][0].update({"length_m": 5}),
            "out of range": lambda d: d["edges"][0].update({"speed_limit_mps": 0}),
            "finite number": lambda d: d["edges"][0].update({"aisle_width_m": "wide"}),
            "status must be": lambda d: d["edges"][0].update({"status": "maybe"}),
            "'keep_out' must be": lambda d: d["edges"][0].update({"keep_out": "no"}),
            "at least three": lambda d: d["keep_out_zones"][0].update({"polygon": [[0, 0], [1, 1]]}),
        }
        for message, change in cases.items():
            with self.subTest(message):
                self.assert_rejected(change, message)

    def test_unreadable_files(self):
        with self.assertRaisesRegex(ConfigError, "cannot read"):
            load_map("no_such_map.json")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "bad.json"
            path.write_text("{", encoding="utf-8")
            with self.assertRaisesRegex(ConfigError, "not valid JSON"):
                load_robots(path)
            path.write_text('{"schema_version": 99}', encoding="utf-8")
            with self.assertRaisesRegex(ConfigError, "schema_version"):
                load_robots(path)


if __name__ == "__main__":
    unittest.main()
