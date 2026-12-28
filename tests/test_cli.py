import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from helpers import MAP_PATH, ROBOTS, ROOT


def run(*args, module="planner.cli"):
    return subprocess.run(
        [sys.executable, "-m", module, *args], cwd=ROOT, capture_output=True, encoding="utf-8", timeout=120
    )


class CliTest(unittest.TestCase):
    def test_every_robot_and_algorithm(self):
        for robot in ROBOTS:
            for algorithm in ("astar", "dijkstra", "dstar_lite", "corridor_alt"):
                done = run(
                    "--map", str(MAP_PATH), "--robot", robot, "--start", "S1", "--goal", "G4", "--algo", algorithm
                )
                self.assertEqual(done.returncode, 0, done.stderr)
                self.assertIn("Travel time", done.stdout)

    def test_algorithm_is_an_alias_of_algo(self):
        query = ("--robot", "class_b", "--start", "A2", "--goal", "G1", "--arrived-from", "A1", "--json",
                 "--block-edge", "A2-A3", "--clearing-time", "45")
        for name in ("astar", "corridor_alt"):
            short, long = (run(*query, flag, name) for flag in ("--algo", "--algorithm"))
            self.assertEqual((short.returncode, long.returncode), (0, 0), long.stderr)
            for done in (short, long):
                data = json.loads(done.stdout, parse_constant=self.fail)
                self.assertEqual(data["plan"]["algorithm"], name)
                self.assertEqual((data["decision"]["action"], data["decision"]["eta_s"]), ("DETOUR", 40))

    def test_json_plan(self):
        done = run("--robot", "class_c", "--start", "S1", "--goal", "G3", "--json")
        data = json.loads(done.stdout, parse_constant=self.fail)
        self.assertTrue(data["plan"]["feasible"])
        self.assertTrue(data["geometric_shortest"]["rejected"])
        self.assertEqual(data["geometric_shortest"]["violations"][0]["code"], "SWEPT_TURN_VIOLATION")
        self.assertIsNone(data["decision"])

    def test_wait_detour_and_hold(self):
        base = ("--robot", "class_b", "--start", "A2", "--goal", "G1", "--json", "--block-edge", "A2-A3")
        cut = ("--block-edge", "P1-P2", "--block-edge", "M2-M3", "--block-edge", "N2-N3")
        for extra, action, code in (
            (("--clearing-time", "8"), "WAIT", 0),
            (("--clearing-time", "45"), "DETOUR", 0),
            ((), "DETOUR", 0),
            (cut, "SAFE_HOLD", 1),
        ):
            with self.subTest(action):
                done = run(*base, *extra)
                data = json.loads(done.stdout, parse_constant=self.fail)
                self.assertEqual((data["decision"]["action"], done.returncode), (action, code))

    def test_chinese_output(self):
        done = run("--robot", "class_c", "--start", "S3", "--goal", "G2", "--lang", "zh")
        self.assertIn("几何最短路", done.stdout)
        self.assertIn("INSUFFICIENT_AISLE_WIDTH", done.stdout)

    def test_invalid_input(self):
        ok = {"--robot": "class_b", "--start": "S1", "--goal": "G1"}
        cases = (
            ({"--robot": "class_z"}, "unknown robot"),
            ({"--start": "Q9"}, "unknown node"),
            ({"--map": "missing.json"}, "cannot read"),
            ({"--block-edge": "A2A3"}, "not of the form"),
            ({"--block-edge": "S1-G1"}, "no edge between"),
            ({"--clearing-time": "5"}, "needs --block-edge"),
            ({"--block-edge": "A2-A3", "--clearing-time": "nan"}, "zero or more"),
        )
        for change, message in cases:
            with self.subTest(message):
                done = run(*(part for pair in {**ok, **change}.items() for part in pair))
                self.assertEqual(done.returncode, 2)
                self.assertIn(message, done.stderr)
                self.assertNotIn("Traceback", done.stderr)


class BenchmarkTest(unittest.TestCase):
    def test_small_run_writes_all_three_files(self):
        with tempfile.TemporaryDirectory() as folder:
            target = Path(folder) / "out" / "latest.csv"
            done = run("--runs", "3", "--export", str(target), module="benchmarks.run_all")
            self.assertEqual(done.returncode, 0, done.stderr)
            report = json.loads(target.with_suffix(".json").read_text(encoding="utf-8"), parse_constant=self.fail)
            self.assertEqual({r["algorithm"] for r in report["rows"]}, {"dijkstra", "astar", "dstar_lite"})
            for row in report["rows"]:
                self.assertLessEqual(row["initial_p50_ms"], row["initial_p100_ms"])
            self.assertEqual(len(target.read_text(encoding="utf-8").splitlines()), len(report["rows"]) + 1)
            self.assertIn("Random queries", target.with_suffix(".md").read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
