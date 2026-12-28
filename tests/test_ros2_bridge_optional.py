import importlib.util
import json
import math
import os
import random
import subprocess
import sys
import tempfile
import time
import unittest
from contextlib import ExitStack
from pathlib import Path
from unittest.mock import patch

from planner.algorithms import make_planner
from simulation.ros2_bridge.bridge_core import PREVIEW_LEASE_S, PREVIEW_MAX_MPS, BridgeCore
from simulation.ros2_bridge.yuki_planner_node import _require_local_domain

ROOT = Path(__file__).resolve().parents[1]
MAP = ROOT / "configs" / "maps" / "sample_fab.json"
ROBOTS = ROOT / "configs" / "robot_classes" / "micron_placeholder.json"
STAMP = (42, 500)
DIRECT = ["A2", "A3", "A4", "G1"]
BYPASS = ["A2", "P1", "P2", "A3", "A4", "G1"]
TWIST_ZERO = {component: dict.fromkeys("xyz", 0.0) for component in ("linear", "angular")}


def goal_pose(x=40.0, y=0.0, *, frame="map", z=0.0):
    return {
        "header": {"frame_id": frame, "stamp": {"sec": STAMP[0], "nanosec": STAMP[1]}},
        "pose": {
            "position": {"x": x, "y": y, "z": z},
            "orientation": {"x": 0.0, "y": 0.0, "z": math.sqrt(0.5), "w": math.sqrt(0.5)},
        },
    }


def snapshot(*entries):
    return json.dumps({"edges": [{"edge": [u, v], "clearing_time_s": estimate} for u, v, estimate in entries]})


def bridge(robot="class_b", **settings):
    return BridgeCore.from_files(MAP, ROBOTS, robot, "A2", "A1", **settings)


class BridgeCoreTest(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        self.core = bridge(simulation_preview=True, monotonic=lambda: self.now)

    def check_output(self, output, action, route=(), speed=0.0):
        status = json.loads(output.decision_status["data"])
        self.assertEqual((status["action"], status["route"]), (action, list(route)))
        self.assertEqual(len(output.path["poses"]), len(route))
        expected = {component: values.copy() for component, values in TWIST_ZERO.items()}
        expected["linear"]["x"] = speed
        self.assertEqual(output.twist, expected)
        return status

    def test_real_map_and_message_contract(self):
        output = self.core.set_goal(goal_pose(x=40.1), STAMP)
        status = self.check_output(output, "CONTINUE", DIRECT, PREVIEW_MAX_MPS)
        graph = self.core.graph
        result = make_planner("auto", graph, "A2", "G1", "A1").plan()
        self.assertEqual((status["route"], status["algorithm"], status["eta_s"]),
                         (list(result.path), result.algorithm, result.travel_time_s))
        self.assertEqual(graph.validator.check_path(status["route"], "A1"), [])
        header = {"frame_id": "map", "stamp": {"sec": 42, "nanosec": 500}}
        self.assertEqual(output.path["header"], header)
        self.assertEqual(status["header"], header)
        for pose, node_id in zip(output.path["poses"], DIRECT):
            node = graph.map.nodes[node_id]
            self.assertEqual(pose["header"], header)
            self.assertEqual(pose["pose"]["position"], {"x": node.x, "y": node.y, "z": 0.0})
            self.assertAlmostEqual(math.hypot(*pose["pose"]["orientation"].values()), 1.0)
        self.assertEqual(output.path["poses"][0]["pose"]["orientation"]["z"], 0.0)
        self.assertAlmostEqual(output.path["poses"][-1]["pose"]["orientation"]["z"], math.sqrt(0.5))
        json.dumps(output.path, allow_nan=False)
        self.check_output(bridge().set_goal(goal_pose(), STAMP), "CONTINUE", DIRECT)

    def test_wait_detour_and_explicit_release(self):
        self.check_output(self.core.set_goal(goal_pose(), STAMP), "CONTINUE", DIRECT, PREVIEW_MAX_MPS)
        before = self.core.graph.time.copy()
        waiting = self.core.set_blocked_edges(snapshot(("A2", "A3", 8), ("A3", "A2", 8.0)), STAMP)
        status = self.check_output(waiting, "WAIT")
        self.assertEqual((status["hold_node"], status["wait_s"], status["eta_s"]), ("A2", 8.0, 28.0))
        self.assertEqual(status["original_route"], DIRECT)

        detour = self.core.set_blocked_edges(snapshot(("A3", "A2", 45)), STAMP)
        self.check_output(detour, "DETOUR", BYPASS, PREVIEW_MAX_MPS)
        graph = self.core.graph
        blocked = {graph.map.edge_index("A2", "A3")}
        self.assertEqual(graph.validator.check_path(BYPASS, "A1", blocked), [])
        self.check_output(self.core.set_blocked_edges(snapshot(), STAMP), "CONTINUE", DIRECT, PREVIEW_MAX_MPS)
        self.check_output(self.core.set_blocked_edges(snapshot(), STAMP), "CONTINUE", DIRECT, PREVIEW_MAX_MPS)
        self.assertEqual(graph.time, before)

    def test_estimate_expiry_does_not_reopen_edge_or_extend_preview(self):
        self.core.set_goal(goal_pose(), STAMP)
        self.check_output(self.core.set_blocked_edges(snapshot(("A2", "A3", 1)), STAMP), "WAIT")
        self.now += 0.5
        replay = self.core.set_blocked_edges(snapshot(("A3", "A2", 1)), STAMP)
        self.assertEqual(self.check_output(replay, "WAIT")["wait_s"], 0.5)
        self.assertIsNone(self.core.tick(STAMP))
        self.now += 0.5
        self.check_output(self.core.tick(STAMP), "DETOUR", BYPASS, PREVIEW_MAX_MPS)
        self.assertIsNone(self.core.tick(STAMP))
        self.now += PREVIEW_LEASE_S
        self.assertEqual(self.core.twist(), TWIST_ZERO)
        self.check_output(self.core.set_blocked_edges(snapshot(), STAMP), "CONTINUE", DIRECT)

    def test_safe_hold_arrived_and_no_route(self):
        self.core.set_goal(goal_pose(), STAMP)
        cut = snapshot(("A2", "A3", None), ("P1", "P2", None), ("M2", "M3", None), ("N2", "N3", None))
        held = self.check_output(self.core.set_blocked_edges(cut, STAMP), "SAFE_HOLD")
        self.assertEqual(held["hold_node"], "A2")
        self.assertIsNone(held["eta_s"])
        self.check_output(self.core.set_goal(goal_pose(x=16.0), STAMP), "ARRIVED", ["A2"])
        self.check_output(bridge("class_c").set_goal(goal_pose(x=16.0, y=-4.0), STAMP), "NO_ROUTE")

    def test_input_validation_and_recovery(self):
        wrong_time = goal_pose()
        wrong_time["header"]["stamp"]["nanosec"] = 10**9
        wrong_orientation = goal_pose()
        wrong_orientation["pose"]["orientation"] = dict.fromkeys("xyzw", 0.0)
        for message in (None, goal_pose(frame="odom"), goal_pose(x=20.0), goal_pose(x=math.nan),
                        goal_pose(x=10**400), goal_pose(z=1), wrong_time, wrong_orientation):
            with self.subTest(message=message):
                self.core.set_goal(goal_pose(), STAMP)
                self.check_output(self.core.set_goal(message, STAMP), "INVALID_INPUT")
                self.check_output(self.core.set_blocked_edges(snapshot(), STAMP), "INVALID_INPUT")

        short = snapshot(("A2", "A3", 8))
        for data in ("{", "[]", '{"edges":[],"edges":[]}', '{"edges":[{"edge":["A2","A3"]}]}',
                     snapshot(("A2", "G4", 2)), snapshot(("A2", "A3", -1)), snapshot(("A2", "A3", True)),
                     snapshot(("A2", "A3", math.inf)), snapshot(("A2", "A3", math.nan)),
                     snapshot(("A2", "A3", 8), ("A3", "A2", None))):
            with self.subTest(data=data):
                self.core.set_goal(goal_pose(), STAMP)
                self.core.set_blocked_edges(short, STAMP)
                self.check_output(self.core.set_blocked_edges(data, STAMP), "INVALID_INPUT")
                self.check_output(self.core.set_goal(goal_pose(), STAMP), "INVALID_INPUT")
                self.check_output(self.core.set_blocked_edges(short, STAMP), "WAIT")
                self.check_output(self.core.set_blocked_edges(snapshot(), STAMP), "CONTINUE", DIRECT)

        result = bridge(goal_snap_m=4.1).set_goal(goal_pose(x=20.0), STAMP)
        self.assertIn("equidistant", self.check_output(result, "INVALID_INPUT")["detail"])

    def test_import_is_lazy_even_when_ros_is_available(self):
        source = """
import sys
class RejectROS:
    def find_spec(self, name, path=None, target=None):
        if name.split('.')[0] in ('rclpy', 'geometry_msgs', 'nav_msgs', 'std_msgs',
                                  'rcl_interfaces', 'rosidl_runtime_py'):
            raise AssertionError(name)
sys.meta_path.insert(0, RejectROS())
from simulation.ros2_bridge import bridge_core, yuki_planner_node
"""
        subprocess.run([sys.executable, "-c", source], cwd=ROOT, check=True, timeout=15)

    def test_node_rejects_unisolated_ros_environment(self):
        environment = {"ROS_DOMAIN_ID": "87", "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
        with patch.dict(os.environ, environment, clear=True):
            _require_local_domain()
        for key, value in (("ROS_DOMAIN_ID", "0"), ("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET"),
                           ("ROS_STATIC_PEERS", "peer"), ("ROS_DISCOVERY_SERVER", "peer"),
                           ("RMW_IMPLEMENTATION", "rmw_zenoh_cpp")):
            with self.subTest(key=key), patch.dict(os.environ, {**environment, key: value}, clear=True):
                with self.assertRaises(ValueError):
                    _require_local_domain()


class BridgeRosTopicsTest(unittest.TestCase):
    def test_loopback_topics(self):
        if importlib.util.find_spec("rclpy") is None:
            self.skipTest("rclpy is absent in this interpreter")

        # The independent client uses the same loopback-only transport as the bridge.
        profile_path = ROOT / "simulation" / "ros2_bridge" / "loopback.xml"
        domain = str(random.SystemRandom().randint(40, 100))
        with tempfile.TemporaryDirectory(prefix="yuki-ros-test-") as directory:
            environment = {
                "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
                "ROS_DOMAIN_ID": domain,
                "ROS_STATIC_PEERS": "",
                "ROS_DISCOVERY_SERVER": "",
                "ROS_LOCALHOST_ONLY": "",
                "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
                "ROS_LOG_DIR": directory,
                "FASTDDS_DEFAULT_PROFILES_FILE": str(profile_path),
                "FASTRTPS_DEFAULT_PROFILES_FILE": str(profile_path),
                "PYTHONPATH": os.pathsep.join(filter(None, (str(ROOT), os.environ.get("PYTHONPATH")))),
            }
            with patch.dict(os.environ, environment), tempfile.TemporaryFile(mode="w+b") as log:
                entry = os.environ.get("YUKI_BRIDGE_TEST_ENTRY")
                command = [entry] if entry else [sys.executable, "-m", "simulation.ros2_bridge.yuki_planner_node"]
                command += ["--ros-args", "-p", "arrived_from:=A1", "-p", "simulation_preview:=true"]
                process = subprocess.Popen(command, cwd=directory, stdout=log, stderr=subprocess.STDOUT)
                try:
                    print(f"ROS loopback domain={domain}, bridge_pid={process.pid}, client_pid={os.getpid()}", flush=True)
                    with ExitStack() as cleanup:
                        self.exercise_topics(process, cleanup)
                except Exception as exc:
                    log.seek(0)
                    exc.add_note(log.read().decode(errors="replace"))
                    raise
                finally:
                    if process.poll() is None:
                        process.terminate()
                    try:
                        process.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=5)
                self.assertEqual(process.returncode, 0)
                log.seek(0)
                self.assertNotIn("XMLPARSER Error", log.read().decode(errors="replace"))
                print(f"ROS bridge process exited with status {process.returncode}", flush=True)

    def exercise_topics(self, process, cleanup):
        import rclpy
        from geometry_msgs.msg import PoseStamped, Twist
        from nav_msgs.msg import Path as PathMessage
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rosidl_runtime_py.set_message import set_message_fields
        from std_msgs.msg import String

        retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        rclpy.init(args=[])
        cleanup.callback(rclpy.try_shutdown)
        client = rclpy.create_node("yuki_bridge_topic_probe")
        cleanup.callback(client.destroy_node)
        goal = client.create_publisher(PoseStamped, "/yuki/goal_pose", 1)
        blocks = client.create_publisher(String, "/yuki/blocked_edges", 1)
        received = {}
        client.create_subscription(PathMessage, "/yuki/plan", lambda msg: received.update(path=msg), retained)
        client.create_subscription(Twist, "/yuki/cmd_vel", lambda msg: received.update(twist=msg), 1)
        client.create_subscription(String, "/yuki/decision_status",
                                   lambda msg: received.update(status=json.loads(msg.data)), retained)

        def spin_until(condition):
            deadline = time.monotonic() + 8
            while process.poll() is None and time.monotonic() < deadline:
                rclpy.spin_once(client, timeout_sec=0.05)
                if condition():
                    return
            self.fail(f"ROS response timed out, child={process.poll()}, received={received.get('status')}")

        def observe(action, route, xy, speed):
            def current():
                if not {"status", "path", "twist"} <= received.keys():
                    return False
                status, path, twist = received["status"], received["path"], received["twist"]
                stamp = {"sec": path.header.stamp.sec, "nanosec": path.header.stamp.nanosec}
                return (status["action"] == action and status["route"] == route
                        and status["header"]["stamp"] == stamp and twist.linear.x == speed)

            spin_until(current)
            path, twist = received["path"], received["twist"]
            self.assertEqual(path.header.frame_id, "map")
            self.assertGreater(path.header.stamp.sec, 0)
            self.assertEqual([(p.pose.position.x, p.pose.position.y) for p in path.poses], xy)
            self.assertEqual((twist.linear.y, twist.linear.z, twist.angular.x, twist.angular.y, twist.angular.z),
                             (0.0,) * 5)
            for pose in path.poses:
                self.assertEqual(pose.header, path.header)
                self.assertEqual(pose.pose.position.z, 0.0)
                self.assertAlmostEqual(math.hypot(pose.pose.orientation.z, pose.pose.orientation.w), 1.0)
            print(f"ROS {action}: route={route}, poses={len(path.poses)}, linear.x={twist.linear.x}", flush=True)

        spin_until(lambda: goal.get_subscription_count() and blocks.get_subscription_count())
        observe("IDLE", [], [], 0.0)
        message = PoseStamped()
        set_message_fields(message, goal_pose())
        goal.publish(message)
        direct_xy = [(16.0, 0.0), (24.0, 0.0), (32.0, 0.0), (40.0, 0.0)]
        observe("CONTINUE", DIRECT, direct_xy, PREVIEW_MAX_MPS)
        blocks.publish(String(data=snapshot(("A2", "A3", 8))))
        observe("WAIT", [], [], 0.0)
        self.assertEqual(received["status"]["hold_node"], "A2")
        self.assertGreater(received["status"]["wait_s"], 0.0)
        blocks.publish(String(data=snapshot(("A3", "A2", 45))))
        bypass_xy = [direct_xy[0], (16.0, -4.0), (24.0, -4.0), *direct_xy[1:]]
        observe("DETOUR", BYPASS, bypass_xy, PREVIEW_MAX_MPS)
        blocks.publish(String(data=snapshot()))
        observe("CONTINUE", DIRECT, direct_xy, PREVIEW_MAX_MPS)
        observe("CONTINUE", DIRECT, direct_xy, 0.0)
        blocks.publish(String(data="invalid JSON"))
        observe("INVALID_INPUT", [], [], 0.0)
