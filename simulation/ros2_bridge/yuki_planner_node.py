"""ROS 2 transport for the optional Yuki simulator bridge."""

from __future__ import annotations

import os
from pathlib import Path

from .bridge_core import BridgeCore, BridgeOutput, Stamp

CMD_TOPIC = "/yuki/cmd_vel"
LOCAL_RMW = "rmw_fastrtps_cpp"


def _require_local_domain() -> None:
    domain = os.environ.get("ROS_DOMAIN_ID", "")
    if not domain.isascii() or not domain.isdecimal() or not 1 <= int(domain) <= 101:
        raise ValueError("set ROS_DOMAIN_ID to a dedicated local test domain in 1..101")
    if (os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
            or any(os.environ.get(key) for key in ("ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER"))):
        raise ValueError("use ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST without static peers or discovery servers")
    if os.environ.get("RMW_IMPLEMENTATION") not in (None, "", LOCAL_RMW):
        raise ValueError(f"the loopback profile requires {LOCAL_RMW}")


def _create_node():
    """Construct a node inside an initialized rclpy context."""
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Path as PathMessage
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rosidl_runtime_py.convert import message_to_ordereddict
    from rosidl_runtime_py.set_message import set_message_fields
    from std_msgs.msg import String

    class YukiPlannerNode(Node):
        def __init__(self):
            super().__init__("yuki_planner_node")
            try:
                self.configure()
            except Exception:
                self.destroy_node()
                raise

        def configure(self) -> None:
            import planner

            if self.resolve_topic_name(CMD_TOPIC) != CMD_TOPIC:
                raise ValueError(f"{CMD_TOPIC} is reserved for simulation and cannot be remapped")
            configs = Path(planner.__file__).resolve().parent.parent / "configs"
            settings = {}
            defaults = {
                "map_file": str(configs / "maps" / "sample_fab.json"),
                "robots_file": str(configs / "robot_classes" / "micron_placeholder.json"),
                "robot_id": "class_b",
                "start_node": "A2",
                "arrived_from": "",
                "goal_snap_m": 0.25,
                "simulation_preview": False,
            }
            for name, default in defaults.items():
                parameter = self.declare_parameter(name, default, ParameterDescriptor(read_only=True))
                settings[name] = parameter.value
            settings["arrived_from"] = settings["arrived_from"] or None
            for name in ("map_file", "robots_file"):
                if not Path(settings[name]).is_absolute():
                    raise ValueError(f"{name} must be an absolute runtime path")
            self.bridge = BridgeCore.from_files(**settings)

            live = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
            retained = QoSProfile(
                depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
            )
            self.path_pub = self.create_publisher(PathMessage, "/yuki/plan", retained)
            self.twist_pub = self.create_publisher(Twist, CMD_TOPIC, live)
            self.status_pub = self.create_publisher(String, "/yuki/decision_status", retained)
            self.create_subscription(PoseStamped, "/yuki/goal_pose", self.on_goal, live)
            self.create_subscription(String, "/yuki/blocked_edges", self.on_blockages, live)
            self.publish(self.bridge.refresh(self.stamp()))
            self.create_timer(0.1, self.on_tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

        def stamp(self) -> Stamp:
            stamp = self.get_clock().now().to_msg()
            return stamp.sec, stamp.nanosec

        def publish(self, output: BridgeOutput) -> None:
            for publisher, message, values in (
                (self.twist_pub, Twist(), output.twist),
                (self.path_pub, PathMessage(), output.path),
                (self.status_pub, String(), output.decision_status),
            ):
                set_message_fields(message, values)
                publisher.publish(message)

        def on_goal(self, message: PoseStamped) -> None:
            self.publish(self.bridge.set_goal(message_to_ordereddict(message), self.stamp()))

        def on_blockages(self, message: String) -> None:
            self.publish(self.bridge.set_blocked_edges(message.data, self.stamp()))

        def on_tick(self) -> None:
            output = self.bridge.tick(self.stamp())
            if output is not None:
                self.publish(output)
            else:
                message = Twist()
                set_message_fields(message, self.bridge.twist())
                self.twist_pub.publish(message)

    return YukiPlannerNode()


def main(args: list[str] | None = None) -> int:
    """Initialize ROS only when the executable is invoked."""
    _require_local_domain()
    profile = Path(__file__).with_name("loopback.xml").resolve(strict=True)
    os.environ["RMW_IMPLEMENTATION"] = LOCAL_RMW
    os.environ["FASTDDS_DEFAULT_PROFILES_FILE"] = str(profile)
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(profile)
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.utilities import get_rmw_implementation_identifier

    if get_rmw_implementation_identifier() != LOCAL_RMW:
        raise ValueError(f"the loopback profile requires {LOCAL_RMW}")
    rclpy.init(args=args)
    node = None
    try:
        node = _create_node()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
