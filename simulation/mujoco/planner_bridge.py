"""Optional MuJoCo closed loop for the synthetic sample fab's south aisle."""

from __future__ import annotations

import argparse
import hashlib
import math
import random
import xml.etree.ElementTree as ET
from dataclasses import asdict, dataclass
from pathlib import Path
from statistics import fmean

from planner.algorithms import make_planner
from planner.decision import DETOUR, WAIT, decide
from planner.graph import PlanningGraph
from planner.map_loader import load_map
from planner.models import Blockage, Robot

from .policy import INITIAL_WEIGHTS, SIGMA, Transition, features, mean_action, ppo_update
from .run_physics_eval import (MODEL as CHASSIS_MODEL, ROOT, TRACK, WHEEL_RADIUS,
                               TORQUE_NM, TrayController, _clip, _roll_yaw, _wrap,
                               _write_json, mujoco_available)
from .trajectory import DT, PHYSICS_HZ, Pose, State, export_trajectory

MODEL = Path(__file__).with_name("fab_planner_loop.xml")
MAP = ROOT / "configs" / "maps" / "sample_fab.json"
START, HOLD, GOAL = "A1", "A2", "A4"
BLOCKED = ("A2", "A3")
ORIGIN = (8.0, 0.0)
ROBOT = Robot("stage15", "Nominal MuJoCo AMR", 0.482, 0.58, 0.10, 1.25)
SEEDS = (41, 73, 101)
MODES = ("PID", "HOSMC", "PPO")
CONTROL_STEPS = 5
CONTROL_DT = CONTROL_STEPS * DT
ARRIVAL_RADIUS = 0.065
GATE_PARKED_Y = 1.18
# The gate occupies the central driving envelope when its inner face is within 0.40 m.
GATE_ENVELOPE_Y = 0.40
PUSH_INTERVALS = ((3.55, 3.80, 31.0), (4.25, 4.45, -25.0))


def make_graph():
    return PlanningGraph(load_map(MAP), ROBOT)


def world_xy(graph, node):
    point = graph.map.require_node(node)
    return point.x - ORIGIN[0], point.y - ORIGIN[1]


def evaluate_closure(graph, arrived_from, clearing_s):
    return decide(graph, HOLD, GOAL, [Blockage(*BLOCKED, clearing_s)], arrived_from, "auto")


def _plan_record(plan):
    return {"nodes": plan.path, "backend": plan.algorithm, "distance_m": plan.distance_m,
            "drive_eta_s": plan.travel_time_s, "solve_ms": plan.solve_ms}


def _boxes(world, prefix):
    result = {}
    for geom in world.findall("geom"):
        name = geom.get("name", "")
        if name.startswith(prefix):
            result[name] = {"center_m": tuple(map(float, geom.get("pos").split())),
                            "half_size_m": tuple(map(float, geom.get("size").split()))}
    return result


def scene_metadata(graph):
    root = ET.parse(MODEL).getroot()
    world = root.find("worldbody")
    obstacle = world.find("body/geom")
    return {
        "map": {"name": graph.map.name, "source": "synthetic sample_fab",
                "units": {"length": "m", "speed": "m/s"},
                "transform": {"map_origin_m": ORIGIN, "world_origin_m": (0, 0), "scale": 1,
                              "axis_mapping": {"x": "+X", "y": "+Y", "up": "+Z"}},
                "nodes_map_m": {key: (node.x, node.y) for key, node in graph.map.nodes.items()},
                "nodes_world_m": {key: world_xy(graph, key) for key in graph.map.nodes}},
        "wet_zone": {**_boxes(world, "wet_")["wet_epoxy"], "mu": 0.25},
        "dry_mu": 0.65,
        "walls": _boxes(world, "wall_"),
        "obstacle_half_size_m": tuple(map(float, obstacle.get("size").split())),
    }


@dataclass(frozen=True)
class Domain:
    wet_mu: float = 0.25
    dry_mu: float = 0.65
    mass_scale: float = 1.0
    height_scale: float = 1.0
    motor_tau_s: float = 0.012


def training_domain(seed):
    rng = random.Random(seed + 100_000)
    wet, dry = sorted(rng.uniform(0.20, 0.80) for _ in range(2))
    return Domain(wet, dry, rng.uniform(0.85, 1.15), rng.uniform(0.80, 1.20),
                  rng.uniform(0.008, 0.020))


class Plant:
    def __init__(self, domain):
        import mujoco

        scene = ET.parse(MODEL).getroot()
        source = ET.parse(CHASSIS_MODEL).getroot()
        scene.extend(source.find(tag) for tag in ("asset", "default", "sensor"))
        # MuJoCo assigns contact friction from the higher-priority geom.
        scene.find("default/default[@class='support']/geom").set("priority", "3")
        chassis = source.find("worldbody/body[@name='chassis']")
        scene.find("worldbody").append(chassis)
        scene.find("actuator").extend(source.find("actuator"))
        tray = chassis.find("body[@name='tray']/inertial")
        tray.set("mass", str(float(tray.get("mass")) * domain.mass_scale))
        tray.set("diaginertia", " ".join(str(float(v) * domain.mass_scale)
                                       for v in tray.get("diaginertia").split()))
        x, y, z = map(float, tray.get("pos").split())
        tray.set("pos", f"{x} {y} {z * domain.height_scale}")
        for geom in scene.findall("worldbody/geom"):
            name = geom.get("name")
            if name.startswith(("dry_", "wet_")):
                mu = domain.wet_mu if name.startswith("wet_") else domain.dry_mu
                geom.set("friction", f"{mu} 0.005 0.0001")
        self.mj = mujoco
        self.model = model = mujoco.MjModel.from_xml_string(ET.tostring(scene, encoding="unicode"))
        self.data = data = mujoco.MjData(model)
        if model.opt.timestep != DT:
            raise ValueError("closed-loop clock and scene timestep differ")
        self.base = model.body("chassis").id
        self.tray = model.body("tray").id
        self.gate = model.body("aisle_obstacle").id
        self.obstacle = model.geom("obstacle_shell").id
        self.geom_names = [model.geom(i).name for i in range(model.ngeom)]
        self.floor = {i for i, name in enumerate(self.geom_names) if name.startswith(("dry_", "wet_"))}
        self.walls = {i for i, name in enumerate(self.geom_names) if name.startswith("wall_")}
        self.robot_geoms = {i for i in range(model.ngeom)
                            if model.geom_contype[i] and model.body_rootid[model.geom_bodyid[i]] == self.base}
        self.tires = {model.geom(f"{side}_tire").id: side for side in ("left", "right")}
        self.wheel_joints = [model.joint(f"{side}_axle") for side in ("left", "right")]
        self.wheel_bodies = [model.body(f"{side}_wheel").id for side in ("left", "right")]
        self.tray_joint = model.joint("tray_roll")
        self.drive = [model.actuator(name).id for name in ("left_drive", "right_drive", "tray_drive")]
        self.gate_drive = model.actuator("obstacle_drive").id
        self.torques = [0.0] * 3
        self.lag = -math.expm1(-DT / domain.motor_tau_s)
        self.scratch = data.qvel[:6].copy()

    def begin(self):
        self.mj.mj_step1(self.model, self.data)

    def advance(self, desired, gate_in_lane, lateral_force):
        for i, (target, limit) in enumerate(zip(desired, (6.0, 6.0, TORQUE_NM))):
            self.torques[i] += self.lag * (_clip(target, limit) - self.torques[i])
        self.data.ctrl[self.drive] = self.torques
        self.data.ctrl[self.gate_drive] = GATE_PARKED_Y if gate_in_lane else 0.0
        self.data.xfrc_applied[self.base, 1] = lateral_force
        self.mj.mj_step2(self.model, self.data)

    def blocked(self):
        return abs(self.data.geom_xpos[self.obstacle, 1]) <= (
            self.model.geom_size[self.obstacle, 1] + GATE_ENVELOPE_Y)

    def pose(self, body):
        return Pose(tuple(map(float, self.data.xpos[body])), tuple(map(float, self.data.xquat[body])))

    def snapshot(self, gate_deployed):
        return State(self.pose(self.base), self.pose(self.tray), float(self.data.qpos[self.tray_joint.qposadr[0]]),
                     tuple(float(self.data.qpos[joint.qposadr[0]]) for joint in self.wheel_joints),
                     self.pose(self.gate), gate_deployed)

    def clearance(self, targets, cap):
        return min(self.mj.mj_geomDistance(self.model, self.data, a, b, cap, None)
                   for a in self.robot_geoms for b in targets)

    def slip_squared(self):
        forward = self.data.xmat[self.base, ::3]
        errors = []
        for body, joint in zip(self.wheel_bodies, self.wheel_joints):
            self.mj.mj_objectVelocity(self.model, self.data, self.mj.mjtObj.mjOBJ_XBODY,
                                      body, self.scratch, 0)
            errors.append((float(self.data.qvel[joint.dofadr[0]]) * WHEEL_RADIUS
                           - float(self.scratch[3:] @ forward)) ** 2)
        return fmean(errors)


class Feedback:
    """Noisy 5 Hz pose fixes and 100 Hz wheel encoder/IMU dead reckoning."""

    def __init__(self, seed):
        self.rng = random.Random(seed)
        self.yaw_bias = self.rng.gauss(0, 0.003)
        self.roll_bias = self.rng.gauss(0, 0.002)
        self.x = self.y = self.yaw = self.roll = 0.0

    def read(self, plant, tick):
        rng, data = self.rng, plant.data
        wheels = tuple(float(data.qvel[joint.dofadr[0]]) * WHEEL_RADIUS + rng.gauss(0, 0.002)
                       for joint in plant.wheel_joints)
        yaw_rate = float(data.sensor("base_gyro").data[2]) + self.yaw_bias + rng.gauss(0, 0.004)
        tray_rate = float(data.sensor("tray_gyro").data[0]) + self.roll_bias + rng.gauss(0, 0.002)
        joint_roll = float(data.sensor("tray_encoder").data[0]) + rng.gauss(0, 0.0002)
        if tick % 20 == 0:
            x, y, _ = data.xpos[plant.base]
            roll, yaw = _roll_yaw(data.xquat[plant.base])
            self.x, self.y = x + rng.gauss(0, 0.003), y + rng.gauss(0, 0.003)
            self.yaw, self.roll = yaw + rng.gauss(0, 0.003), roll + rng.gauss(0, 0.001)
        else:
            mid = self.yaw + yaw_rate * CONTROL_DT / 2
            ds = fmean(wheels) * CONTROL_DT
            self.x += ds * math.cos(mid)
            self.y += ds * math.sin(mid)
            self.yaw = _wrap(self.yaw + yaw_rate * CONTROL_DT)
        return wheels, self.roll + joint_roll, tray_rate


def _point_segment(x, y, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    u = ((x - a[0]) * dx + (y - a[1]) * dy) / length**2
    clamped = max(0.0, min(1.0, u))
    return math.hypot(x - a[0] - clamped * dx, y - a[1] - clamped * dy)


class RouteFollower:
    def __init__(self, graph):
        self.graph = graph
        self.points = {node: world_xy(graph, node) for node in graph.map.nodes}
        self.planner = make_planner("auto", graph, START, GOAL)
        self.initial = self.planner.plan()
        if not self.initial.feasible or self.initial.path[:2] != (START, HOLD):
            raise ValueError("the physics excerpt requires the south trunk approach")
        self.remaining = list(self.initial.path)
        self.visits = [{"node": START, "time_s": 0.0, "error_m": 0.0}]
        self.events = []
        self.decision = None
        self.reopen_at = math.inf
        self.deployed = False
        self.closed = False
        self.arrival_s = None
        self.wait_displacement_m = 0.0
        self.wait_position = None

    def update(self, plant, feedback, wheels, time_s, clearing_s):
        x, y, _ = plant.data.xpos[plant.base]
        if not self.deployed and feedback.x >= 5.25:
            self.deployed = True
            self.events.append({"time_s": time_s, "kind": "deploy", "chassis_xy_m": (float(x), float(y))})
        blocked = plant.blocked()
        if blocked and not self.closed:
            self.closed = True
            self.graph.block(*BLOCKED)
            self.events.append({"time_s": time_s, "kind": "blockage_detected", "edge": BLOCKED,
                                "obstacle_xy_m": tuple(map(float, plant.data.geom_xpos[plant.obstacle, :2]))})
        elif self.closed and not blocked and time_s >= self.reopen_at:
            self.closed = False
            self.graph.unblock(*BLOCKED)
            self.events.append({"time_s": time_s, "kind": "reopened", "edge": BLOCKED})

        if len(self.remaining) == 1:
            return 0.0, 0.0
        a, b = self.remaining[:2]
        bx, by = self.points[b]
        error = math.hypot(bx - x, by - y)
        actual_speed = math.hypot(*plant.data.qvel[:2])
        if error <= ARRIVAL_RADIUS and actual_speed < 0.12:
            self.visits.append({"node": b, "time_s": time_s, "error_m": error})
            self.remaining.pop(0)
            if b == GOAL:
                self.arrival_s = time_s
                return 0.0, 0.0
            if b == HOLD and self.decision is None:
                if not self.closed:
                    raise RuntimeError("the gate did not occupy the aisle before the decision node")
                self._replan(a, time_s, clearing_s)

        if self.decision == WAIT and self.closed:
            if self.wait_position is None:
                self.wait_position = (x, y)
            self.wait_displacement_m = max(self.wait_displacement_m,
                                           math.hypot(x - self.wait_position[0], y - self.wait_position[1]))
            return tuple(-5.0 * wheel for wheel in wheels)
        return self._wheel_torques(feedback, wheels)

    def _replan(self, arrived_from, time_s, clearing_s):
        decision = evaluate_closure(make_graph(), arrived_from, clearing_s)
        edge_index = self.graph.map.edge_index(*BLOCKED)
        blocked = self.planner.replan([edge_index], start=HOLD, arrived_from=arrived_from)
        if blocked.path != decision.detour.path or decision.action not in (WAIT, DETOUR):
            raise RuntimeError("persistent closure replan disagrees with the decision candidates")
        self.remaining = list(decision.route.path)
        self.decision = decision.action
        self.reopen_at = time_s + clearing_s
        self.events.append({"time_s": time_s, "kind": "replan", "edge": BLOCKED,
                            "blocked_edge_indices": sorted(self.graph.blocked_edges()),
                            "decision_node": HOLD, "arrived_from": arrived_from, "action": decision.action,
                            "before": _plan_record(decision.original), "blocked_plan": _plan_record(blocked),
                            "selected": _plan_record(decision.route), "t_clear_s": decision.t_clear_s,
                            "t_wait_s": decision.t_wait_s, "t_detour_s": decision.t_detour_s,
                            "break_even_s": decision.critical_clearing_time_s})

    def _wheel_torques(self, pose, measured):
        a, b = self.remaining[:2]
        bx, by = self.points[b]
        dx, dy = bx - pose.x, by - pose.y
        error = math.hypot(dx, dy)
        angle = _wrap(math.atan2(dy, dx) - pose.yaw)
        limit = min(self.graph.map.edge_between(a, b).speed_limit_mps, self.graph.robot.max_speed_mps)
        speed = min(limit, 1.6 * error) * max(0.0, math.cos(angle)) ** 4
        turn = _clip(3.5 * angle, 1.8)
        desired = (speed - TRACK * turn / 2, speed + TRACK * turn / 2)
        return tuple(5.0 * (target - observed) + 0.36 * target for target, observed in zip(desired, measured))

    def tracking_error(self, x, y):
        points = [self.points[node] for node in self.remaining[:2]]
        if len(points) == 1:
            return math.hypot(x - points[0][0], y - points[0][1])
        return _point_segment(x, y, *points)


class Measurements:
    def __init__(self, plant):
        self.plant = plant
        self.wheel_contacts = {side: {} for side in plant.tires.values()}
        self.seam_steps = {side: 0 for side in plant.tires.values()}
        self.obstacle_contacts = self.wall_contacts = 0
        self.obstacle_impulse_ns = 0.0
        self.obstacle_clearance_m = self.wall_clearance_m = math.inf
        self.max_wheel_torque_nm = self.max_tray_torque_nm = 0.0
        self.cross_track_max_m = self.path_squared = self.slip_squared = 0.0
        self.rolls_deg = []
        self.torque_tv_nm = 0.0

    def kinematics(self, follower, angle):
        p = self.plant
        x, y, _ = p.data.xpos[p.base]
        error = follower.tracking_error(x, y)
        self.cross_track_max_m = max(error, self.cross_track_max_m)
        self.path_squared += error**2
        self.slip_squared += p.slip_squared()
        self.rolls_deg.append(abs(math.degrees(angle)))
        self.obstacle_clearance_m = min(self.obstacle_clearance_m, p.clearance((p.obstacle,), 40.0))
        self.wall_clearance_m = min(self.wall_clearance_m, p.clearance(p.walls, 40.0))

    def solved_contacts(self, time_s):
        p = self.plant
        left, right, tray = map(float, p.data.actuator_force[p.drive])
        self.max_wheel_torque_nm = max(self.max_wheel_torque_nm, abs(left), abs(right))
        self.max_tray_torque_nm = max(self.max_tray_torque_nm, abs(tray))
        regimes = {side: set() for side in p.tires.values()}
        for i in range(p.data.ncon):
            contact = p.data.contact[i]
            a, b = map(int, contact.geom)
            if b in p.floor or a in p.tires:
                a, b = b, a
            if a in p.floor and b in p.tires:
                p.mj.mj_contactForce(p.model, p.data, i, p.scratch)
                force = float(p.scratch[0])
                if force <= 0.1:
                    continue
                side, name = p.tires[b], p.geom_names[a]
                regimes[side].add(name.split("_")[0])
                mu = tuple(map(float, contact.friction[:2]))
                position = tuple(map(float, contact.pos))
                record = self.wheel_contacts[side].setdefault(name, {
                    "mu": list(mu), "contact_count": 0, "first_time_s": time_s,
                    "first_position_m": position, "first_normal_force_n": force,
                    "position_min_m": position, "position_max_m": position,
                })
                if record["mu"] != list(mu):
                    raise RuntimeError("a spatial floor tile changed coefficient")
                record["contact_count"] += 1
                record["last_time_s"] = time_s
                record["position_min_m"] = tuple(map(min, zip(record["position_min_m"], position)))
                record["position_max_m"] = tuple(map(max, zip(record["position_max_m"], position)))
            elif a in p.robot_geoms or b in p.robot_geoms:
                if p.obstacle in (a, b):
                    self.obstacle_contacts += 1
                    p.mj.mj_contactForce(p.model, p.data, i, p.scratch)
                    self.obstacle_impulse_ns += DT * float(p.scratch[0])
                if a in p.walls or b in p.walls:
                    self.wall_contacts += 1
        for side, found in regimes.items():
            self.seam_steps[side] += len(found) > 1

    def summary(self):
        count = len(self.rolls_deg)
        return {
            "path_rmse_m": math.sqrt(self.path_squared / count),
            "cross_track_max_m": self.cross_track_max_m,
            "slip_rms_mps": math.sqrt(self.slip_squared / count),
            "tray_roll_peak_deg": max(self.rolls_deg), "tray_roll_mae_deg": fmean(self.rolls_deg),
            "tray_torque_tv_nm": self.torque_tv_nm,
            "max_wheel_torque_nm": self.max_wheel_torque_nm, "max_tray_torque_nm": self.max_tray_torque_nm,
            "obstacle_contact_count": self.obstacle_contacts, "obstacle_impulse_ns": self.obstacle_impulse_ns,
            "wall_contact_count": self.wall_contacts,
            "min_obstacle_clearance_m": self.obstacle_clearance_m,
            "min_wall_clearance_m": self.wall_clearance_m,
            "wheel_floor_contacts": self.wheel_contacts, "seam_steps": self.seam_steps,
        }


@dataclass
class Episode:
    metrics: dict
    trajectory: dict | None
    transitions: list[Transition]


def run_episode(mode, seed, *, clearing_s=45.0, weights=INITIAL_WEIGHTS, record=False,
                explore=False, horizon_s=72.0):
    if mode not in MODES or (explore and mode != "PPO") or horizon_s <= 0 or clearing_s <= 0:
        raise ValueError("invalid controller, exploration, or horizon")
    domain = training_domain(seed) if explore else Domain()
    plant = Plant(domain)
    follower = RouteFollower(make_graph())
    feedback = Feedback(seed)
    policy = None if mode == "PPO" else TrayController(mode)
    rng = random.Random(seed + 200_000)
    metrics = None if explore else Measurements(plant)
    states, transitions = [], []
    desired = (0.0, 0.0, 0.0)
    previous_action = None
    for step in range(round(horizon_s * PHYSICS_HZ) + 1):
        time_s = step / PHYSICS_HZ
        plant.begin()
        angle, _ = _roll_yaw(plant.data.xquat[plant.tray])
        if step % CONTROL_STEPS == 0:
            if previous_action is not None:
                rate = float(plant.data.sensor("tray_gyro").data[0])
                reward = -(angle / 0.020)**2 - 0.10 * (rate / 0.40)**2
                reward -= 0.025 * (plant.torques[2] / TORQUE_NM)**2
                transitions.append(Transition(*previous_action, reward))
            wheels, measured_roll, tray_rate = feedback.read(plant, step // CONTROL_STEPS)
            torque = follower.update(plant, feedback, wheels, time_s, clearing_s)
            if policy is None:
                observation = features(measured_roll, tray_rate)
                mean = mean_action(weights, observation)
                latent = rng.gauss(mean, SIGMA) if explore else mean
                tray_torque = TORQUE_NM * _clip(latent, 1.0)
                if explore:
                    previous_action = (observation, latent, mean)
            else:
                tray_torque = policy.step(measured_roll, tray_rate, CONTROL_DT)
            desired = (*torque, tray_torque)
        if record:
            states.append(plant.snapshot(follower.deployed))
        if metrics is not None:
            metrics.kinematics(follower, angle)
        if follower.arrival_s is not None and time_s >= follower.arrival_s + 0.75:
            break
        push = sum(force for start, end, force in PUSH_INTERVALS if start <= time_s < end)
        previous_torque = plant.torques[2]
        plant.advance(desired, follower.deployed and time_s < follower.reopen_at, push)
        if metrics is not None:
            metrics.solved_contacts(time_s)
            metrics.torque_tv_nm += abs(plant.torques[2] - previous_torque)

    if explore:
        return Episode({}, None, transitions)
    final = plant.pose(plant.base).position_m
    parameters = {"domain": asdict(domain), "seed": seed, "clearing_s": clearing_s,
                  "push_intervals_s_n": PUSH_INTERVALS, "physics_hz": PHYSICS_HZ,
                  "control_hz": round(1 / CONTROL_DT), "mjcf_hashes": {
                      model.name: hashlib.sha256(model.read_bytes()).hexdigest()
                      for model in (MODEL, CHASSIS_MODEL)}}
    result = {**metrics.summary(), "mujoco_version": plant.mj.__version__, "controller": mode,
              "scenario": parameters, "initial": _plan_record(follower.initial),
              "events": follower.events, "visits": follower.visits, "arrival_s": follower.arrival_s,
              "final_xy_m": final[:2], "goal_error_m": math.dist(final[:2], follower.points[GOAL]),
              "wait_displacement_m": follower.wait_displacement_m, "end_time_s": time_s}
    trajectory = None
    if record:
        trajectory = export_trajectory(states, mode, seed)
        trajectory.update({"schema": "yuki.mujoco.planner-loop.v1", **scene_metadata(follower.graph),
                           "initial": result["initial"], "events": result["events"], "visits": result["visits"],
                           "comparison": {"arrival_s": follower.arrival_s, "goal_error_m": result["goal_error_m"]}})
        validate_replay(trajectory)
    return Episode(result, trajectory, transitions)


def validate_replay(result):
    """Check the playback clock, finite transforms and quaternion continuity."""
    if (result["schema"] != "yuki.mujoco.planner-loop.v1" or result["fps"] != 60
            or result["physics_hz"] != PHYSICS_HZ or not result["frames"]):
        raise ValueError("unknown or empty closed-loop trajectory")
    previous = None
    for index, frame in enumerate(result["frames"]):
        if frame["time_s"] != index / 60 or frame["frame"] != index:
            raise ValueError("nonuniform replay clock")
        values = list(frame["wheel_angles_rad"].values()) + [frame["tray_roll_rad"]]
        for name in ("chassis", "tray", "obstacle"):
            pose = frame[name]
            q = pose["quaternion_wxyz"]
            if len(q) != 4 or len(pose["position_m"]) != 3 or abs(math.hypot(*q) - 1) > 1e-8:
                raise ValueError("invalid replay pose")
            if previous is not None and sum(a * b for a, b in zip(previous[name]["quaternion_wxyz"], q)) < 0:
                raise ValueError("discontinuous quaternion signs")
            values.extend((*q, *pose["position_m"]))
        if not all(map(math.isfinite, values)):
            raise ValueError("nonfinite replay value")
        previous = frame
    event_times = [event["time_s"] for event in result["events"]]
    if event_times != sorted(event_times) or any(not 0 <= t <= previous["time_s"] for t in event_times):
        raise ValueError("event outside the playback clock")


def train_policy(iterations):
    weights, history = INITIAL_WEIGHTS, []
    for iteration in range(iterations):
        seeds = tuple(range(1000 + 6 * iteration, 1006 + 6 * iteration))
        episodes = [run_episode("PPO", seed, weights=weights, explore=True, horizon_s=22.0).transitions
                    for seed in seeds]
        weights = ppo_update(weights, episodes)
        entry = {"seeds": seeds, "weights": weights, "ticks_per_rollout": len(episodes[0]),
                 "mean_episode_return": fmean(sum(step.reward for step in episode) for episode in episodes)}
        history.append(entry)
        print(f"PPO iteration {iteration + 1}: {entry}", flush=True)
    return weights, history


def run_evaluation(output, seeds, iterations):
    output.mkdir(parents=True, exist_ok=True)
    weights, history = train_policy(iterations)
    runs = []
    for seed in seeds:
        for mode in MODES:
            episode = run_episode(mode, seed, weights=weights, record=True)
            _write_json(output / f"trajectory_{mode.lower()}_{seed}.json", episode.trajectory)
            runs.append(episode.metrics)
            print(mode, seed, "arrival", episode.metrics["arrival_s"], flush=True)
    short = run_episode("HOSMC", seeds[0], clearing_s=2.0, record=True)
    _write_json(output / "trajectory_wait.json", short.trajectory)
    _write_json(output / "metrics.json", {"training": history, "initial_weights": INITIAL_WEIGHTS,
                "evaluation": runs, "short_closure": short.metrics})


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seeds", type=int, nargs="+", default=SEEDS)
    parser.add_argument("--train-iterations", type=int, default=6)
    args = parser.parse_args(argv)
    if args.train_iterations < 1 or set(args.seeds) & set(range(1000, 1000 + 6 * args.train_iterations)):
        parser.error("use at least one training iteration and disjoint evaluation seeds")
    if not mujoco_available():
        parser.error("this command requires the optional MuJoCo package")
    run_evaluation(args.output, args.seeds, args.train_iterations)


if __name__ == "__main__":
    main()
