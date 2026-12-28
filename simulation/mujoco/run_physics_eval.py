"""Headless MuJoCo comparison of four tray controllers in one fab aisle."""

from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import math
import random
import sys
from dataclasses import dataclass
from importlib.metadata import PackageNotFoundError, version
from pathlib import Path
from statistics import fmean

ROOT = Path(__file__).resolve().parents[2]
MODEL = Path(__file__).with_name("fab_amr_tray.xml")
if __package__ in (None, ""):
    sys.path.insert(0, str(ROOT))

from planner.hosmc_controller import HOSMC, PID, SMC, TORQUE_NM, TrayController
from simulation.mujoco.policy import (
    INITIAL_WEIGHTS, SIGMA, Transition, features, mean_action, ppo_update,
)
from simulation.mujoco.trajectory import DT, PHYSICS_HZ, Pose, State, export_trajectory

MODEL_REVISION = "fab-amr-tray-v1"
MODES = (PID, SMC, HOSMC, "RL")
EVAL_SEEDS = (41, 73, 101)
TRAIN_START = 1000
TRAIN_ITERATIONS = 12
TRAIN_BATCH = 6
CONTROL_HZ = 100
CONTROL_STEPS = PHYSICS_HZ // CONTROL_HZ
POSE_PERIOD = CONTROL_HZ // 5
DURATION_STEPS = 6 * PHYSICS_HZ
WET_START, WET_END = 850, 2100
RELEASE_STEP = 1300
OBSTACLE_POSITION = (2.03, -0.48, 0.112)
OBSTACLE_VELOCITY = (0.0, 2.0, 0.0)
PUSH_START, PUSH_END = 1500, 1610
PUSH_FORCE = 41.0
MOTOR_TAU = 0.012
WHEEL_RADIUS = 0.08
TRACK = 0.43
DRY_MU, WET_MU = 0.65, 0.25
WHEEL_LIMIT = 6.0
ENCODER_QUANTUM = math.tau / 4096


def _clip(value, limit):
    return max(-limit, min(value, limit))


def _wrap(angle):
    return math.remainder(angle, math.tau)


def _roll_yaw(quaternion):
    w, x, y, z = quaternion
    return (math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
            math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def mujoco_available():
    spec = importlib.util.find_spec("mujoco")
    # A namespace alone can appear if simulation/ was added to PYTHONPATH.
    if spec is not None and spec.origin is not None:
        return True
    try:
        version("mujoco")
    except PackageNotFoundError:
        return False
    return True  # A damaged installation must fail validation.


@dataclass(frozen=True)
class Reference:
    x: float
    y: float
    yaw: float
    speed: float
    yaw_rate: float


def _reference():
    x = y = yaw = 0.0
    samples = []
    for step in range(DURATION_STEPS + 1):
        t = step / PHYSICS_HZ
        speed = 0.8 * min(1.0, t / 0.7, max(0.0, (5.5 - t) / 0.9))
        yaw_rate = 0.92 * math.sin(math.tau * (t - 1.2) / 1.6) if 1.2 <= t < 2.8 else 0.0
        samples.append(Reference(x, y, yaw, speed, yaw_rate))
        x += DT * speed * math.cos(yaw + DT * yaw_rate / 2)
        y += DT * speed * math.sin(yaw + DT * yaw_rate / 2)
        yaw += DT * yaw_rate
    return tuple(samples)


REFERENCE = _reference()


@dataclass(frozen=True)
class Noise:
    wheel_angles: tuple[float, ...]
    wheel_rates: tuple[float, ...]
    yaw_rate: float
    tray_rate: float
    tray_angle: float
    base_accel: tuple[float, ...]
    tray_accel: tuple[float, ...]
    pose: tuple[float, ...]


@dataclass(frozen=True)
class Scenario:
    seed: int
    noise: tuple[Noise, ...]
    gyro_bias: tuple[float, float]
    fingerprint: str
    dry_mu: float = DRY_MU
    wet_mu: float = WET_MU
    mass_scale: float = 1.0
    height_scale: float = 1.0
    motor_tau: float = MOTOR_TAU

    def friction(self, step):
        return self.wet_mu if WET_START <= step < WET_END else self.dry_mu


def make_scenario(seed, *, training=False):
    rng = random.Random(seed)
    bias = (rng.gauss(0, 0.003), rng.gauss(0, 0.002))
    tape = []
    for _ in range(DURATION_STEPS // CONTROL_STEPS + 1):
        tape.append(Noise(
            tuple(rng.gauss(0, 0.0005) for _ in range(2)),
            tuple(rng.gauss(0, 0.025) for _ in range(2)),
            rng.gauss(0, 0.004), rng.gauss(0, 0.002), rng.gauss(0, 0.0002),
            tuple(rng.gauss(0, 0.025) for _ in range(3)),
            tuple(rng.gauss(0, 0.025) for _ in range(3)),
            tuple(rng.gauss(0, sigma) for sigma in (0.003, 0.003, 0.003, 0.001)),
        ))
    parameters = {}
    if training:
        domain = random.Random(seed + 100_000)
        wet, dry = sorted(domain.uniform(0.20, 0.80) for _ in range(2))
        parameters = dict(dry_mu=dry, wet_mu=wet, mass_scale=domain.uniform(0.85, 1.15),
                          height_scale=domain.uniform(0.80, 1.20),
                          motor_tau=domain.uniform(0.008, 0.020))
    fingerprint = hashlib.sha256(repr((seed, bias, tape, REFERENCE, parameters,
                                      DRY_MU, WET_MU, WET_START, WET_END, MOTOR_TAU,
                                      RELEASE_STEP, OBSTACLE_POSITION, OBSTACLE_VELOCITY,
                                      PUSH_START, PUSH_END, PUSH_FORCE,
                                      WHEEL_LIMIT, TORQUE_NM)).encode()).hexdigest()
    return Scenario(seed, tuple(tape), bias, fingerprint, **parameters)


@dataclass(frozen=True)
class Observation:
    wheel_angles: tuple[float, ...]
    wheel_rates: tuple[float, ...]
    yaw_rate: float
    tray_rate: float
    joint_roll: float
    base_accel: tuple[float, ...]
    tray_accel: tuple[float, ...]
    pose: tuple[float, ...] | None


class Plant:
    """Named MuJoCo state, torque dynamics and sensor interface."""

    def __init__(self, scenario):
        import mujoco

        self.mj = mujoco
        self.scenario = scenario
        self.model = model = mujoco.MjModel.from_xml_path(str(MODEL))
        self.data = mujoco.MjData(model)
        if model.opt.timestep != DT:
            raise ValueError("MJCF timestep differs from the evaluator")
        self.bodies = {name: model.body(name).id
                       for name in ("chassis", "tray", "left_wheel", "right_wheel", "aisle_obstacle")}
        self.joints = {name: model.joint(name).qposadr.item()
                       for name in ("left_axle", "right_axle", "tray_roll", "obstacle_free")}
        self.dofs = {name: model.joint(name).dofadr.item() for name in self.joints}
        self.sensors = {model.sensor(i).name: slice(int(adr), int(adr + dim))
                        for i, (adr, dim) in enumerate(zip(model.sensor_adr, model.sensor_dim))}
        self.floor = model.geom("floor").id
        self.tires = {model.geom(f"{side}_tire").id: side for side in ("left", "right")}
        self.obstacle_geom = model.geom("obstacle_shell").id
        self.robot_bodies = {index for name, index in self.bodies.items() if name != "aisle_obstacle"}
        self.pairs = [model.pair(f"{side}_floor").id for side in ("left", "right")]
        self.tau_fraction = -math.expm1(-DT / scenario.motor_tau)
        self.torques = (0.0, 0.0, 0.0)
        self.friction = None
        self.contact_values = {side: {"dry": set(), "wet": set()} for side in self.tires.values()}
        tray = self.bodies["tray"]
        model.body_mass[tray] *= scenario.mass_scale
        model.body_inertia[tray] *= scenario.mass_scale
        model.body_ipos[tray, 2] *= scenario.height_scale
        mujoco.mj_setConst(model, self.data)
        mujoco.mj_resetData(model, self.data)
        self._set_friction(scenario.dry_mu)
        mujoco.mj_forward(model, self.data)
        self.scratch = self.data.qvel[:6].copy()

    def _set_friction(self, coefficient):
        self.model.pair_friction[self.pairs, :2] = coefficient
        self.friction = coefficient

    def prepare(self, step):
        coefficient = self.scenario.friction(step)
        if self.friction != coefficient:
            self._set_friction(coefficient)
        if step == RELEASE_STEP:
            qpos = self.joints["obstacle_free"]
            dof = self.dofs["obstacle_free"]
            self.data.qpos[qpos:qpos + 7] = (*OBSTACLE_POSITION, 1, 0, 0, 0)
            self.data.qvel[dof:dof + 6] = (*OBSTACLE_VELOCITY, 0, 0, 0)
            self.data.qacc_warmstart[dof:dof + 6] = 0
        self.data.xfrc_applied[self.bodies["chassis"], 1] = (
            PUSH_FORCE if PUSH_START <= step < PUSH_END else 0.0)
        self.mj.mj_step1(self.model, self.data)

    def advance(self, target):
        bounded = tuple(_clip(u, limit) for u, limit in zip(target, (WHEEL_LIMIT, WHEEL_LIMIT, TORQUE_NM)))
        self.torques = tuple(u + self.tau_fraction * (goal - u) for u, goal in zip(self.torques, bounded))
        self.data.ctrl[:] = self.torques
        self.mj.mj_step2(self.model, self.data)

    def observe(self, tick):
        noise = self.scenario.noise[tick]
        bias_yaw, bias_tray = self.scenario.gyro_bias

        def read(name):
            return self.data.sensordata[self.sensors[name]]

        pose = None
        if tick % POSE_PERIOD == 0:
            x, y, _ = read("base_position")
            roll, yaw = _roll_yaw(read("base_attitude"))
            pose = tuple(float(a) + b for a, b in zip((x, y, yaw, roll), noise.pose))
        angles = tuple(round((float(read(f"{side}_encoder")[0]) + error) / ENCODER_QUANTUM)
                       * ENCODER_QUANTUM for side, error in zip(("left", "right"), noise.wheel_angles))
        rates = tuple(float(read(f"{side}_encoder_rate")[0]) + error
                      for side, error in zip(("left", "right"), noise.wheel_rates))
        return Observation(angles, rates, float(read("base_gyro")[2]) + bias_yaw + noise.yaw_rate,
                           float(read("tray_gyro")[0]) + bias_tray + noise.tray_rate,
                           float(read("tray_encoder")[0]) + noise.tray_angle,
                           tuple(float(x) + e for x, e in zip(read("base_accel"), noise.base_accel)),
                           tuple(float(x) + e for x, e in zip(read("tray_accel"), noise.tray_accel)),
                           pose)

    def snapshot(self, step):
        def pose(name):
            index = self.bodies[name]
            return Pose(tuple(map(float, self.data.xpos[index])), tuple(map(float, self.data.xquat[index])))

        return State(pose("chassis"), pose("tray"), float(self.data.qpos[self.joints["tray_roll"]]),
                     tuple(float(self.data.qpos[self.joints[f"{side}_axle"]]) for side in ("left", "right")),
                     pose("aisle_obstacle"), step >= RELEASE_STEP)

    def contact_impulse(self, step):
        """Read solved normal forces after advance and the actual contact coefficients."""
        force = 0.0
        regime = "wet" if WET_START <= step < WET_END else "dry"
        for i in range(self.data.ncon):
            contact = self.data.contact[i]
            a, b = contact.geom
            if self.floor in (a, b):
                tire = self.tires.get(b if a == self.floor else a)
                if tire is not None:
                    self.contact_values[tire][regime].add(tuple(map(float, contact.friction[:2])))
            elif self.obstacle_geom in (a, b):
                other = b if a == self.obstacle_geom else a
                body = self.model.geom_bodyid[other]
                if body in self.robot_bodies:
                    self.mj.mj_contactForce(self.model, self.data, i, self.scratch)
                    force += float(self.scratch[0])
        return DT * force

    def squared_slip(self):
        """Mean over wheels of squared longitudinal rim-to-ground speed."""
        data = self.data
        forward = data.xmat[self.bodies["chassis"], ::3]
        errors = []
        for side in ("left", "right"):
            self.mj.mj_objectVelocity(self.model, data, self.mj.mjtObj.mjOBJ_XBODY,
                                      self.bodies[f"{side}_wheel"], self.scratch, 0)
            longitudinal = float(self.scratch[3:] @ forward)
            rim = float(data.qvel[self.dofs[f"{side}_axle"]]) * WHEEL_RADIUS
            errors.append((rim - longitudinal)**2)
        return fmean(errors)


class DriveServo:
    """Shared differential drive with 5 Hz pose fixes and IMU/encoder dead reckoning."""

    def __init__(self):
        self.x = self.y = self.yaw = self.roll = 0.0

    def step(self, observed, reference):
        left, right = (speed * WHEEL_RADIUS for speed in observed.wheel_rates)
        if observed.pose is not None:
            self.x, self.y, self.yaw, self.roll = observed.pose
        else:
            speed = (left + right) / 2
            mid_yaw = self.yaw + observed.yaw_rate / (2 * CONTROL_HZ)
            self.x += speed * math.cos(mid_yaw) / CONTROL_HZ
            self.y += speed * math.sin(mid_yaw) / CONTROL_HZ
            self.yaw = _wrap(self.yaw + observed.yaw_rate / CONTROL_HZ)
        dx, dy = reference.x - self.x, reference.y - self.y
        along = dx * math.cos(self.yaw) + dy * math.sin(self.yaw)
        across = -dx * math.sin(self.yaw) + dy * math.cos(self.yaw)
        speed = _clip(reference.speed + 2.0 * along, 1.1)
        heading = _wrap(reference.yaw - self.yaw) + math.atan2(2.0 * across, 0.6 + abs(reference.speed))
        turn = _clip(reference.yaw_rate + 2.8 * heading, 2.5)
        return (3.3 * (speed - TRACK * turn / 2 - left),
                3.3 * (speed + TRACK * turn / 2 - right))


@dataclass
class Episode:
    metrics: dict
    states: list[State]
    transitions: list[Transition]


def run_episode(mode, scenario, *, weights=INITIAL_WEIGHTS, explore=False, record=False):
    if mode not in MODES or (explore and mode != "RL"):
        raise ValueError("unknown mode or exploration requested for a fixed controller")
    plant = Plant(scenario)
    drive = DriveServo()
    policy = TrayController(mode) if mode != "RL" else None
    rng = random.Random(scenario.seed + 200_000)
    states, transitions = [], []
    angles = []
    path_squared = slip_squared = impulse = variation = 0.0
    max_tray_torque = max_wheel_torque = 0.0
    last_action = None
    target = (0.0, 0.0, 0.0)
    for step in range(DURATION_STEPS + 1):
        plant.prepare(step)
        data = plant.data
        tray = plant.bodies["tray"]
        angle, _ = _roll_yaw(data.xquat[tray])
        if record:
            states.append(plant.snapshot(step))
        if not explore:
            angles.append(abs(math.degrees(angle)))
            x, y, _ = data.xpos[plant.bodies["chassis"]]
            ref = REFERENCE[step]
            path_squared += (x - ref.x)**2 + (y - ref.y)**2
            slip_squared += plant.squared_slip()

        if step % CONTROL_STEPS == 0:
            observed = plant.observe(step // CONTROL_STEPS)
            if last_action is not None:
                # Rewards use simulator truth, while the actor only sees noisy measurements.
                rate = data.sensordata[plant.sensors["tray_gyro"]][0]
                reward = -(angle / 0.020)**2 - 0.10 * (rate / 0.40)**2
                reward -= 0.025 * (plant.torques[2] / TORQUE_NM)**2
                transitions.append(Transition(*last_action, float(reward)))
            if step == DURATION_STEPS:
                break
            wheels = drive.step(observed, REFERENCE[step])
            measured_roll = drive.roll + observed.joint_roll
            if policy is None:
                observation = features(measured_roll, observed.tray_rate)
                mean = mean_action(weights, observation)
                latent = rng.gauss(mean, SIGMA) if explore else mean
                torque = TORQUE_NM * _clip(latent, 1.0)
                if explore:
                    last_action = (observation, latent, mean)
            else:
                torque = policy.step(measured_roll, observed.tray_rate, 1 / CONTROL_HZ)
            target = (*wheels, torque)
        previous = plant.torques[2]
        plant.advance(target)
        if not explore:
            left, right, tray_torque = map(float, data.actuator_force)
            variation += abs(tray_torque - previous)
            impulse += plant.contact_impulse(step)
            max_tray_torque = max(max_tray_torque, abs(tray_torque))
            max_wheel_torque = max(max_wheel_torque, abs(left), abs(right))

    if explore:
        return Episode({}, states, transitions)
    last_bad = max((i for i in range(WET_END, len(angles)) if angles[i] > 0.10), default=WET_END - 1)
    recovered = last_bad + 1
    metrics = {
        "seed": scenario.seed,
        "scenario_sha256": scenario.fingerprint,
        "peak_roll_deg": max(angles),
        "tail_mae_deg": fmean(angles[-PHYSICS_HZ:]),
        "recovery_s": (recovered - WET_END) / PHYSICS_HZ
        if DURATION_STEPS - recovered >= PHYSICS_HZ // 4 else None,
        "tray_torque_tv_nm": variation,
        "path_rmse_m": math.sqrt(path_squared / len(angles)),
        "slip_rms_mps": math.sqrt(slip_squared / len(angles)),
        "obstacle_impulse_ns": impulse,
        "max_tray_torque_nm": max_tray_torque,
        "max_wheel_torque_nm": max_wheel_torque,
        "wheel_floor_friction": {side: {regime: sorted(values) for regime, values in phases.items()}
                                 for side, phases in plant.contact_values.items()},
    }
    return Episode(metrics, states, transitions)


def train_policy(iterations=TRAIN_ITERATIONS):
    if iterations < 1:
        raise ValueError("training requires at least one policy update")
    weights = INITIAL_WEIGHTS
    history = []
    for iteration in range(iterations):
        seeds = tuple(TRAIN_START + iteration * TRAIN_BATCH + index for index in range(TRAIN_BATCH))
        episodes = [run_episode("RL", make_scenario(seed, training=True), weights=weights,
                                explore=True).transitions for seed in seeds]
        weights = ppo_update(weights, episodes)
        history.append({"seeds": seeds, "weights": weights,
                        "mean_episode_return": fmean(sum(step.reward for step in episode) for episode in episodes)})
    return weights, history


def _write_json(path, value):
    path.write_text(json.dumps(value, allow_nan=False, separators=(",", ":")) + "\n", encoding="utf-8")


def run_evaluation(output, seeds=EVAL_SEEDS, iterations=TRAIN_ITERATIONS):
    import mujoco

    output = Path(output).resolve()
    if output.is_relative_to(ROOT):
        raise ValueError("write evaluation artifacts outside the repository")
    if (not seeds or len(set(seeds)) != len(seeds)
            or any(TRAIN_START <= seed < TRAIN_START + iterations * TRAIN_BATCH for seed in seeds)):
        raise ValueError("evaluation seeds must be distinct and disjoint from training")
    weights, training = train_policy(iterations)
    output.mkdir(parents=True, exist_ok=True)
    results = {mode: [] for mode in MODES}
    for seed in seeds:
        scenario = make_scenario(seed)
        for mode in MODES:
            episode = run_episode(mode, scenario, weights=weights, record=True)
            results[mode].append(episode.metrics)
            _write_json(output / f"{mode.lower()}-{seed}.json", export_trajectory(episode.states, mode, seed))
    summary = {
        "model": MODEL_REVISION,
        "mjcf_sha256": hashlib.sha256(MODEL.read_bytes()).hexdigest(),
        "mujoco": mujoco.__version__,
        "python": sys.version.split()[0],
        "evaluation_seeds": seeds,
        "initial_weights": INITIAL_WEIGHTS,
        "trained_weights": weights,
        "training": training,
        "scenario": {
            "physics_hz": PHYSICS_HZ, "control_hz": CONTROL_HZ, "pose_hz": CONTROL_HZ // POSE_PERIOD,
            "duration_s": DURATION_STEPS / PHYSICS_HZ, "motor_tau_s": MOTOR_TAU,
            "torque_limits_nm": {"wheel": WHEEL_LIMIT, "tray": TORQUE_NM},
            "dry_mu": DRY_MU, "wet_mu": WET_MU,
            "wet_window_s": (WET_START / PHYSICS_HZ, WET_END / PHYSICS_HZ),
            "obstacle": {"release_s": RELEASE_STEP / PHYSICS_HZ, "position_m": OBSTACLE_POSITION,
                         "velocity_mps": OBSTACLE_VELOCITY},
            "push": {"window_s": (PUSH_START / PHYSICS_HZ, PUSH_END / PHYSICS_HZ),
                     "force_y_n": PUSH_FORCE},
        },
        "results": results,
    }
    _write_json(output / "metrics.json", summary)
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path, help="output directory outside the repository")
    parser.add_argument("--seeds", type=int, nargs="+", default=EVAL_SEEDS)
    parser.add_argument("--train-iterations", type=int, default=TRAIN_ITERATIONS)
    args = parser.parse_args(argv)
    if not mujoco_available():
        parser.exit(2, "Optional MuJoCo is missing. Install mujoco in an external virtual environment.\n")
    try:
        summary = run_evaluation(args.output, args.seeds, args.train_iterations)
    except ValueError as error:
        parser.error(str(error))
    for mode, episodes in summary["results"].items():
        roll = fmean(item["peak_roll_deg"] for item in episodes)
        path = fmean(item["path_rmse_m"] for item in episodes)
        print(f"{mode:5} mean peak roll {roll:.4f} deg | mean path RMSE {path:.4f} m")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
