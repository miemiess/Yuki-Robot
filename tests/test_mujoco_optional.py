"""Standard-library contracts and, when installed, real MuJoCo acceptance."""

import json
import math
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from planner.hosmc_controller import TrayController
from simulation.mujoco import run_physics_eval as evaluation
from simulation.mujoco.policy import INITIAL_WEIGHTS
from simulation.mujoco.trajectory import Pose, State, export_trajectory


def fixture_state(index, degrees=0.0, *, released=False):
    half = math.radians(degrees) / 2
    quaternion = (math.cos(half), 0.0, 0.0, math.sin(half))
    if index % 2:
        quaternion = tuple(-value for value in quaternion)
    fixture = Pose((float(index), 0.0, 0.0), quaternion)
    obstacle = Pose((2.0 if released else -1.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
    return State(fixture, fixture, index / 500, (6.2 + index / 10, -6.2 - index / 10),
                 obstacle, released)


class TestOptionalContracts(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = ET.parse(evaluation.MODEL).getroot()

    def test_model_structure_and_si_inertias(self):
        self.assertEqual(self.model.tag, "mujoco")
        self.assertEqual(self.model.find("compiler").get("angle"), "radian")
        self.assertEqual(float(self.model.find("option").get("timestep")), 0.002)
        self.assertEqual(self.model.find("option").get("gravity"), "0 0 -9.81")
        for name in ("chassis", "left_wheel", "right_wheel", "tray", "aisle_obstacle"):
            with self.subTest(body=name):
                inertia = self.model.find(f".//body[@name='{name}']/inertial")
                self.assertGreater(float(inertia.get("mass")), 0)
                axes = sorted(map(float, inertia.get("diaginertia").split()))
                self.assertGreater(axes[0], 0)
                self.assertGreater(axes[0] + axes[1], axes[2])
        self.assertIsNotNone(self.model.find(".//body[@name='aisle_obstacle']/freejoint"))
        self.assertEqual(self.model.find(".//joint[@name='tray_roll']").get("axis"), "1 0 0")

    def test_explicit_contacts_sensors_and_torque_bounds(self):
        for side in ("left", "right"):
            pair = self.model.find(f"./contact/pair[@name='{side}_floor']")
            self.assertEqual({pair.get("geom1"), pair.get("geom2")}, {f"{side}_tire", "floor"})
            self.assertEqual(pair.get("condim"), "3")
            self.assertEqual(list(map(float, pair.get("friction").split()[:2])), [0.65, 0.65])
            self.assertIsNotNone(self.model.find(f"./sensor/jointpos[@name='{side}_encoder']"))
            self.assertIsNotNone(self.model.find(f"./sensor/jointvel[@name='{side}_encoder_rate']"))
        for part in ("base", "tray"):
            self.assertIsNotNone(self.model.find(f"./sensor/gyro[@name='{part}_gyro']"))
            self.assertIsNotNone(self.model.find(f"./sensor/accelerometer[@name='{part}_accel']"))
        for name, limit in (("left_drive", 6), ("right_drive", 6), ("tray_drive", 1.2)):
            motor = self.model.find(f"./actuator/motor[@name='{name}']")
            for attribute in ("ctrlrange", "forcerange"):
                self.assertEqual(list(map(float, motor.get(attribute).split())), [-limit, limit])

    def test_standard_library_cli_and_planner_contract(self):
        self.assertIs(evaluation.TrayController, TrayController)
        self.assertEqual(evaluation.MODES, ("PID", "SMC", "HOSMC", "RL"))
        self.assertFalse(evaluation.MODEL.with_name("__init__.py").exists())
        direct = evaluation.MODEL.with_name("run_physics_eval.py")
        for entry in (("-m", "simulation.mujoco.run_physics_eval"), (str(direct),)):
            cli = subprocess.run([sys.executable, "-B", *entry, "--help"], cwd=evaluation.ROOT,
                                 capture_output=True, text=True, check=True)
            self.assertIn("--output", cli.stdout)
            self.assertIn("--train-iterations", cli.stdout)
        sentinel = ("import sys; sys.path.insert(0, 'simulation'); import mujoco; "
                    "from simulation.mujoco.run_physics_eval import mujoco_available; "
                    "assert mujoco.__spec__.origin is None and not mujoco_available()")
        subprocess.run([sys.executable, "-I", "-S", "-B", "-c",
                        "import sys; sys.path.append('.'); " + sentinel],
                       cwd=evaluation.ROOT, check=True)

    def test_noise_schedule_and_domain_randomization(self):
        a = evaluation.make_scenario(41)
        b = evaluation.make_scenario(73)
        self.assertEqual(a, evaluation.make_scenario(41))
        self.assertNotEqual(a.noise, b.noise)
        self.assertNotEqual(a.fingerprint, b.fingerprint)
        self.assertEqual(len(a.noise), 601)
        self.assertEqual([a.friction(i) for i in (849, 850, 2099, 2100)], [0.65, 0.25, 0.25, 0.65])
        train = [evaluation.make_scenario(seed, training=True) for seed in range(1000, 1006)]
        self.assertTrue(set(evaluation.EVAL_SEEDS).isdisjoint(item.seed for item in train))
        self.assertEqual(len({item.motor_tau for item in train}), len(train))
        for item in train:
            self.assertTrue(0.20 <= item.wet_mu <= item.dry_mu <= 0.80)
            self.assertTrue(0.85 <= item.mass_scale <= 1.15)
            self.assertTrue(0.80 <= item.height_scale <= 1.20)
            self.assertTrue(0.008 <= item.motor_tau <= 0.020)

    def test_trajectory_short_arc_unwrapped_angles_and_release(self):
        # Frame 1 is 1/3 of the way from tick 8 to 9. Source quaternion signs
        # differ and the rotating wheel has already crossed one full turn.
        states = [fixture_state(i, 170 if i <= 8 else 190, released=i >= 9) for i in range(26)]
        result = json.loads(json.dumps(export_trajectory(states, "PID", 41), allow_nan=False))
        self.assertEqual(result["schema"], "yuki.mujoco.trajectory.v1")
        self.assertEqual(result["units"], {"time": "s", "position": "m", "angle": "rad"})
        self.assertEqual(result["fps"], 60)
        self.assertEqual(result["physics_hz"], 500)
        self.assertEqual(len(result["frames"]), 4)
        frame = result["frames"][1]
        self.assertEqual(frame["time_s"], 1 / 60)
        self.assertAlmostEqual(frame["chassis"]["position_m"][0], 8 + 1 / 3)
        expected_half = math.radians(170 + 20 / 3) / 2
        self.assertAlmostEqual(frame["chassis"]["quaternion_wxyz"][0], math.cos(expected_half))
        self.assertAlmostEqual(frame["chassis"]["quaternion_wxyz"][3], math.sin(expected_half))
        self.assertAlmostEqual(frame["wheel_angles_rad"]["left"], 6.2 + (8 + 1 / 3) / 10)
        self.assertAlmostEqual(frame["wheel_angles_rad"]["right"], -frame["wheel_angles_rad"]["left"])
        self.assertFalse(frame["obstacle"]["released"])
        self.assertEqual(frame["obstacle"]["position_m"][0], -1.0)
        self.assertTrue(result["frames"][2]["obstacle"]["released"])
        self.assertEqual(result["frames"][2]["obstacle"]["position_m"][0], 2.0)

    def test_trajectory_clock_has_no_accumulated_drift(self):
        result = export_trajectory([fixture_state(0)] * 60_001, "SMC", 73)
        frames = result["frames"]
        self.assertEqual(len(frames), 7201)
        self.assertEqual(frames[-1]["time_s"], 120)
        self.assertTrue(all(frame["time_s"] == i / 60 and frame["frame"] == i
                            for i, frame in enumerate(frames)))
        partial = export_trajectory([fixture_state(i) for i in range(25)], "SMC", 73)
        self.assertEqual(len(partial["frames"]), 3)
        with self.assertRaises(ValueError):
            export_trajectory([], "SMC", 73)


@unittest.skipUnless(evaluation.mujoco_available(), "optional official MuJoCo package is absent")
class TestRealMuJoCo(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scenario = evaluation.make_scenario(41)
        cls.weights, cls.training = evaluation.train_policy(1)
        cls.episodes = {mode: evaluation.run_episode(mode, cls.scenario, weights=cls.weights, record=True)
                        for mode in evaluation.MODES}

    def test_loaded_contacts_switch_and_restore_both_slide_axes(self):
        plant = evaluation.Plant(self.scenario)
        self.assertNotIn(evaluation.MODEL.parent, Path(plant.mj.__file__).resolve().parents)
        probes = {50: 0.65, 849: 0.65, 850: 0.25, 1500: 0.25, 2099: 0.25, 2100: 0.65}
        for i in range(max(probes) + 1):
            plant.prepare(i)
            plant.advance((0, 0, 0))
            if i not in probes:
                continue
            loaded = set()
            for j in range(plant.data.ncon):
                contact = plant.data.contact[j]
                a, b = contact.geom
                if plant.floor not in (a, b):
                    continue
                wheel = b if a == plant.floor else a
                if wheel not in plant.tires:
                    continue
                self.assertEqual(contact.dim, 3)
                self.assertEqual(tuple(contact.friction[:2]), (probes[i],) * 2)
                plant.mj.mj_contactForce(plant.model, plant.data, j, plant.scratch)
                if plant.scratch[0] > 1:
                    loaded.add(wheel)
            self.assertEqual(loaded, set(plant.tires))

    def test_rigid_body_forces_and_actuator_lag(self):
        plant = evaluation.Plant(self.scenario)
        opposed = evaluation.Plant(self.scenario)
        for step in range(75):
            for model, sign in ((plant, 1), (opposed, -1)):
                model.prepare(step)
                model.advance((100, 100, sign * 100))
                fraction = 1 - math.exp(-(step + 1) * 0.002 / 0.012)
                for actual, limit in zip(model.data.actuator_force, (6, 6, sign * 1.2)):
                    self.assertAlmostEqual(actual, fraction * limit, places=12)
        for model in (plant, opposed):
            model.prepare(75)
            self.assertAlmostEqual(model.data.time, 75 / 500, places=12)
        positive, negative = plant.snapshot(75), opposed.snapshot(75)
        self.assertGreater(positive.chassis.position_m[0], 0.02)
        self.assertGreater(positive.wheel_angles_rad[0], 0.2)
        self.assertGreater(positive.tray_roll_rad, 0.03)
        self.assertLess(negative.tray_roll_rad, -0.03)

    def test_live_imu_encoders_and_pose_measurement_cadence(self):
        plant = evaluation.Plant(self.scenario)
        observed = {}
        for step in range(101):
            plant.prepare(step)
            if step % 5 == 0:
                tick = step // 5
                observed[tick] = plant.observe(tick)
            plant.advance((1, 1, 0.25))
        self.assertEqual([tick for tick, row in observed.items() if row.pose is not None], [0, 20])
        sample = observed[20]
        self.assertGreater(sample.wheel_angles[0], 0.1)
        self.assertGreater(sample.wheel_rates[0], 0.1)
        self.assertNotAlmostEqual(observed[0].tray_rate, sample.tray_rate)
        self.assertNotAlmostEqual(observed[0].base_accel[0], sample.base_accel[0])
        self.assertGreater(abs(sample.tray_accel[2]), 1.0)
        raw_rate = plant.data.sensordata[plant.sensors["left_encoder_rate"]][0]
        self.assertAlmostEqual(sample.wheel_rates[0] - raw_rate, self.scenario.noise[20].wheel_rates[0])

    def test_obstacle_is_dynamic_and_collides_with_vehicle(self):
        episode = self.episodes["HOSMC"]
        release = evaluation.RELEASE_STEP
        self.assertFalse(episode.states[release - 1].obstacle_released)
        self.assertTrue(episode.states[release].obstacle_released)
        self.assertEqual(episode.states[release].obstacle.position_m, evaluation.OBSTACLE_POSITION)
        self.assertGreater(episode.states[release + 50].obstacle.position_m[1],
                           evaluation.OBSTACLE_POSITION[1] + 0.12)
        self.assertGreater(episode.metrics["obstacle_impulse_ns"], 0.1)
        self.assertNotEqual(episode.states[release].obstacle.quaternion_wxyz,
                            episode.states[-1].obstacle.quaternion_wxyz)

    def test_four_controllers_share_exogenous_inputs_and_limits(self):
        peaks = set()
        for mode, episode in self.episodes.items():
            with self.subTest(mode=mode):
                metric = episode.metrics
                self.assertEqual(metric["seed"], self.scenario.seed)
                self.assertEqual(metric["scenario_sha256"], self.scenario.fingerprint)
                self.assertEqual(episode.states[0], self.episodes["PID"].states[0])
                self.assertEqual(len(episode.states), 3001)
                self.assertEqual(episode.states[evaluation.RELEASE_STEP].obstacle,
                                 self.episodes["PID"].states[evaluation.RELEASE_STEP].obstacle)
                self.assertGreater(metric["slip_rms_mps"], 0)
                self.assertGreater(metric["path_rmse_m"], 0)
                self.assertGreater(metric["tray_torque_tv_nm"], 0)
                self.assertTrue(0 < metric["max_wheel_torque_nm"] <= evaluation.WHEEL_LIMIT)
                self.assertTrue(0 < metric["max_tray_torque_nm"] <= evaluation.TORQUE_NM)
                self.assertEqual(metric["wheel_floor_friction"],
                                 {wheel: {"dry": [(0.65, 0.65)], "wet": [(0.25, 0.25)]}
                                  for wheel in ("left", "right")})
                peaks.add(metric["peak_roll_deg"])
        self.assertEqual(len(peaks), 4)

    def test_training_updates_and_replay_are_reproducible(self):
        self.assertNotEqual(self.weights, INITIAL_WEIGHTS)
        self.assertEqual((self.weights, self.training), evaluation.train_policy(1))
        self.assertTrue(set(self.training[0]["seeds"]).isdisjoint(evaluation.EVAL_SEEDS))
        replay = evaluation.run_episode("RL", evaluation.make_scenario(41),
                                        weights=self.weights, record=True)
        self.assertEqual(replay, self.episodes["RL"])

    def test_visual_frames_match_physics_brackets(self):
        states = self.episodes["HOSMC"].states
        frames = export_trajectory(states, "HOSMC", 41)["frames"]
        self.assertEqual(len(frames), 361)
        self.assertEqual(frames[-1]["time_s"], 6.0)
        self.assertGreater(frames[-1]["wheel_angles_rad"]["left"], math.tau)
        for i, frame in enumerate(frames):
            self.assertEqual(frame["time_s"], i / 60)
            if i:
                self.assertLess(abs(frame["wheel_angles_rad"]["left"]
                                    - frames[i - 1]["wheel_angles_rad"]["left"]), 0.40)
            step = min(int(i * 25 / 3), len(states) - 2)
            fraction = i * 25 / 3 - step
            for body in ("chassis", "tray", "obstacle"):
                first, second = (getattr(states[j], body) for j in (step, step + 1))
                if body == "obstacle" and step < evaluation.RELEASE_STEP <= step + 1:
                    second = first
                for got, a, b in zip(frame[body]["position_m"], first.position_m, second.position_m):
                    self.assertAlmostEqual(got, (1 - fraction) * a + fraction * b, places=11)
                self.assertAlmostEqual(math.hypot(*frame[body]["quaternion_wxyz"]), 1.0, places=13)
        self.assertFalse(frames[155]["obstacle"]["released"])
        self.assertTrue(frames[156]["obstacle"]["released"])


if __name__ == "__main__":
    unittest.main()
