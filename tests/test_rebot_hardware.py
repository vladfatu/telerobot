"""Exercise LeRobot's B601 followers without opening a motor bus."""

import math
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock, patch

import yaml
from lerobot.robots.bi_rebot_b601_follower import BiRebotB601Follower
from lerobot.robots.rebot_b601_follower import RebotB601Follower

from telerobot.config import load_config, load_robot
from telerobot.controller import build_controller

EXAMPLE = Path(__file__).resolve().parents[1] / "examples/config/rebot-real.yaml"
DRIVER = "lerobot.robots.rebot_b601_follower.rebot_b601_follower"


def motor(*args):
    return Mock(get_state=Mock(return_value=SimpleNamespace(pos=0.0, vel=0.0)))


def hand(enabled=False, height=0.0, stick=0.0):
    return dict(enabled=enabled, pos=[0, height, 0], rot=[0, 0, 0, 1], joystickX=stick)


class RebotHardwareTests(unittest.TestCase):
    def setUp(self):
        tmp = self.enterContext(TemporaryDirectory())
        self.path = Path(tmp) / "robot.yaml"
        self.config = yaml.safe_load(EXAMPLE.read_text())
        self.bridge = self.enterContext(patch(f"{DRIVER}.MotorBridgeController"))
        self.bridge.return_value.add_robstride_motor.side_effect = motor
        self.bridge.from_dm_serial.return_value.add_damiao_motor.side_effect = motor

    def connect(self):
        self.path.write_text(yaml.safe_dump(self.config))
        robot, cfg = load_robot(self.path)
        controller = build_controller(robot, cfg)
        self.bridge.assert_not_called()
        self.bridge.from_dm_serial.assert_not_called()
        robot.connect(calibrate=False)
        self.addCleanup(robot.disconnect)
        controller.capture_initial_observations()
        return robot, controller

    def test_rs_lift_under_gravity(self):
        """Drive MuJoCo through the real follower's MIT commands, without sim gravity support."""
        from telerobot.simulation.robot import SimRobot

        self.config["arms"]["right"].update(max_joint_speed_deg_s=50, max_ee_speed_m_s=1.5)
        robot, controller = self.connect()
        sim = SimRobot(controller.cfg)
        sim.model.body_gravcomp[:] = 0
        sim.reset()

        def wire_joint(name, motor):
            joint = sim.data.joint(name)
            actuator = sim.model.actuator(name)

            def send(pos, vel, kp, kd, tau):
                # Equivalent position-servo force is kp * (pos - q) - kd * dq + tau.
                self.assertEqual(vel, 0)
                actuator.gainprm[0] = kp
                actuator.biasprm[1:3] = -kp, -kd
                sim.data.actuator(name).ctrl[0] = pos + tau / kp

            motor.send_mit.side_effect = send
            motor.get_state.side_effect = lambda: SimpleNamespace(pos=joint.qpos[0], vel=joint.qvel[0])

        for i, name in enumerate(robot.motor_names[:-1], start=1):
            wire_joint(f"right_joint{i}", robot.motors[name])
        start = sim.data.body("right_palm").xpos.copy()
        with patch("telerobot.controller.motion.time.monotonic") as clock:
            for tick in range(75):
                clock.return_value = tick / 30
                obs, action = controller.process_vr_observation({"right": hand(True, .10)})
                for key in action:
                    self.assertLessEqual(abs(action[key] - obs[key]), 50 / 30 + 1e-6)
                sim.step()
        delta = sim.data.body("right_palm").xpos - start
        self.assertAlmostEqual(delta[2], .08, delta=.002)
        self.assertAlmostEqual(delta[0], 0, delta=.002)
        self.assertLess(obs["shoulder_lift.pos"], -10)
        self.assertLess(obs["elbow_flex.pos"], -15)
        self.assertGreater(obs["wrist_flex.pos"], 3)

    def test_stalled_elbow_does_not_accumulate_commands_or_freeze_other_joints(self):
        self.config["arms"]["right"].update(max_joint_speed_deg_s=10, max_ee_speed_m_s=1.5)
        robot, controller = self.connect()
        vr = {"right": hand(True, .10)}
        shoulder = robot.motors["shoulder_lift"].get_state.return_value
        with patch("telerobot.controller.motion.time.monotonic") as clock:
            for tick in range(20):
                clock.return_value = tick / 30
                obs, action = controller.process_vr_observation(vr)
                for key in action:
                    self.assertLessEqual(abs(action[key] - obs[key]), 10 / 30 + 1e-8)
                self.assertLess(action["shoulder_lift.pos"], obs["shoulder_lift.pos"])
                # Only the shoulder follows its target. The elbow stays at zero.
                shoulder.pos = -math.radians(action["shoulder_lift.pos"])
        self.assertAlmostEqual(action["elbow_flex.pos"], -10 / 30)
        _, held = controller.process_vr_observation({"right": hand()})
        self.assertEqual(held, action)
        self.assertGreater(robot.motors["elbow_flex"].send_mit.call_args.args[-1], 0)

    def test_gravity_is_opt_in(self):
        del self.config["arms"]["right"]["gravity_compensation"]
        robot, controller = self.connect()
        controller.hold()
        self.assertEqual(robot.motors["elbow_flex"].send_mit.call_args.args[-1], 0)

    def test_rs_example_and_reset(self):
        # Allow a full 60°/s reset step without hitting the Cartesian cap.
        self.config["arms"]["right"]["max_ee_speed_m_s"] = 1.5
        robot, controller = self.connect()
        self.assertIsInstance(robot, RebotB601Follower)
        self.assertEqual(robot.id, "rebot_b601_right")
        self.bridge.assert_called_once_with(channel="can0")
        controller.hold()
        motor = robot.motors["shoulder_lift"]
        self.assertEqual(motor.send_mit.call_args.args[0], 0)
        motor.get_state.return_value.pos = math.radians(30)
        controller.cfg.arms["right"].reset_joint_speed_deg_s = 60
        controller.reset()
        obs, action = controller.process_vr_observation({"right": hand(True, .3, 1)})
        self.assertAlmostEqual(obs["shoulder_lift.pos"], -30)
        self.assertAlmostEqual(action["shoulder_lift.pos"], -28)
        self.assertAlmostEqual(motor.send_mit.call_args.args[0], math.radians(28))
        self.assertEqual(action["gripper.pos"], 0)
        motor.get_state.return_value.pos = 0
        controller.process_vr_observation({"right": hand(True, .3, 1)})
        self.assertFalse(controller.reset_targets)
        _, action = controller.process_vr_observation({"right": hand(True, .3, 1)})
        self.assertAlmostEqual(action["gripper.pos"], -2.7)
        self.assertGreater(robot.motors["gripper"].send_mit.call_args.args[-1], 0)
        self.assertEqual(action["shoulder_lift.pos"], 0)

    def test_reset_unlocks_gripper_with_residual_joint_error(self):
        robot, controller = self.connect()
        elbow = robot.motors["elbow_flex"].get_state.return_value
        vr = {"right": hand(True, .3, 1)}
        controller.reset()
        with patch("telerobot.controller.motion.time.monotonic") as clock:
            # At 10°/s the per-tick command can't cover even this small offset.
            for tick in range(16):
                clock.return_value = tick / 30
                elbow.pos = math.radians(.8 if tick % 2 else .65)
                obs, action = controller.process_vr_observation(vr)
                self.assertAlmostEqual(action["elbow_flex.pos"] - obs["elbow_flex.pos"], 10 / 30)
                self.assertEqual(action["gripper.pos"], 0)
                if not controller.reset_targets:
                    break
            self.assertFalse(controller.reset_targets)
            self.assertGreaterEqual(tick, 7)
            _, manual = controller.process_vr_observation(vr)
            self.assertAlmostEqual(manual["gripper.pos"], -2.7)
            self.assertEqual(manual["elbow_flex.pos"], action["elbow_flex.pos"])

    def test_reset_waits_for_both_arms_to_stay_near_home(self):
        self.config["arms"]["left"] = dict(self.config["arms"]["right"], variant="dm", port="/dev/ttyACM0")
        robot, controller = self.connect()
        wrist = robot.left_arm.motors["wrist_flex"].get_state.return_value
        vr = {side: hand(stick=1) for side in ("left", "right")}
        controller.reset()
        with patch("telerobot.controller.motion.time.monotonic") as clock:
            for tick, angle in enumerate([.7] * 6 + [5] * 30 + [.7] * 6):
                clock.return_value = tick / 30
                wrist.pos = math.radians(angle)
                _, action = controller.process_vr_observation(vr)
                self.assertEqual(set(controller.reset_targets), {"left"})
                for side in vr:
                    self.assertEqual(action[f"{side}_gripper.pos"], 0)
            for tick in range(42, 52):
                clock.return_value = tick / 30
                _, action = controller.process_vr_observation(vr)
            self.assertFalse(controller.reset_targets)
            for side in vr:
                self.assertAlmostEqual(action[f"{side}_gripper.pos"], -2.7)

    def test_bimanual_directions_and_hold(self):
        self.config["arms"]["left"] = dict(self.config["arms"]["right"], variant="dm", port="/dev/ttyACM0")
        robot, controller = self.connect()
        self.assertIsInstance(robot, BiRebotB601Follower)
        self.assertEqual(robot.left_arm.id, "rebot_b601_left")
        self.assertEqual(robot.right_arm.id, "rebot_b601_right")
        self.bridge.from_dm_serial.assert_called_once_with(serial_port="/dev/ttyACM0", baud=921600)
        self.bridge.assert_called_once_with(channel="can0")
        vr = {side: hand(True, .05, 1) for side in ("left", "right")}
        obs, action = controller.process_vr_observation(vr)
        self.assertEqual(set(obs), set(robot.observation_features))
        self.assertEqual(set(action), set(robot.action_features))
        for side, sign in (("left", 1), ("right", -1)):
            arm = getattr(robot, f"{side}_arm")
            self.assertEqual(controller.cfg.arms[side].max_ee_speed_m_s, .20)
            self.assertEqual(controller.cfg.arms[side].max_joint_speed_deg_s, 100)
            self.assertAlmostEqual(action[f"{side}_gripper.pos"], -2.7)
            self.assertLess(action[f"{side}_shoulder_lift.pos"], 0)
            elbow_torque = arm.motors["elbow_flex"].send_mit.call_args.args[-1]
            self.assertLess(elbow_torque * sign, 0)
            for name in arm.motor_names[:-1]:
                goal = action[f"{side}_{name}.pos"]
                self.assertLessEqual(abs(goal), 100 / 30 + 1e-8)
                raw = arm.motors[name].send_mit.call_args.args[0]
                self.assertAlmostEqual(raw, sign * math.radians(goal))
        force_pos = robot.left_arm.motors["gripper"].send_force_pos
        self.assertAlmostEqual(force_pos.call_args.args[0], math.radians(-2.7))
        # Static feedback simulates a load. Holding preserves the last sent targets.
        _, held = controller.process_vr_observation({"right": hand(), "left": hand()})
        self.assertEqual(held, action)
        controller.hold()
        self.assertAlmostEqual(force_pos.call_args.args[0], math.radians(-2.7))

    def test_dm_native_can_and_clipping(self):
        self.config["arms"]["right"].update(variant="dm", can_adapter="socketcan", port="can1")
        self.bridge.return_value.add_damiao_motor.side_effect = motor
        robot, controller = self.connect()
        self.bridge.assert_called_once_with(channel="can1")
        robot.motors["gripper"].get_state.return_value.pos = math.radians(-269)
        _, action = controller.process_vr_observation({"right": hand(stick=1)})
        self.assertEqual(action["gripper.pos"], -270)
        _, action = controller.process_vr_observation({"right": hand(stick=-1)})
        self.assertAlmostEqual(action["gripper.pos"], -266.3)

    def test_startup_rejects_bad_feedback_before_holding(self):
        robot, controller = self.connect()
        shoulder = robot.motors["shoulder_lift"]
        for angle in (-30, math.nan):
            shoulder.get_state.return_value.pos = math.radians(angle)
            with self.assertRaisesRegex(ValueError, "shoulder_lift"):
                controller.capture_initial_observations()
            shoulder.send_mit.assert_not_called()

    def test_invalid_hardware(self):
        for params, error in [
            ({"use_degrees": False}, "use_degrees"),
            ({"gravity_compensation": "false"}, "gravity_compensation"),
            ({"can_adapter": "damiao"}, "socketcan"),
            ({"port": ""}, "port"),
        ]:
            with self.subTest(params=params):
                arm = dict(self.config["arms"]["right"], **params)
                self.path.write_text(yaml.safe_dump({"arms": {"right": arm}}))
                with self.assertRaisesRegex(ValueError, error):
                    load_config(self.path)
        self.config["arms"]["left"] = dict(self.config["arms"]["right"])
        self.path.write_text(yaml.safe_dump(self.config))
        with self.assertRaisesRegex(ValueError, "separate"):
            load_config(self.path)
