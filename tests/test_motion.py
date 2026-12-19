"""Speed limits for the VR control loop. No headset or hardware required."""

import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from telerobot.config import load_config, load_robot
from telerobot.controller import SingleController, build_controller
from telerobot.server.websocket_server import WebSocketServer

EXAMPLES = Path(__file__).resolve().parents[1] / "examples" / "config"


class MotionTests(unittest.TestCase):
    def test_default_speeds_and_independent_overrides(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "config.yaml"
            for options, ee, joint in (
                ("", .20, 100),
                (", max_ee_speed_m_s: 0.04", .04, 100),
                (", max_joint_speed_deg_s: 30", .20, 30),
                (", use_degrees: false", None, None),
            ):
                with self.subTest(options=options):
                    path.write_text(f"arms:\n  right: {{type: so101, port: test{options}}}\n")
                    arm = load_config(path).arms["right"]
                    self.assertEqual(arm.max_ee_speed_m_s, ee)
                    self.assertEqual(arm.max_joint_speed_deg_s, joint)
                    self.assertEqual(arm.reset_joint_speed_deg_s, 150)

    def test_speed_config(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "config.yaml"
            for key in ("max_ee_speed_m_s", "max_joint_speed_deg_s", "reset_joint_speed_deg_s"):
                for value in ("0", "-1", "true", ".nan", ".inf", "null", "slow"):
                    with self.subTest(key=key, value=value):
                        path.write_text(f"sim: true\narms:\n  right: {{type: so101, {key}: {value}}}\n")
                        with self.assertRaisesRegex(ValueError, key):
                            load_config(path)
            path.write_text(
                "sim: true\narms:\n  right: {type: rebot, variant: rs, "
                "max_ee_speed_m_s: 0.02, max_joint_speed_deg_s: 10, reset_joint_speed_deg_s: 3}\n"
            )
            arm = load_config(path).arms["right"]
            self.assertEqual(arm.max_ee_speed_m_s, .02)
            self.assertEqual(arm.max_joint_speed_deg_s, 10)
            self.assertEqual(arm.reset_joint_speed_deg_s, 3)

    def test_distant_target_and_release(self):
        robot, cfg = load_robot(EXAMPLES / "rebot.yaml")
        for side, arm in cfg.arms.items():
            arm.max_ee_speed_m_s = .02 if side == "right" else .01
            arm.max_joint_speed_deg_s = 10
        controller = build_controller(robot, cfg)
        robot.reset()
        for side, arm in robot.arms.items():
            with self.subTest(side=side):
                processor = controller.processors[side]
                kin = controller.limiters[side].kinematics
                keys = [f"{name}.pos" for name in kin.joint_names]
                initial = robot.data.body(f"{side}_palm").xpos.copy()
                for tick in range(35):
                    # Jump on first grip, then reverse direction with a large roll.
                    vr = dict(enabled=True, pos=[0, .8, 0], rot=[0, 0, 0, 1], joystickX=0)
                    if tick >= 30:
                        vr.update(pos=[.6, -.5, .2], rot=[0, 0, .8, .6])
                    obs = arm.get_observation()
                    action = controller._process_action(processor, vr, obs, side)
                    q = np.array([obs[key] for key in keys])
                    goal = np.array([action[key] for key in keys])
                    self.assertLessEqual(np.max(abs(goal - q)), 10 / cfg.fps + 1e-9)
                    distance = np.linalg.norm(
                        kin.forward_kinematics(goal)[:3, 3] - kin.forward_kinematics(q)[:3, 3]
                    )
                    self.assertLessEqual(distance, cfg.arms[side].max_ee_speed_m_s / cfg.fps + 1e-9)
                    arm.send_action(action)
                    robot.step()
                    if tick == 29:
                        self.assertGreater(robot.data.body(f"{side}_palm").xpos[2], initial[2] + .002)

                obs = arm.get_observation()
                release = dict(enabled=False, pos=[0, 0, 0], rot=[0, 0, 0, 1], joystickX=.5)
                held = controller._process_action(processor, release, obs, side)
                self.assertEqual([held[k] for k in keys], [obs[k] for k in keys])
                self.assertEqual(held["gripper.pos"], 10)

    def test_hardware_reset_uses_feedback_and_does_not_bank_time(self):
        cfg = load_config(EXAMPLES / "single-arm.yaml")
        cfg.arms["right"].max_joint_speed_deg_s = 2
        cfg.arms["right"].reset_joint_speed_deg_s = 6
        names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
        obs = {f"{name}.pos": 0.0 for name in names}
        robot = SimpleNamespace(bus=SimpleNamespace(motors=names), get_observation=obs.copy, send_action=Mock())
        controller = SingleController(robot, cfg)
        controller.capture_initial_observations()
        obs["shoulder_pan.pos"] = 60
        obs["gripper.pos"] = 80
        controller.reset()
        robot.send_action.assert_not_called()
        vr = {"right": dict(enabled=False, pos=[0, 0, 0], rot=[0, 0, 0, 1], joystickX=-1)}
        with patch("telerobot.controller.motion.time.monotonic", side_effect=[1., 1.01, 15.]):
            for dt in (1 / cfg.fps, .01, 1 / cfg.fps):
                _, action = controller.process_vr_observation(vr)
                self.assertAlmostEqual(action["shoulder_pan.pos"], 60 - 6 * dt)
                self.assertEqual(action["gripper.pos"], 80)
        obs["shoulder_pan.pos"] = 0
        _, final = controller.process_vr_observation(vr)
        self.assertEqual(final["gripper.pos"], 80)
        self.assertFalse(controller.reset_targets)
        _, manual = controller.process_vr_observation(vr)
        self.assertEqual(manual["gripper.pos"], 60)

    def test_hardware_reset_without_vr_speed_limits(self):
        cfg = load_config(EXAMPLES / "single-arm.yaml")
        cfg.arms["right"].max_ee_speed_m_s = None
        cfg.arms["right"].max_joint_speed_deg_s = None
        names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
        obs = {f"{name}.pos": 0.0 for name in names}
        obs["main"] = np.zeros((8, 8, 3))
        robot = SimpleNamespace(bus=SimpleNamespace(motors=names), get_observation=obs.copy, send_action=Mock())
        controller = SingleController(robot, cfg)
        controller.capture_initial_observations()
        obs["wrist_roll.pos"] = -90
        controller.reset()
        robot.send_action.assert_not_called()
        _, action = controller.process_vr_observation({"right": {"enabled": False}})
        self.assertNotIn("main", action)
        self.assertAlmostEqual(action["wrist_roll.pos"], -90 + 150 / cfg.fps)
        robot.send_action.assert_called_once_with(action)

    def test_reset_respects_each_arm_and_ignores_mid_return_grip(self):
        robot, cfg = load_robot(EXAMPLES / "rebot.yaml")
        cfg.arms["right"].reset_joint_speed_deg_s = 3
        cfg.arms["left"].max_ee_speed_m_s = .002
        controller = build_controller(robot, cfg)
        for arm in robot.arms.values():
            arm.send_action({"joint1.pos": 40})
        for _ in range(60):
            robot.step()
        controller.reset()
        vr = {side: dict(enabled=False, pos=[0, 0, 0], rot=[0, 0, 0, 1], joystickX=0) for side in cfg.arms}
        with patch.object(robot, "get_observation", robot.joint_observation):
            obs, action = controller.process_vr_observation(vr)
            self.assertAlmostEqual(obs["right_joint1.pos"] - action["right_joint1.pos"], 3 / cfg.fps)
            limiter = controller.limiters["left"]
            start = limiter.kinematics.forward_kinematics([obs["left_" + k] for k in limiter.keys])
            end = limiter.kinematics.forward_kinematics([action["left_" + k] for k in limiter.keys])
            distance = np.linalg.norm(end[:3, 3] - start[:3, 3])
            self.assertGreater(distance, 0)
            self.assertLessEqual(distance, .002 / cfg.fps)
            for enabled in (True, False):
                robot.step()
                vr["right"].update(enabled=enabled, joystickX=1)
                obs, action = controller.process_vr_observation(vr)
                self.assertEqual(set(controller.reset_targets), {"left", "right"})
                self.assertAlmostEqual(obs["right_joint1.pos"] - action["right_joint1.pos"], 3 / cfg.fps)
                self.assertEqual(action["right_gripper.pos"], 0)

    def test_expired_input_is_not_replayed(self):
        server = WebSocketServer(use_ssl=False)
        server._latest = (10., {"right": {"enabled": True}})
        with patch("telerobot.server.websocket_server.time.monotonic", side_effect=[10.01, 10.5]):
            self.assertIsNotNone(server.last_observation)
            self.assertIsNone(server.last_observation)
