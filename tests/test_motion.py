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
    def test_speed_config(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "config.yaml"
            for key in ("max_ee_speed_m_s", "max_joint_speed_deg_s"):
                for value in ("0", "-1", "true", ".nan", ".inf", "null", "slow"):
                    with self.subTest(key=key, value=value):
                        path.write_text(f"sim: true\narms:\n  right: {{type: so101, {key}: {value}}}\n")
                        with self.assertRaisesRegex(ValueError, key):
                            load_config(path)
            path.write_text(
                "sim: true\narms:\n  right: {type: rebot, variant: rs, "
                "max_ee_speed_m_s: 0.02, max_joint_speed_deg_s: 10}\n"
            )
            arm = load_config(path).arms["right"]
            self.assertEqual(arm.max_ee_speed_m_s, .02)
            self.assertEqual(arm.max_joint_speed_deg_s, 10)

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
        cfg.arms["right"].max_joint_speed_deg_s = 6
        names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
        obs = {f"{name}.pos": 0.0 for name in names}
        robot = SimpleNamespace(bus=SimpleNamespace(motors=names), get_observation=obs.copy, send_action=Mock())
        controller = SingleController(robot, cfg)
        controller.capture_initial_observations()
        obs["shoulder_pan.pos"] = 60
        obs["gripper.pos"] = 80
        controller.reset()
        robot.send_action.assert_not_called()
        vr = {"right": dict(enabled=False, pos=[0, 0, 0], rot=[0, 0, 0, 1], joystickX=0)}
        with patch("telerobot.controller.motion.time.monotonic", side_effect=[1., 1.01, 15.]):
            for step in (6 / cfg.fps, .06, 6 / cfg.fps):
                _, action = controller.process_vr_observation(vr)
                self.assertAlmostEqual(action["shoulder_pan.pos"], 60 - step)
                self.assertEqual(action["gripper.pos"], 60)

    def test_expired_input_is_not_replayed(self):
        server = WebSocketServer(use_ssl=False)
        server._latest = (10., {"right": {"enabled": True}})
        with patch("telerobot.server.websocket_server.time.monotonic", side_effect=[10.01, 10.5]):
            self.assertIsNotNone(server.last_observation)
            self.assertIsNone(server.last_observation)
