"""Small headless checks for the reBot VR simulation."""

import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
from lerobot.utils.rotation import Rotation

from telerobot.config import load_config, load_robot
from telerobot.controller import build_controller
from telerobot.simulation.robot import SimRobot

EXAMPLES = Path(__file__).resolve().parents[1] / "examples" / "config"


class RebotTests(unittest.TestCase):
    def test_config_validation(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "config.yaml"
            for sim, options, error in (
                ("false", "variant: rs", "port"),
                ("true", "variant: unknown", "variant"),
                ("true", "variant: rs, gripper: unknown", "gripper"),
            ):
                with self.subTest(options=options):
                    path.write_text(f"sim: {sim}\narms:\n  right: {{type: rebot, {options}}}\n")
                    with self.assertRaisesRegex(ValueError, error):
                        load_config(path)

    def test_dual_arm_vr_and_reset(self):
        robot, cfg = load_robot(EXAMPLES / "rebot.yaml")
        # Isolate the reset joint cap from the shared Cartesian cap.
        cfg.arms["left"].max_joint_speed_deg_s = 40
        cfg.arms["left"].max_ee_speed_m_s = 1.5
        controller = build_controller(robot, cfg)
        start = robot.joint_observation()
        robot.reset()
        for side in cfg.arms:
            shoulder = robot.data.joint(f"{side}_joint2").xanchor
            elbow = robot.data.joint(f"{side}_joint3").xanchor
            wrist = robot.data.joint(f"{side}_joint4").xanchor
            self.assertLess(elbow[0], shoulder[0] - .2)
            self.assertAlmostEqual(elbow[2], shoulder[2], delta=.001)
            self.assertAlmostEqual(wrist[0], shoulder[0], delta=.025)
            self.assertGreater(wrist[2], shoulder[2])
            forward = robot.data.body(f"{side}_palm").xmat.reshape(3, 3)[:, 0]
            np.testing.assert_allclose(forward, [1, 0, 0], atol=1e-4)

        initial_z = robot.data.body("right_palm").xpos[2]
        vr = {
            side: dict(enabled=True, pos=[0, .04, 0], rot=[0, 0, 0, 1], joystickX=.2)
            for side in cfg.arms
        }
        with patch.object(robot, "get_observation", robot.joint_observation):
            for _ in range(20):
                _, action = controller.process_vr_observation(vr)
                robot.step()
        self.assertEqual(set(action), set(robot.action_features))
        self.assertGreater(robot.data.body("right_palm").xpos[2], initial_z + .02)
        for side in cfg.arms:
            self.assertAlmostEqual(robot.arms[side].gripper_target, 80)
            self.assertAlmostEqual(robot.data.joint(f"{side}_gripper_mirror").qpos[0], .04, delta=.002)
        before_reset = robot.joint_observation()
        block = robot.data.joint("blue_block")
        block.qpos[0] += .1
        block.qvel[0] = 1
        controller.reset()
        self.assertEqual(robot.joint_observation(), before_reset)
        self.assertAlmostEqual(block.qpos[0], .26)
        np.testing.assert_array_equal(block.qvel, 0)

        # Hold both grips and push both sticks through the entire return.
        for hand in vr.values():
            hand["joystickX"] = -1
        largest_left_step = 0
        with patch.object(robot, "get_observation", robot.joint_observation):
            for tick in range(500):
                obs, action = controller.process_vr_observation(vr)
                for key, value in action.items():
                    if key.endswith("gripper.pos"):
                        self.assertAlmostEqual(value, 80)
                    else:
                        step = abs(value - obs[key])
                        self.assertLessEqual(step, 150 / cfg.fps + 1e-8)
                        if key.startswith("left_"):
                            largest_left_step = max(largest_left_step, step)
                robot.step()
                if not controller.reset_targets:
                    break
            # Sticks work immediately, but the old grip displacement must not
            # move the arms away from home until the next grab.
            _, manual = controller.process_vr_observation(vr)
            for side in cfg.arms:
                self.assertAlmostEqual(manual[f"{side}_gripper.pos"], 60)
                self.assertTrue(vr[side]["enabled"])
            for key, value in manual.items():
                if not key.endswith("gripper.pos"):
                    self.assertAlmostEqual(value, start[key], delta=.01)
        self.assertGreater(tick, 1)
        self.assertAlmostEqual(largest_left_step, 150 / cfg.fps)
        self.assertFalse(controller.reset_targets)
        for key, value in robot.joint_observation().items():
            if not key.endswith("gripper.pos"):
                self.assertAlmostEqual(value, start[key], delta=.01)

        with patch.object(robot, "get_observation", robot.joint_observation):
            vr["right"]["enabled"] = False
            controller.process_vr_observation(vr)
            vr["right"]["enabled"] = True
            for _ in range(20):
                controller.process_vr_observation(vr)
                robot.step()
        self.assertGreater(robot.data.body("right_palm").xpos[2], initial_z + .02)

    def test_wrist_rotation_axes(self):
        robot, cfg = load_robot(EXAMPLES / "rebot.yaml")
        controller = build_controller(robot, cfg)
        # Move off the folded joint limits while keeping each palm facing forward.
        for side, arm in robot.arms.items():
            angle = 60 if cfg.arms[side].variant == "rs" else -60
            arm.send_action({"joint2.pos": angle, "joint3.pos": angle})
        for _ in range(40):
            robot.step()

        # WebXR pitch, yaw and roll expressed in robot coordinates.
        for axis, expected in enumerate(([0, -.1, 0], [0, 0, .1], [-.1, 0, 0])):
            rot = Rotation.from_rotvec(.1 * np.eye(3)[axis]).as_quat()
            vr = dict(enabled=True, pos=[0, 0, 0], rot=rot, joystickX=0)
            for _ in range(25):
                for side, arm in robot.arms.items():
                    arm.send_action(controller.processors[side]((vr.copy(), arm.get_observation())))
                robot.step()
            for side, arm in robot.arms.items():
                with self.subTest(side=side, axis=axis):
                    palm = robot.data.body(f"{side}_palm").xmat.reshape(3, 3)
                    np.testing.assert_allclose(Rotation.from_matrix(palm).as_rotvec(), expected, atol=.005)
                    obs = arm.get_observation()
                    wrist = [abs(obs[f"joint{i}.pos"]) for i in (4, 5, 6)]
                    self.assertEqual(np.argmax(wrist), axis)

    def test_single_arm_and_mixed_models(self):
        cfg = load_config(EXAMPLES / "rebot.yaml")
        del cfg.arms["left"]
        cfg.arms["right"].gripper = "soft"
        robot = SimRobot(cfg)
        controller = build_controller(robot, cfg)
        vr = dict(enabled=False, pos=[0, 0, 0], rot=[0, 0, 0, 1], joystickX=1)
        with patch.object(robot, "get_observation", robot.joint_observation):
            _, action = controller.process_vr_observation({"right": vr})
        self.assertEqual(action["gripper.pos"], 20)
        self.assertEqual(len(action), 7)

        cfg.arms["right"].variant = "dm"
        cfg.arms["right"].gripper = "standard"
        cfg.arms["left"] = load_config(EXAMPLES / "simulation.yaml").arms["left"]
        robot = SimRobot(cfg)
        robot.step()
        self.assertIn("left_shoulder_pan.pos", robot.action_features)
        self.assertIn("right_joint6.pos", robot.action_features)
        self.assertTrue(np.isfinite(robot.data.qpos).all())
