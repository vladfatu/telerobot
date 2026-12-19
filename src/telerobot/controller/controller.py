"""VR teleop controllers for single- and dual-arm follower robots."""

import copy
from abc import ABC, abstractmethod
from contextlib import ExitStack

from lerobot.processor import RobotAction, RobotObservation
from lerobot.robots.robot import Robot

from telerobot.config import RobotConfig
from telerobot.controller.motion import RESET_TOLERANCE_DEG, MotionLimiter
from telerobot.controller.rebot import RebotGravity, RebotJoints
from telerobot.controller.vr_processor import build_vr_to_arm_processor
from telerobot.controller.kinematics import ArmKinematics

REBOT_RESET_TOLERANCE_DEG = 2.0
REBOT_RESET_SETTLE_S = 0.25


class Controller(ABC):
    """Base class for VR teleop controllers that manage processors and arm dispatch."""

    def __init__(self, robot: Robot, cfg: RobotConfig):
        self.robot = robot
        self.cfg = cfg
        self.initial_positions: dict[str, RobotAction] = {}
        if cfg.sim:
            self.initial_positions = {side: arm.home_action for side, arm in robot.arms.items()}
        self.rebot_joints: dict[str, RebotJoints] = {}
        self.gravity: dict[str, RebotGravity] = {}
        self.hold_targets: dict[str, RobotAction] = {}
        self.limiters: dict[str, MotionLimiter] = {}
        self.reset_targets: dict[str, RobotAction] = {}
        self._near_home_s: dict[str, float] = {}
        self._waiting_for_release: set[str] = set()

    def _build_processor(self, arm: Robot, side: str):
        """Create a kinematics solver and VR-to-arm processor pipeline."""
        arm_cfg = self.cfg.arms[side]
        if self.cfg.sim:
            motor_names = arm.motor_names
        elif arm_cfg.type == "rebot":
            self.rebot_joints[side] = RebotJoints(arm)
            motor_names = self.rebot_joints[side].motor_names
            if arm_cfg.gravity_compensation:
                self.gravity[side] = RebotGravity(arm, arm_cfg, self.rebot_joints[side])
        else:
            motor_names = list(arm.bus.motors)
        kinematics = ArmKinematics(arm_cfg, motor_names)
        self.limiters[side] = MotionLimiter(arm_cfg, kinematics, self.cfg.fps, self.cfg.sim)
        return build_vr_to_arm_processor(
            motor_names=motor_names,
            kinematics_solver=kinematics,
            limiter=self.limiters[side] if arm_cfg.speed_limited else None,
            end_effector_step_sizes=arm_cfg.end_effector_step_sizes,
            end_effector_bounds=arm_cfg.end_effector_bounds,
            max_ee_step_m=arm_cfg.max_ee_step_m,
            gripper_speed_factor=arm_cfg.gripper_speed_factor,
        )

    def _controller_inputs(self, vr_obs):
        inputs = {side: copy.deepcopy(vr_obs[side]) for side in self.cfg.arms}
        # Sample the reset state before either arm can finish this frame.
        for side, hand in inputs.items():
            if self.reset_targets:
                hand["joystickX"] = 0
                if hand["enabled"]:
                    self._waiting_for_release.add(side)
            # The headset reports displacement since grip-down. Discard that
            # reference across reset so the next grab starts at home.
            if not hand["enabled"]:
                self._waiting_for_release.discard(side)
            elif side in self._waiting_for_release:
                hand["enabled"] = False
        return inputs

    def _reset_complete(self, side, observation, action):
        home = self.reset_targets[side]
        error = max(abs(observation[key] - goal) for key, goal in home.items())
        tolerance = 0.01 if self.cfg.sim else RESET_TOLERANCE_DEG
        if error <= tolerance and all(abs(action[key] - goal) < 1e-6 for key, goal in home.items()):
            return True

        # A loaded reBot can settle with an offset larger than one reset step.
        # Count only consecutive near-home feedback, never a long gap between ticks.
        if side not in self.rebot_joints or error > REBOT_RESET_TOLERANCE_DEG:
            self._near_home_s.pop(side, None)
            return False
        if side not in self._near_home_s:
            self._near_home_s[side] = 0.0
        else:
            self._near_home_s[side] += self.limiters[side].dt
        return self._near_home_s[side] >= REBOT_RESET_SETTLE_S

    def _process_action(self, processor, controller_obs, observation, side):
        if self.cfg.sim:
            # Keep the existing grip target during reset and when the stick is
            # neutral. Using measured travel would release pressure on a block.
            observation = {**observation, "gripper.pos": self.robot.arms[side].gripper_target}
        limiter = self.limiters[side]
        limiter.begin_step()
        if side in self.reset_targets:
            processor.reset()
            action = limiter.reset_step(observation, self.reset_targets[side])
            if self._reset_complete(side, observation, action):
                del self.reset_targets[side]
            return action

        if not limiter.cfg.speed_limited:
            return processor((controller_obs, observation))
        if controller_obs["enabled"]:
            action = processor((controller_obs, observation))
            return limiter.limit_joints(observation, action)

        # Release cancels the distant target. Keep the joystick independent.
        processor.reset()
        action = processor((controller_obs, observation))
        return {key: observation[key] if key != "gripper.pos" else value for key, value in action.items()}

    def _arm_action(self, processor, hand, observation, side):
        if side not in self.rebot_joints:
            return self._process_action(processor, hand, observation, side)

        joints = self.rebot_joints[side]
        positions = joints.to_model(observation)
        moving = hand["enabled"] or side in self.reset_targets
        action = self._process_action(processor, hand, positions, side)
        command = joints.to_follower(action)

        # MIT position control needs a stable setpoint. Repeatedly holding
        # measured feedback would follow sag under load and lose grip pressure.
        held = self.hold_targets.get(side, observation)
        if not moving:
            for key in command:
                if key != "gripper.pos":
                    command[key] = held[key]
        if not hand["joystickX"]:
            command["gripper.pos"] = held["gripper.pos"]
        return command

    def _send_action(self, action, observation):
        with ExitStack() as stack:
            if self.gravity:
                measured = self._split_positions(observation)
                for side, gravity in self.gravity.items():
                    stack.enter_context(gravity.compensate(measured[side]))
            sent = self.robot.send_action(action)
        if self.rebot_joints:
            # Store and record the actual targets after LeRobot's soft limits.
            self.hold_targets = self._split_positions(sent)
            return sent
        return action

    def hold(self):
        """Refresh the last bounded reBot setpoints without advancing VR or reset."""
        if self.hold_targets:
            action = {
                self._prefix(side) + key: value
                for side, positions in self.hold_targets.items()
                for key, value in positions.items()
            }
            self._send_action(action, self.robot.get_observation() if self.gravity else None)

    def _prefix(self, side):
        return f"{side}_" if len(self.cfg.arms) == 2 else ""

    def _split_positions(self, values):
        return {
            side: {
                key.removeprefix(self._prefix(side)): value
                for key, value in values.items()
                if key.startswith(self._prefix(side)) and key.endswith(".pos")
            }
            for side in self.cfg.arms
        }

    def capture_initial_observations(self) -> None:
        """Save hardware joint positions once, excluding camera frames."""
        if self.cfg.sim:
            return
        positions = self._split_positions(self.robot.get_observation())
        if self.rebot_joints:
            self.hold_targets = {
                side: joints.initial_target(positions[side]) for side, joints in self.rebot_joints.items()
            }
            positions = {
                side: joints.to_model(self.hold_targets[side]) for side, joints in self.rebot_joints.items()
            }
        self.initial_positions = positions

    def reset(self) -> None:
        """Start a gradual return on subsequent control ticks, independently per arm."""
        self._near_home_s.clear()
        self.reset_targets = {
            side: {key: value for key, value in home.items() if key != "gripper.pos"}
            for side, home in self.initial_positions.items()
        }
        if self.cfg.sim:
            self.robot.reset_blocks()

    @abstractmethod
    def process_vr_observation(self, vr_obs: dict) -> tuple[RobotObservation, RobotAction] | None:
        """Dispatch a VR observation to the appropriate arms.

        Returns:
            A (observation, action) tuple for dataset recording, or None.
        """


class SingleController(Controller):
    """Controller for a single arm."""

    def __init__(self, robot: Robot, cfg: RobotConfig):
        super().__init__(robot, cfg)
        self.arm_name = next(iter(cfg.arms))  # "left" or "right" — matches VR controller side
        arm = robot.arms[self.arm_name] if cfg.sim else robot
        self.processor = self._build_processor(arm, self.arm_name)

    def process_vr_observation(self, vr_obs: dict) -> tuple[RobotObservation, RobotAction] | None:
        controller_obs = self._controller_inputs(vr_obs)[self.arm_name]

        obs = self.robot.get_observation()
        joint_action = self._arm_action(self.processor, controller_obs, obs, self.arm_name)
        return obs, self._send_action(joint_action, obs)


class BiController(Controller):
    """Controller for a dual-arm robot."""

    def __init__(self, robot: Robot, cfg: RobotConfig):
        super().__init__(robot, cfg)
        self.processors = {
            "left": self._build_processor(self.robot.left_arm, "left"),
            "right": self._build_processor(self.robot.right_arm, "right"),
        }

    def process_vr_observation(self, vr_obs: dict) -> tuple[RobotObservation, RobotAction]:
        inputs = self._controller_inputs(vr_obs)
        obs = self.robot.get_observation()
        positions = self._split_positions(obs)
        combined_action = {}
        for side, processor in self.processors.items():
            action = self._arm_action(processor, inputs[side], positions[side], side)
            combined_action.update({f"{side}_{key}": value for key, value in action.items()})
        return obs, self._send_action(combined_action, obs)


def build_controller(robot: Robot, cfg: RobotConfig) -> Controller:
    """Both hardware families and simulation use the same per-side VR controls."""
    return SingleController(robot, cfg) if len(cfg.arms) == 1 else BiController(robot, cfg)
