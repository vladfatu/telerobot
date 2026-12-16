"""VR teleop controllers for single- and dual-arm follower robots."""

import copy
from abc import ABC, abstractmethod

from lerobot.processor import RobotAction, RobotObservation
from lerobot.robots.robot import Robot
from lerobot.robots.so_follower.so_follower import SOFollower
from lerobot.robots.bi_so_follower.bi_so_follower import BiSOFollower

from telerobot.config import RobotConfig
from telerobot.controller.motion import MotionLimiter
from telerobot.controller.vr_processor import build_vr_to_arm_processor
from telerobot.controller.kinematics import ArmKinematics


class Controller(ABC):
    """Base class for VR teleop controllers that manage processors and arm dispatch."""

    def __init__(self, robot: Robot, cfg: RobotConfig):
        self.robot = robot
        self.cfg = cfg
        self.initial_positions: dict[str, RobotAction] = {}
        if cfg.sim:
            self.initial_positions = {side: arm.home_action for side, arm in robot.arms.items()}
        self.limiters: dict[str, MotionLimiter] = {}
        self.reset_targets: dict[str, RobotAction] = {}
        self._waiting_for_release: set[str] = set()

    def _build_processor(self, arm: Robot, side: str):
        """Create a kinematics solver and VR-to-arm processor pipeline."""
        arm_cfg = self.cfg.arms[side]
        motor_names = arm.motor_names if self.cfg.sim else list(arm.bus.motors)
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

    def _process_action(self, processor, controller_obs, observation, side):
        if self.cfg.sim:
            # Keep the existing grip target during reset and when the stick is
            # neutral. Using measured travel would release pressure on a block.
            observation = {**observation, "gripper.pos": self.robot.arms[side].gripper_target}
        limiter = self.limiters[side]
        limiter.begin_step()
        if side in self.reset_targets:
            processor.reset()
            home = self.reset_targets[side]
            action = limiter.reset_step(observation, home)
            # Keep sending the final pose until the servos catch up. Otherwise
            # releasing into the normal hold mode latches a pose short of home.
            tolerance = 0.01 if self.cfg.sim else 0.2
            if all(
                abs(action[key] - goal) < 1e-6 and abs(observation[key] - goal) <= tolerance
                for key, goal in home.items()
            ):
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

    def capture_initial_observations(self) -> None:
        """Save hardware joint positions once, excluding camera frames."""
        if not self.cfg.sim:
            self.initial_positions = {
                side: {key: value for key, value in obs.items() if key.endswith(".pos")}
                for side, obs in self.get_arm_observations().items()
            }

    def reset(self) -> None:
        """Start a gradual return on subsequent control ticks, independently per arm."""
        self.reset_targets = {
            side: {key: value for key, value in home.items() if key != "gripper.pos"}
            for side, home in self.initial_positions.items()
        }
        if self.cfg.sim:
            self.robot.reset_blocks()

    @abstractmethod
    def get_arm_observations(self) -> dict[str, RobotObservation]:
        """Return per-arm observations keyed by arm name."""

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

    def get_arm_observations(self) -> dict[str, RobotObservation]:
        return {self.arm_name: self.robot.get_observation()}

    def process_vr_observation(self, vr_obs: dict) -> tuple[RobotObservation, RobotAction] | None:
        controller_obs = self._controller_inputs(vr_obs)[self.arm_name]

        obs = self.robot.get_observation()
        joint_action = self._process_action(self.processor, controller_obs, obs, self.arm_name)
        self.robot.send_action(joint_action)
        return obs, joint_action


class BiController(Controller):
    """Controller for a dual-arm robot."""

    def __init__(self, robot: Robot, cfg: RobotConfig):
        super().__init__(robot, cfg)
        self.processors = {
            "left": self._build_processor(self.robot.left_arm, "left"),
            "right": self._build_processor(self.robot.right_arm, "right"),
        }

    def get_arm_observations(self) -> dict[str, RobotObservation]:
        return {
            "left": self.robot.left_arm.get_observation(),
            "right": self.robot.right_arm.get_observation(),
        }

    def process_vr_observation(self, vr_obs: dict) -> tuple[RobotObservation, RobotAction] | None:
        combined_obs: RobotObservation = {}
        combined_action: RobotAction = {}
        inputs = self._controller_inputs(vr_obs)

        for side in ("right", "left"):
            arm = getattr(self.robot, f"{side}_arm")
            obs = arm.get_observation()
            joint_action = self._process_action(self.processors[side], inputs[side], obs, side)
            arm.send_action(joint_action)

            combined_obs.update({f"{side}_{k}": v for k, v in obs.items()})
            combined_action.update({f"{side}_{k}": v for k, v in joint_action.items()})

        # Add camera observations from the full robot
        full_obs = self.robot.get_observation()
        for key in full_obs:
            if key not in combined_obs:
                combined_obs[key] = full_obs[key]

        return combined_obs, combined_action


def build_controller(robot: Robot, cfg: RobotConfig) -> Controller:
    """Create the appropriate controller based on the robot type."""
    if cfg.sim:
        return SingleController(robot, cfg) if len(cfg.arms) == 1 else BiController(robot, cfg)
    if isinstance(robot, SOFollower):
        return SingleController(robot, cfg)
    if isinstance(robot, BiSOFollower):
        return BiController(robot, cfg)
    raise TypeError(f"Unsupported robot type: {type(robot).__name__}")
