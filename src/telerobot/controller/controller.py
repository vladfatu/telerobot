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
        self.has_initial_position = True
        self.limiters: dict[str, MotionLimiter] = {}
        self.reset_targets: dict[str, RobotAction] = {}

    def _build_processor(self, arm: Robot, side: str):
        """Create a kinematics solver and VR-to-arm processor pipeline."""
        arm_cfg = self.cfg.arms[side]
        motor_names = arm.motor_names if self.cfg.sim else list(arm.bus.motors)
        kinematics = ArmKinematics(arm_cfg, motor_names)
        if arm_cfg.speed_limited:
            self.limiters[side] = MotionLimiter(arm_cfg, kinematics, self.cfg.fps, self.cfg.sim)
        return build_vr_to_arm_processor(
            motor_names=motor_names,
            kinematics_solver=kinematics,
            limiter=self.limiters.get(side),
            end_effector_step_sizes=arm_cfg.end_effector_step_sizes,
            end_effector_bounds=arm_cfg.end_effector_bounds,
            max_ee_step_m=arm_cfg.max_ee_step_m,
            gripper_speed_factor=arm_cfg.gripper_speed_factor,
        )

    def _process_action(self, processor, controller_obs, observation, side):
        if self.cfg.sim:
            # Keep gripping when the joystick returns to neutral. Using the
            # measured angle as the target would remove pressure on the block.
            observation = {**observation, "gripper.pos": self.robot.arms[side].gripper_target}
        limiter = self.limiters.get(side)
        if limiter is None:
            return processor((controller_obs, observation))

        limiter.begin_step()
        if controller_obs["enabled"]:
            self.reset_targets.pop(side, None)
            action = processor((controller_obs, observation))
            return limiter.limit_joints(observation, action)

        # Release cancels the distant target. Keep the joystick independent.
        processor.reset()
        if side not in self.reset_targets:
            action = processor((controller_obs, observation))
            return {key: observation[key] if key != "gripper.pos" else value for key, value in action.items()}

        target = self.reset_targets[side]
        action = limiter.limit_joints(observation, target.copy())
        # Use the same opening increment as a full joystick deflection on reset.
        opening = observation["gripper.pos"]
        step = self.cfg.arms[side].gripper_speed_factor
        action["gripper.pos"] = opening + max(-step, min(step, target["gripper.pos"] - opening))
        if all(abs(action[key] - goal) < 1e-6 for key, goal in target.items()):
            del self.reset_targets[side]
        return action

    def _reset_hardware_arm(self, arm, side, initial):
        if side in self.limiters:
            # Continue the return one control tick at a time, without blocking video.
            self.reset_targets[side] = {k: v for k, v in initial.items() if k.endswith(".pos")}
        else:
            arm.send_action(initial)

    @abstractmethod
    def _build_processors(self) -> None:
        """Create VR-to-arm processor pipelines."""

    @abstractmethod
    def capture_initial_observations(self) -> None:
        """Capture the initial arm observations used for reset."""

    @abstractmethod
    def reset(self) -> None:
        """Reset the robot to its initial position and rebuild processors."""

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
        self._build_processors()

    def _build_processors(self) -> None:
        arm = self.robot.arms[self.arm_name] if self.cfg.sim else self.robot
        self.processor = self._build_processor(arm, self.arm_name)

    def capture_initial_observations(self) -> None:
        if not self.cfg.sim:
            self.initial_obs = self.robot.get_observation()

    def reset(self) -> None:
        print("Resetting robot to initial position...")
        if self.cfg.sim:
            self.robot.reset()
            self.processor.reset()
        else:
            self._reset_hardware_arm(self.robot, self.arm_name, self.initial_obs)
            self._build_processors()
        self.has_initial_position = True

    def get_arm_observations(self) -> dict[str, RobotObservation]:
        return {self.arm_name: self.robot.get_observation()}

    def process_vr_observation(self, vr_obs: dict) -> tuple[RobotObservation, RobotAction] | None:
        controller_obs = copy.deepcopy(vr_obs[self.arm_name])

        if controller_obs["enabled"]:
            self.has_initial_position = False
            # print(f"{self.arm_name.capitalize()} Arm VR Position: {controller_obs['pos']}")
        # else:
            # print(f"{self.arm_name.capitalize()} controller not enabled.")

        obs = self.robot.get_observation()
        joint_action = self._process_action(self.processor, controller_obs, obs, self.arm_name)
        self.robot.send_action(joint_action)
        return obs, joint_action


class BiController(Controller):
    """Controller for a dual-arm robot."""

    def __init__(self, robot: Robot, cfg: RobotConfig):
        super().__init__(robot, cfg)
        self._build_processors()

    def _build_processors(self) -> None:
        self.processors = {
            "left": self._build_processor(self.robot.left_arm, "left"),
            "right": self._build_processor(self.robot.right_arm, "right"),
        }

    def capture_initial_observations(self) -> None:
        if not self.cfg.sim:
            self.initial_left_obs = self.robot.left_arm.get_observation()
            self.initial_right_obs = self.robot.right_arm.get_observation()

    def reset(self) -> None:
        print("Resetting robot to initial position...")
        if self.cfg.sim:
            self.robot.reset()
            for processor in self.processors.values():
                processor.reset()
        else:
            self._reset_hardware_arm(self.robot.right_arm, "right", self.initial_right_obs)
            self._reset_hardware_arm(self.robot.left_arm, "left", self.initial_left_obs)
            self._build_processors()
        self.has_initial_position = True

    def get_arm_observations(self) -> dict[str, RobotObservation]:
        return {
            "left": self.robot.left_arm.get_observation(),
            "right": self.robot.right_arm.get_observation(),
        }

    def process_vr_observation(self, vr_obs: dict) -> tuple[RobotObservation, RobotAction] | None:
        combined_obs: RobotObservation = {}
        combined_action: RobotAction = {}

        for side in ("right", "left"):
            arm = getattr(self.robot, f"{side}_arm")
            controller_obs = copy.deepcopy(vr_obs[side])

            if controller_obs["enabled"]:
                self.has_initial_position = False
                print(f"{side.capitalize()} Arm VR Position: {controller_obs['pos']}")
            # else:
                # print(f"{side.capitalize()} controller not enabled.")

            obs = arm.get_observation()
            joint_action = self._process_action(self.processors[side], controller_obs, obs, side)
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
