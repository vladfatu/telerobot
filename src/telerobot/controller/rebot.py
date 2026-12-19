"""Translate between the B601 follower and Seeed's variant-specific URDF."""

from contextlib import contextmanager
from math import isfinite

import numpy as np
from lerobot.model.kinematics import GravityCompensation
from lerobot.robots.rebot_b601_follower import RebotB601Follower
from lerobot.robots.rebot_b601_follower.motor_family import JOINT_NAMES

from telerobot.config import ArmConfig
from telerobot.controller.motion import RESET_TOLERANCE_DEG


class RebotJoints:
    """Keep LeRobot observations and recordings in native public degrees."""

    def __init__(self, arm: RebotB601Follower):
        # The URDF axes follow raw motor directions. LeRobot exposes the same
        # public directions for both builds, reversing RS at the bus boundary.
        self.joints = [
            (f"{name}.pos", f"joint{i}.pos", arm.profile.joint_directions[name])
            for i, name in enumerate(JOINT_NAMES, start=1)
            if name != "gripper"
        ]
        self.motor_names = [model.removesuffix(".pos") for _, model, _ in self.joints] + ["gripper"]
        self.limits = arm.config.joint_limits
        self.open_deg, self.closed_deg = self.limits["gripper"]
        self.deg_per_percent = (self.open_deg - self.closed_deg) / 100

    def initial_target(self, observation):
        """Refuse a startup hold that LeRobot would clip to a different pose."""
        target = {}
        for name, (lower, upper) in self.limits.items():
            key = f"{name}.pos"
            value = observation[key]
            bounded = min(upper, max(lower, value))
            if not isfinite(value) or abs(value - bounded) > RESET_TOLERANCE_DEG:
                raise ValueError(
                    f"reBot startup {name} reading {value}° outside [{lower}, {upper}]°. "
                    "Check the arm pose, motor family and zero calibration."
                )
            target[key] = bounded
        return target

    def to_model(self, observation):
        positions = {
            model: observation[name] * direction for name, model, direction in self.joints
        }
        positions["gripper.pos"] = (observation["gripper.pos"] - self.closed_deg) / self.deg_per_percent
        if not all(map(isfinite, positions.values())):
            raise ValueError("Non-finite reBot joint feedback")
        return positions

    def to_follower(self, action):
        positions = {
            name: action[model] * direction for name, model, direction in self.joints
        }
        positions["gripper.pos"] = self.closed_deg + action["gripper.pos"] * self.deg_per_percent
        if not all(map(isfinite, positions.values())):
            raise ValueError("Non-finite reBot joint command")
        return positions


class _GravityMotor:
    """Add feedforward at the MIT boundary, preserving LeRobot's position limits."""

    def __init__(self, motor, gravity_nm):
        self.motor = motor
        self.gravity_nm = gravity_nm

    def send_mit(self, pos, vel, kp, kd, tau):
        # LeRobot 0.7.1 supplies zero feedforward for the six B601 arm motors.
        if tau != 0:
            raise RuntimeError("Cannot combine reBot gravity compensation with another torque command")
        self.motor.send_mit(pos, vel, kp, kd, self.gravity_nm)

    def __getattr__(self, name):
        return getattr(self.motor, name)


class RebotGravity:
    """Compute static torques from measured URDF positions for an upright B601."""

    def __init__(self, arm: RebotB601Follower, cfg: ArmConfig, joints: RebotJoints):
        self.arm = arm
        self.mapping = joints
        self.model = GravityCompensation(str(cfg.urdf_path), joints.motor_names[:-1], "base_link")

    @contextmanager
    def compensate(self, observation):
        positions = self.mapping.to_model(observation)
        angles = np.deg2rad([positions[key] for _, key, _ in self.mapping.joints])
        torques = self.model.torques(angles)
        if not np.isfinite(torques).all():
            raise ValueError("Non-finite reBot gravity compensation")

        # Only adapt the six MIT sends for this command. Preserve LeRobot's
        # gripper, feedback/error handling and original handles on disconnect.
        original = self.arm.motors
        motors = original.copy()
        for (key, _, _), torque in zip(self.mapping.joints, torques, strict=True):
            name = key.removesuffix(".pos")
            # Both URDFs already use raw motor axes. No public sign conversion.
            motors[name] = _GravityMotor(original[name], float(torque))
        self.arm.motors = motors
        try:
            yield
        finally:
            self.arm.motors = original
