"""Per-arm command limits for VR teleoperation."""

import time

import numpy as np
from lerobot.model.kinematics import RobotKinematics
from lerobot.processor import RobotActionProcessorStep, TransitionKey

from telerobot.config import ArmConfig

RESET_TOLERANCE_DEG = 0.2


class MotionLimiter(RobotActionProcessorStep):
    """Bound the Cartesian target before IK and check the resulting motor command."""

    def __init__(self, cfg: ArmConfig, kinematics: RobotKinematics, fps: int, sim: bool):
        self.cfg = cfg
        self.kinematics = kinematics
        self.keys = [f"{name}.pos" for name in kinematics.joint_names]
        self.period = 1 / fps
        self.sim = sim
        self.last_time = None
        self.dt = self.period

    def begin_step(self):
        # Simulation advances one fixed tick. Never bank extra travel during a stall.
        now = time.monotonic()
        self.dt = self.period
        if not self.sim and self.last_time is not None:
            self.dt = min(self.period, now - self.last_time)
        self.last_time = now

    @property
    def max_distance(self):
        speed = self.cfg.max_ee_speed_m_s
        if speed is None:
            return self.cfg.max_ee_step_m
        return min(self.cfg.max_ee_step_m, speed * self.dt)

    def _position(self, joints):
        return self.kinematics.forward_kinematics(joints)[:3, 3].copy()

    def action(self, action):
        """Approach the bounded goal from measured feedback, including on first grip."""
        observation = self.transition[TransitionKey.OBSERVATION]
        current = self._position([observation[key] for key in self.keys])
        axes = ("ee.x", "ee.y", "ee.z")
        bounds = self.cfg.end_effector_bounds
        target = np.clip([action[key] for key in axes], bounds["min"], bounds["max"])
        delta = target - current
        distance = np.linalg.norm(delta)
        if distance > self.max_distance:
            target = current + delta * (self.max_distance / distance)
        action.update(zip(axes, target.tolist(), strict=True))
        return action

    def transform_features(self, features):
        return features

    def reset_step(self, observation, home):
        """Return one bounded command from feedback, without running inverse kinematics."""
        speed = self.cfg.reset_joint_speed_deg_s if self.cfg.use_degrees else 10.0
        action = {**home, "gripper.pos": observation["gripper.pos"]}
        return self.limit_joints(observation, action, speed=speed)

    def limit_joints(self, observation, action, *, speed=None):
        """Scale all arm joints together from measured feedback, leaving the gripper intact."""
        current = np.array([observation[key] for key in self.keys], dtype=float)
        if speed is None:
            speed = self.cfg.max_joint_speed_deg_s
        delta = np.array([action[key] for key in self.keys], dtype=float) - current
        if "gripper.pos" in self.keys:
            delta[self.keys.index("gripper.pos")] = 0
        if not np.isfinite(current).all() or not np.isfinite(delta).all():
            raise ValueError("Non-finite joint observation or target")
        largest = np.max(np.abs(delta))
        if speed is not None and largest > speed * self.dt:
            delta *= speed * self.dt / largest

        # Legacy SO configurations report normalized units, which FK cannot use.
        if self.cfg.use_degrees:
            self._limit_displacement(current, delta)
        for key, value in zip(self.keys, current + delta, strict=True):
            if key != "gripper.pos":
                action[key] = float(value)
        return action

    def _limit_displacement(self, current, delta):
        """Check tool displacement after IK or a joint-space step toward home."""
        start = self._position(current)
        for _ in range(12):
            distance = np.linalg.norm(self._position(current + delta) - start)
            if distance <= self.max_distance:
                break
            delta *= .99 * self.max_distance / distance
        else:
            delta.fill(0)
