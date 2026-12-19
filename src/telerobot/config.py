"""Load and validate robot configuration from a YAML file."""

from __future__ import annotations

from dataclasses import dataclass, field
from math import isfinite
from pathlib import Path
from typing import TYPE_CHECKING, Any

import yaml
from lerobot.cameras.opencv.configuration_opencv import OpenCVCameraConfig
from lerobot.robots.bi_rebot_b601_follower import BiRebotB601Follower, BiRebotB601FollowerConfig
from lerobot.robots.bi_so_follower import BiSOFollower, BiSOFollowerConfig
from lerobot.robots.rebot_b601_follower import MotorFamily, RebotB601Follower, RebotB601FollowerRobotConfig
from lerobot.robots.robot import Robot
from lerobot.robots.so_follower import SOFollower, SOFollowerRobotConfig

from telerobot import PACKAGE_DIR


if TYPE_CHECKING:
    from telerobot.simulation.robot import SimRobot


@dataclass
class CameraConfig:
    """Configuration for a single camera."""
    index: int
    width: int = 640
    height: int = 480
    fps: int = 30


@dataclass
class ArmConfig:
    """Configuration for a single robot arm."""
    type: str
    port: str | None
    use_degrees: bool = True
    regularization: float = 1e-3
    end_effector_step_sizes: dict[str, float] = field(default_factory=lambda: {"x": 0.5, "y": 0.5, "z": 0.5})
    end_effector_bounds: dict[str, list[float]] = field(
        default_factory=lambda: {"min": [-1.0, -1.0, -1.0], "max": [1.0, 1.0, 1.0]}
    )
    max_ee_step_m: float = 0.20
    gripper_speed_factor: float = 20.0
    cameras: list[str] = field(default_factory=list)
    variant: str | None = None
    gripper: str | None = None
    can_adapter: str | None = None
    gravity_compensation: bool = False
    max_ee_speed_m_s: float | None = 0.20
    max_joint_speed_deg_s: float | None = 100.0
    reset_joint_speed_deg_s: float = 150.0

    @property
    def speed_limited(self) -> bool:
        return self.max_ee_speed_m_s is not None or self.max_joint_speed_deg_s is not None

    @property
    def urdf_path(self) -> Path:
        """Use the same mechanical model for simulation and VR kinematics."""
        models = PACKAGE_DIR / "simulation"
        if self.type == "rebot":
            return models / "ReBot" / f"{self.variant}.urdf"
        return models / "SO101" / "so101_new_calib.urdf"


@dataclass
class DatasetConfig:
    """Configuration for recording episodes to a LeRobot dataset."""
    repo_id: str
    single_task: str
    root: str | None = None
    push_to_hub: bool = False


@dataclass
class RobotConfig:
    """Top-level robot configuration."""
    id: str
    fps: int
    cameras: dict[str, CameraConfig]
    arms: dict[str, ArmConfig]
    dataset: DatasetConfig | None = None
    use_rerun: bool = True
    sim: bool = False


def load_config(path: str | Path) -> RobotConfig:
    """Load a robot configuration from a YAML file.

    Args:
        path: Path to the YAML configuration file.

    Returns:
        A validated RobotConfig instance.

    Raises:
        FileNotFoundError: If the config file does not exist.
        ValueError: If required fields are missing.
    """
    path = Path(path)
    if not path.exists():
        raise FileNotFoundError(
            f"Config file not found: {path}\n"
            "Copy config.example.yaml to config.yaml and adjust to match your setup."
        )

    with open(path) as f:
        raw: dict[str, Any] = yaml.safe_load(f)

    sim = raw.get("sim", False)
    if not isinstance(sim, bool):
        raise ValueError("sim must be a YAML boolean (true or false)")
    if not raw.get("arms") or set(raw["arms"]) - {"left", "right"}:
        raise ValueError("Configuration requires a left arm, a right arm, or both")
    robot_section = raw.get("robot", {})
    fps = robot_section.get("fps", 30)
    if type(fps) is not int or fps <= 0:
        raise ValueError("robot.fps must be a positive integer")

    # Parse cameras
    cameras: dict[str, CameraConfig] = {}
    for name, cam in ({} if sim else raw.get("cameras", {})).items():
        cameras[name] = CameraConfig(
            index=cam["index"],
            width=cam.get("width", 640),
            height=cam.get("height", 480),
            fps=cam.get("fps", 30),
        )

    # Parse arms
    arms: dict[str, ArmConfig] = {}
    for name, arm in raw.get("arms", {}).items():
        arm_cameras = [] if sim else arm.get("cameras", [])
        # Validate that referenced cameras exist
        for cam_name in arm_cameras:
            if cam_name not in cameras:
                raise ValueError(
                    f"Arm '{name}' references camera '{cam_name}' which is not defined in cameras section."
                )
        arm_type = arm["type"]
        gravity_compensation = arm.get("gravity_compensation", False)
        if not isinstance(gravity_compensation, bool):
            raise ValueError(f"Arm '{name}' requires a boolean for gravity_compensation")
        if gravity_compensation and (sim or arm_type != "rebot"):
            raise ValueError("gravity_compensation is for physical reBot arms only")
        use_degrees = arm.get("use_degrees", True)
        if sim and use_degrees is not True:
            raise ValueError("Simulation requires use_degrees: true")
        if arm_type == "rebot":
            if use_degrees is not True:
                raise ValueError("reBot requires use_degrees: true")
            if arm.get("variant") not in ("rs", "dm"):
                raise ValueError(f"Arm '{name}' requires a reBot variant of rs or dm")
            if arm.get("gripper", "standard") not in ("standard", "soft"):
                raise ValueError(f"Arm '{name}' requires a reBot gripper of standard or soft")
            adapter = arm.get("can_adapter")
            if adapter is not None:
                if adapter not in ("socketcan", "damiao"):
                    raise ValueError(f"Arm '{name}' requires can_adapter: socketcan or damiao")
                if arm["variant"] == "rs" and adapter != "socketcan":
                    raise ValueError("reBot RS requires can_adapter: socketcan")
        elif arm_type not in ("so100", "so101"):
            raise ValueError(f"Unknown arm type '{arm_type}' for '{name}'")
        elif {"variant", "gripper", "can_adapter"} & arm.keys():
            raise ValueError("variant, gripper and can_adapter are only supported for reBot arms")

        if not sim and (not isinstance(arm.get("port"), str) or not arm["port"].strip()):
            raise ValueError(f"Arm '{name}' requires a hardware port")

        for key in ("max_ee_speed_m_s", "max_joint_speed_deg_s", "reset_joint_speed_deg_s", "max_ee_step_m"):
            if key in arm:
                value = arm[key]
                if type(value) not in (int, float) or not isfinite(value) or value <= 0:
                    raise ValueError(f"Arm '{name}' requires a positive finite number for {key}")

        arms[name] = ArmConfig(
            type=arm_type,
            variant=arm.get("variant"),
            can_adapter=arm.get("can_adapter"),
            gravity_compensation=gravity_compensation,
            gripper=arm.get("gripper", "standard") if arm_type == "rebot" else None,
            port=None if sim else arm["port"],
            use_degrees=use_degrees,
            regularization=arm.get("regularization", 1e-3),
            end_effector_step_sizes=arm.get("end_effector_step_sizes", {"x": 0.5, "y": 0.5, "z": 0.5}),
            end_effector_bounds=arm.get("end_effector_bounds", {"min": [-1.0, -1.0, -1.0], "max": [1.0, 1.0, 1.0]}),
            max_ee_step_m=arm.get("max_ee_step_m", 0.20),
            # Legacy SO arms in normalized units cannot use physical speed limits.
            max_ee_speed_m_s=arm.get("max_ee_speed_m_s", ArmConfig.max_ee_speed_m_s if use_degrees else None),
            max_joint_speed_deg_s=arm.get(
                "max_joint_speed_deg_s", ArmConfig.max_joint_speed_deg_s if use_degrees else None
            ),
            reset_joint_speed_deg_s=arm.get("reset_joint_speed_deg_s", ArmConfig.reset_joint_speed_deg_s),
            gripper_speed_factor=arm.get("gripper_speed_factor", 20.0),
            cameras=arm_cameras,
        )
        if (arms[name].speed_limited or "reset_joint_speed_deg_s" in arm) and arms[name].use_degrees is not True:
            raise ValueError(f"Arm '{name}' speed limits require use_degrees: true")

    if not sim and len(arms) == 2:
        if (arms["left"].type == "rebot") != (arms["right"].type == "rebot"):
            raise ValueError("Physical dual arms must both be reBot or both be SO followers")
        if arms["left"].port == arms["right"].port:
            raise ValueError("Physical arms require separate ports or CAN channels")

    # Parse dataset config (optional)
    dataset_cfg: DatasetConfig | None = None
    dataset_section = raw.get("dataset")
    if dataset_section is not None:
        repo_id = dataset_section.get("repo_id")
        single_task = dataset_section.get("single_task")
        if not repo_id or not single_task:
            raise ValueError("dataset section requires both 'repo_id' and 'single_task'.")
        dataset_cfg = DatasetConfig(
            repo_id=repo_id,
            single_task=single_task,
            root=dataset_section.get("root"),
            push_to_hub=dataset_section.get("push_to_hub", False),
        )

    return RobotConfig(
        id=robot_section.get("id", "duo_robot"),
        fps=fps,
        cameras=cameras,
        arms=arms,
        sim=sim,
        dataset=dataset_cfg,
        use_rerun=robot_section.get("use_rerun", True),
    )


def load_robot(path: str | Path) -> tuple[Robot | SimRobot, RobotConfig]:
    """Build the simulator or the corresponding single or bimanual LeRobot follower."""
    cfg = load_config(path)

    if cfg.sim:
        try:
            from telerobot.simulation.robot import SimRobot
        except ModuleNotFoundError as exc:
            if exc.name == "mujoco":
                raise RuntimeError("Install simulation support with poetry install -E sim") from exc
            raise
        return SimRobot(cfg), cfg

    # Build camera configs
    camera_configs = {
        name: OpenCVCameraConfig(
            index_or_path=cam.index, width=cam.width, height=cam.height, fps=cam.fps
        )
        for name, cam in cfg.cameras.items()
    }

    arm_configs = {}
    for side, arm in cfg.arms.items():
        cameras = {name: camera_configs[name] for name in arm.cameras}
        arm_id = f"{cfg.id}_{side}"
        if arm.type == "rebot":
            arm_configs[side] = RebotB601FollowerRobotConfig(
                id=arm_id,
                port=arm.port,
                motor_family=MotorFamily(arm.variant),
                can_adapter=arm.can_adapter,
                cameras=cameras,
            )
        else:
            arm_configs[side] = SOFollowerRobotConfig(
                id=arm_id, port=arm.port, use_degrees=arm.use_degrees, cameras=cameras,
            )

    if len(arm_configs) == 1:
        config = next(iter(arm_configs.values()))
        if isinstance(config, RebotB601FollowerRobotConfig):
            return RebotB601Follower(config), cfg
        return SOFollower(config), cfg

    left, right = arm_configs["left"], arm_configs["right"]
    if isinstance(left, RebotB601FollowerRobotConfig):
        config = BiRebotB601FollowerConfig(id=cfg.id, left_arm_config=left, right_arm_config=right)
        return BiRebotB601Follower(config), cfg
    config = BiSOFollowerConfig(id=cfg.id, left_arm_config=left, right_arm_config=right)
    return BiSOFollower(config), cfg
