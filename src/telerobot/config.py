"""Load and validate robot configuration from a YAML file."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Any

import yaml
from lerobot.cameras.opencv.configuration_opencv import OpenCVCameraConfig
from lerobot.robots.robot import Robot
from lerobot.robots.so_follower import SOFollower
from lerobot.robots.so_follower.config_so_follower import SOFollowerConfig, SOFollowerRobotConfig
from lerobot.robots.bi_so_follower.config_bi_so_follower import BiSOFollowerConfig
from lerobot.robots.bi_so_follower.bi_so_follower import BiSOFollower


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
    if sim and (not raw.get("arms") or set(raw["arms"]) - {"left", "right"}):
        raise ValueError("Simulation requires a left arm, a right arm, or both")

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
        if sim and (arm["type"] not in {"so100", "so101"} or not arm.get("use_degrees", True)):
            raise ValueError("Simulation uses the SO101 model and requires use_degrees: true")
        arms[name] = ArmConfig(
            type=arm["type"],
            port=None if sim else arm["port"],
            use_degrees=arm.get("use_degrees", True),
            regularization=arm.get("regularization", 1e-3),
            end_effector_step_sizes=arm.get("end_effector_step_sizes", {"x": 0.5, "y": 0.5, "z": 0.5}),
            end_effector_bounds=arm.get("end_effector_bounds", {"min": [-1.0, -1.0, -1.0], "max": [1.0, 1.0, 1.0]}),
            max_ee_step_m=arm.get("max_ee_step_m", 0.20),
            gripper_speed_factor=arm.get("gripper_speed_factor", 20.0),
            cameras=arm_cameras,
        )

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

    robot_section = raw.get("robot", {})
    return RobotConfig(
        id=robot_section.get("id", "duo_robot"),
        fps=robot_section.get("fps", 30),
        cameras=cameras,
        arms=arms,
        sim=sim,
        dataset=dataset_cfg,
        use_rerun=robot_section.get("use_rerun", True),
    )


def load_robot(path: str | Path) -> tuple[Robot | SimRobot, RobotConfig]:
    """Load config and build a ready-to-use robot.

    In simulation mode, builds a MuJoCo robot from the bundled SO101 assets.
    In hardware mode, returns a BiSOFollower when the config defines two arms ("left" and "right"),
    or a single SOFollower when only one arm is defined.

    Args:
        path: Path to the YAML configuration file.

    Returns:
        A tuple of (robot_instance, config).
    """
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

    # Build arm configs
    arm_configs = {}
    for name, arm in cfg.arms.items():
        arm_cameras = {cam_name: camera_configs[cam_name] for cam_name in arm.cameras}
        arm_configs[name] = SOFollowerConfig(
            port=arm.port,
            use_degrees=arm.use_degrees,
            cameras=arm_cameras if arm_cameras else {},
        )

    if len(arm_configs) == 1:
        # Single-arm configuration
        arm_name, arm_config = next(iter(arm_configs.items()))
        single_config = SOFollowerRobotConfig(
            port=arm_config.port,
            use_degrees=arm_config.use_degrees,
            cameras=arm_config.cameras,
            id=f"{cfg.id}_{arm_name}",
        )
        return SOFollower(single_config), cfg
    else:
        # Dual-arm configuration
        duo_robot_config = BiSOFollowerConfig(
            left_arm_config=arm_configs["left"],
            right_arm_config=arm_configs["right"],
            id=cfg.id,
        )
        return BiSOFollower(duo_robot_config), cfg
