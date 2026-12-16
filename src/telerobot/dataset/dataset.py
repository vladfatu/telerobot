import json
import shutil
from pathlib import Path

from lerobot.configs.video import RGBEncoderConfig
from lerobot.datasets.dataset_tools import delete_episodes
from lerobot.datasets.lerobot_dataset import LeRobotDataset
from lerobot.datasets.pipeline_features import (
    aggregate_pipeline_dataset_features,
    create_initial_features,
)
from lerobot.processor import make_default_processors
from lerobot.utils.constants import ACTION, HF_LEROBOT_HOME, OBS_STR
from lerobot.utils.feature_utils import build_dataset_frame, combine_feature_dicts

from telerobot.logger import log_message


def setup_dataset(robot, cfg, logger) -> LeRobotDataset | None:
    """Create a LeRobotDataset for episode recording, or None if not configured."""
    if cfg.dataset is None:
        return None

    teleop_action_processor, _robot_action_processor, robot_observation_processor = (
        make_default_processors()
    )

    dataset_features = combine_feature_dicts(
        aggregate_pipeline_dataset_features(
            pipeline=teleop_action_processor,
            initial_features=create_initial_features(action=robot.action_features),
            use_videos=True,
        ),
        aggregate_pipeline_dataset_features(
            pipeline=robot_observation_processor,
            initial_features=create_initial_features(observation=robot.observation_features),
            use_videos=True,
        ),
    )

    # LeRobot's auto detection checks whether FFmpeg lists an encoder, even
    # when opening it would fail because its driver or device is unavailable.
    vcodec = "h264"

    dataset_root = Path(cfg.dataset.root) if cfg.dataset.root is not None else HF_LEROBOT_HOME / cfg.dataset.repo_id
    info_path = dataset_root / "meta" / "info.json"
    dataset_exists = info_path.exists()

    # If the dataset dir was initialised but no frames were ever recorded (0 total_frames),
    # LeRobotDataset.__init__ will fail to find local parquet files and try to fetch from
    # the Hub → 404. Treat this the same as a missing dataset by wiping the empty directory.
    if dataset_exists:
        with open(info_path) as f:
            info = json.load(f)
        if info.get("total_frames", 0) == 0:
            shutil.rmtree(dataset_root)
            dataset_exists = False
        else:
            # Consecutive episodes can share a video file, so preserve the
            # existing bitstream format when switching to a software encoder.
            codecs = {
                (feature.get("info") or {}).get("video.codec")
                for feature in info.get("features", {}).values()
                if feature["dtype"] == "video"
            }
            codecs.discard(None)
            software_codecs = {"h264": "h264", "hevc": "hevc", "av1": "libsvtav1"}
            if codecs:
                codec, *other_codecs = sorted(codecs)
                if other_codecs or codec not in software_codecs:
                    raise ValueError(
                        f"Cannot append with a single software encoder to dataset codecs: {sorted(codecs)}"
                    )
                vcodec = software_codecs[codec]

    # PyAV bundles its FFmpeg libraries, so recording also works on hosts
    # with a newer system FFmpeg than TorchCodec supports.
    recording_options = {
        "repo_id": cfg.dataset.repo_id,
        "root": dataset_root,
        "rgb_encoder": RGBEncoderConfig(vcodec=vcodec),
        "streaming_encoding": True,
        "video_backend": "pyav",
    }
    if dataset_exists:
        dataset = LeRobotDataset.resume(**recording_options)
        log_message(logger, f"📂 Resuming existing dataset: {cfg.dataset.repo_id} ({dataset.num_episodes} episodes so far)")
    else:
        dataset = LeRobotDataset.create(
            **recording_options,
            fps=cfg.fps,
            robot_type=robot.name,
            features=dataset_features,
            use_videos=True,
        )
        log_message(logger, f"📁 Dataset recording enabled: {cfg.dataset.repo_id}")
    log_message(logger, f"🎬 Streaming video encoding active (vcodec={vcodec})")
    return dataset


def end_active_episode(
    dataset: LeRobotDataset | None,
    logger,
) -> None:
    """Save and close the current episode if recording is active."""
    if dataset is not None:
        if not dataset.has_pending_frames():
            log_message(logger, "⚠️ No frames recorded, skipping empty episode.")
            return
        dataset.save_episode()
        log_message(
            logger,
            f"✅ Episode {dataset.num_episodes - 1} saved ({dataset.num_frames} total frames)",
        )

def record_step(
    dataset: LeRobotDataset | None,
    cfg,
    obs,
    action,
) -> None:
    """Record a single observation/action step into the dataset."""
    if dataset is None:
        return

    observation_frame = build_dataset_frame(
        dataset.features, obs, prefix=OBS_STR
    )
    action_frame = build_dataset_frame(
        dataset.features, action, prefix=ACTION
    )
    frame = {
        **observation_frame,
        **action_frame,
        "task": cfg.dataset.single_task,
    }
    dataset.add_frame(frame)


def finalize_dataset(dataset: LeRobotDataset | None, push_to_hub: bool, logger) -> None:
    """Gracefully stop dataset recording and background writers.
    
    Optionally pushes the dataset to the Hugging Face Hub.
    """
    if dataset is None:
        return

    dataset.finalize()  # LeRobot flushes the video and metadata writers together.
    log_message(logger, f"📊 Total episodes recorded: {dataset.num_episodes}")

    if push_to_hub:
        if dataset.num_episodes == 0:
            log_message(logger, "⚠️ No episodes recorded — skipping push to Hub.")
            return
        try:
            log_message(logger, f"🚀 Pushing dataset '{dataset.repo_id}' to Hugging Face Hub...")
            dataset.push_to_hub(tags=["TeLeRobot"])
            log_message(logger, f"✅ Dataset '{dataset.repo_id}' pushed successfully.")
        except Exception as e:
            log_message(logger, f"❌ Failed to push dataset to Hub: {e}")
            log_message(logger, "   Make sure you are logged in (run `hf auth login`) or set HF_TOKEN.")


def delete_episodes_from_dataset(
    repo_id: str,
    episode_indices: list[int],
    root: str | None = None,
    push_to_hub: bool = False,
    logger=None,
) -> None:
    """Delete specific episodes from a LeRobot dataset.

    The original dataset is replaced in-place: episodes are deleted into a
    temporary copy which then replaces the original directory.

    Args:
        repo_id: Repository ID of the dataset (e.g. "user/dataset-name").
        episode_indices: List of episode indices to delete.
        root: Optional root directory override. If None, uses the default
              HF_LEROBOT_HOME / repo_id location.
        push_to_hub: If True, push the updated dataset to the Hugging Face Hub.
        logger: Optional logger instance for status messages.
    """
    dataset_root = Path(root) if root is not None else HF_LEROBOT_HOME / repo_id

    if not (dataset_root / "meta" / "info.json").exists():
        raise FileNotFoundError(f"Dataset not found at {dataset_root}")

    dataset = LeRobotDataset(repo_id=repo_id, root=dataset_root, video_backend="pyav")
    log_message(logger, f"📂 Loaded dataset: {repo_id} ({dataset.num_episodes} episodes, {dataset.num_frames} frames)")
    log_message(logger, f"🗑️  Deleting episodes: {episode_indices}")

    tmp_repo_id = f"{repo_id}_tmp_delete"
    tmp_root = dataset_root.parent / f"{dataset_root.name}_tmp_delete"

    try:
        new_dataset = delete_episodes(
            dataset=dataset,
            episode_indices=episode_indices,
            output_dir=tmp_root,
            repo_id=tmp_repo_id,
        )
        log_message(logger, f"✅ New dataset has {new_dataset.num_episodes} episodes, {new_dataset.num_frames} frames")

        # Replace original with the new dataset
        shutil.rmtree(dataset_root)
        tmp_root.rename(dataset_root)
        log_message(logger, f"✅ Dataset at {dataset_root} updated in-place.")

        if push_to_hub:
            updated_dataset = LeRobotDataset(repo_id=repo_id, root=dataset_root, video_backend="pyav")
            log_message(logger, f"🚀 Pushing updated dataset '{repo_id}' to Hugging Face Hub...")
            updated_dataset.push_to_hub(tags=["TeLeRobot"])
            log_message(logger, f"✅ Dataset '{repo_id}' pushed successfully.")
    except Exception:
        # Clean up temp dir on failure
        if tmp_root.exists():
            shutil.rmtree(tmp_root)
        raise
