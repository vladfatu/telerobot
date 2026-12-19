import argparse
import json
import time
from pathlib import Path

from lerobot.utils.robot_utils import precise_sleep
from lerobot.utils.rerun_visualization import init_rerun, log_rerun_data

from telerobot.config import load_robot
from telerobot.controller import build_controller
from telerobot.dataset import setup_dataset, end_active_episode, record_step, finalize_dataset, delete_episodes_from_dataset
from telerobot.logger import get_logger, log_message, maybe_log_loop_timing
from telerobot.server import setup_webxr_server, setup_websocket_server


def run_eval(args, logger):
    from telerobot.evaluation.eval import run_eval as _run_eval
    _run_eval(args, logger)

# Resolve default config path relative to the project root (two levels up from this file)
DEFAULT_CONFIG_PATH = str(Path(__file__).parent.parent.parent / "config.yaml")


def main():
    logger = get_logger()

    parser = argparse.ArgumentParser(description="Telerobot — VR teleoperation for SO-ARM101 and reBot B601 arms")
    subparsers = parser.add_subparsers(dest="command")

    # --- run (default) ---
    run_parser = subparsers.add_parser("run", help="Start the VR teleoperation loop")
    run_parser.add_argument(
        "-c", "--config",
        default=DEFAULT_CONFIG_PATH,
        help=f"Path to YAML config file (default: {DEFAULT_CONFIG_PATH})",
    )

    # --- delete-episodes ---
    del_parser = subparsers.add_parser("delete-episodes", help="Delete episodes from a dataset")
    del_parser.add_argument(
        "--repo-id", required=True,
        help="Repository ID of the dataset (e.g. 'user/dataset-name')",
    )
    del_parser.add_argument(
        "--episodes", required=True,
        help='Episode indices to delete as a JSON list, e.g. "[0, 2, 5]"',
    )
    del_parser.add_argument(
        "--root", default=None,
        help="Optional root directory override for the dataset",
    )
    del_parser.add_argument(
        "--push-to-hub", action="store_true", default=False,
        help="Push the updated dataset to the Hugging Face Hub after deletion",
    )

    # --- eval ---
    eval_parser = subparsers.add_parser("eval", help="Evaluate a trained policy on the real robot")
    eval_parser.add_argument(
        "--policy", required=True,
        help="Path to a local policy directory or Hugging Face repo ID (e.g. 'user/my-act-policy')",
    )
    eval_parser.add_argument(
        "-c", "--config",
        default=DEFAULT_CONFIG_PATH,
        help=f"Path to YAML config file (default: {DEFAULT_CONFIG_PATH})",
    )
    eval_parser.add_argument(
        "--n-episodes", type=int, default=1,
        help="Number of evaluation episodes to run (default: 1)",
    )
    eval_parser.add_argument(
        "--episode-time-s", type=float, default=None,
        help="Duration of each episode in seconds (default: run until Ctrl-C; required when --n-episodes > 1)",
    )
    eval_parser.add_argument(
        "--task", default=None,
        help="Optional task description string passed to the policy (used by language-conditioned policies)",
    )
    eval_parser.add_argument(
        "--device", default=None,
        help="Device override for inference, e.g. 'cpu', 'cuda', or 'mps' (defaults to the policy's saved device)",
    )
    eval_parser.add_argument(
        "--fps", type=int, default=None,
        help="Override the action execution rate in Hz (defaults to the robot config's fps)",
    )
    eval_parser.add_argument(
        "--rtc", action="store_true", default=False,
        help="Enable Real-Time Chunking (RTC) for flow-matching policies such as SmolVLA, Pi0, Pi0.5",
    )
    # RTC options (requires --rtc)
    eval_parser.add_argument(
        "--rtc-execution-horizon", type=int, default=10,
        help="RTC: number of steps to blend with the previous chunk (default: 10)",
    )
    eval_parser.add_argument(
        "--rtc-guidance-weight", type=float, default=10.0,
        help="RTC: guidance weight for consistency enforcement (default: 10.0)",
    )
    eval_parser.add_argument(
        "--rtc-schedule", default="exp",
        choices=["linear", "exp", "ones", "zeros"],
        help="RTC: prefix attention schedule (default: exp)",
    )

    args = parser.parse_args()

    # Default to "run" when no subcommand is given (backward-compatible)
    if args.command is None:
        args = run_parser.parse_args()
        args.command = "run"

    if args.command == "delete-episodes":
        episode_indices = json.loads(args.episodes)
        if not isinstance(episode_indices, list) or not all(isinstance(i, int) for i in episode_indices):
            parser.error("--episodes must be a JSON list of integers, e.g. '[0, 2, 5]'")
        delete_episodes_from_dataset(
            repo_id=args.repo_id,
            episode_indices=episode_indices,
            root=args.root,
            push_to_hub=args.push_to_hub,
            logger=logger,
        )
        return

    if args.command == "eval":
        if args.n_episodes > 1 and args.episode_time_s is None:
            parser.error("--episode-time-s is required when --n-episodes > 1")
        run_eval(args, logger)
        return

    # --- run command ---

    config_path = getattr(args, "config", DEFAULT_CONFIG_PATH)
    duo_robot, cfg = load_robot(config_path)

    camera_server = setup_webxr_server(duo_robot, logger, dataset_configured=cfg.dataset is not None, sim=cfg.sim)
    teleop_device = setup_websocket_server()

    controller = build_controller(duo_robot, cfg)
    dataset = setup_dataset(duo_robot, cfg, logger)

    camera_keys = {name: name for name in duo_robot.cameras}
    if not cfg.sim and len(cfg.arms) == 2:
        # Bimanual followers prefix per-arm observation keys only.
        camera_keys = {name: f"{side}_{name}" for side, arm in cfg.arms.items() for name in arm.cameras}

    recording = False
    finalized_dataset = False
    push_to_hub = cfg.dataset.push_to_hub if cfg.dataset else False

    try:
        if controller.gravity:
            log_message(logger, "reBot gravity compensation enabled. Keep the arm supported during startup.")
        duo_robot.connect()

        # Init rerun viewer (optional)
        if cfg.use_rerun:
            init_rerun(session_name="vr_lerobot_teleop")

        if not duo_robot.is_connected or not teleop_device.is_connected:
            raise ValueError("Robot or teleop is not connected!")

        controller.capture_initial_observations()

        log_message(logger, "Starting teleop loop. Connect your VR headset to teleoperate the robot...")
        loop_count = 0
        reset_active = False

        while True:
            t0 = time.perf_counter()
            t_control = t_rerun = t_dataset = None  # TODO: Remove timing debug

            if cfg.sim:
                duo_robot.step()

            # Get teleop action
            vr_obs = teleop_device.last_observation
            result = None
            camera_frames = {}

            if vr_obs is not None:
                action_str = vr_obs.get('action', 'none')

                # The headset repeats the action until the button timer expires.
                reset_requested = action_str == 'reset'
                reset_started = reset_requested and not reset_active
                reset_active = reset_requested

                # Start once, then keep processing fresh poses during the button timer.
                if reset_started:
                    controller.reset()

                if action_str == 'start_episode' and not recording:
                    # Begin a new recording episode (no-op if already recording)
                    log_message(logger, f"🔴 Recording episode {dataset.num_episodes if dataset else '?'}...")
                    recording = True
                    finalized_dataset = False
                elif action_str == 'stop_episode' and recording:
                    controller.reset()
                    # End the current recording episode
                    end_active_episode(dataset, logger)
                    recording = False
                elif action_str == 'save_dataset' and not finalized_dataset:
                    # Finalize and save the entire dataset
                    finalize_dataset(dataset, push_to_hub, logger)
                    # Re-initialize the dataset so the same object can accept new episodes.
                    # Without this, dataset._is_finalized=True causes the next finalize()
                    # to be a no-op, silently dropping all subsequently-recorded frames.
                    dataset = setup_dataset(duo_robot, cfg, logger)
                    recording = False
                    finalized_dataset = True
                elif all(vr_obs.get(side) is not None for side in cfg.arms):
                    resetting = bool(controller.reset_targets)
                    result = controller.process_vr_observation(vr_obs)
                    t_control = time.perf_counter()  # TODO: Remove timing debug

                    if result is not None:
                        obs, action = result

                        # Collect camera frames from observation (avoids double camera read)
                        camera_frames = {name: obs[key] for name, key in camera_keys.items() if key in obs}

                        if cfg.use_rerun:
                            log_rerun_data(observation=obs, action=action)

                        t_rerun = time.perf_counter()  # TODO: Remove timing debug

                        if recording and not reset_requested and not resetting:
                            record_step(dataset, cfg, obs, action)

            if result is None:
                controller.hold()

            # Always stream cameras — reuse obs frames when available, otherwise read directly
            for cam_name, cam in duo_robot.cameras.items():
                frame = camera_frames.get(cam_name)
                if frame is None:
                    frame = cam.async_read()
                # MuJoCo observations are RGB. The streaming tracks accept BGR.
                camera_server.update_camera_frame(cam_name, frame[:, :, ::-1] if cfg.sim else frame)
            if cfg.sim:
                camera_server.simulation_track.update_frame(duo_robot.render("overview")[:, :, ::-1])

            t_camera = time.perf_counter()  # TODO: Remove timing debug

            loop_count += 1
            maybe_log_loop_timing(logger, loop_count, t0, t_control, t_rerun, t_camera)

            precise_sleep(max(1.0 / cfg.fps - (time.perf_counter() - t0), 0.0))

    except KeyboardInterrupt:
        log_message(logger, "\nStopping teleop...")
    finally:
        if duo_robot.is_connected:
            duo_robot.disconnect()
        # Skip pushing to Hub if save_dataset already did it and no new episodes
        # were recorded since then (finalized_dataset=True means no start_episode fired).
        finalize_dataset(dataset, push_to_hub and not finalized_dataset, logger)


if __name__ == "__main__":
    main()
