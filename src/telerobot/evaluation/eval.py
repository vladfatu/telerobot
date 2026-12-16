import threading
import time
from copy import copy

import torch

from lerobot.common.control_utils import predict_action
from lerobot.configs.policies import PreTrainedConfig
from lerobot.policies.factory import get_policy_class, make_pre_post_processors
from lerobot.policies.utils import make_robot_action, prepare_observation_for_inference
from lerobot.processor import make_default_processors
from lerobot.utils.constants import OBS_STR
from lerobot.utils.device_utils import get_safe_torch_device
from lerobot.utils.feature_utils import build_dataset_frame, hw_to_dataset_features
from lerobot.utils.robot_utils import precise_sleep

from telerobot.config import load_robot
from telerobot.logger import log_message


def run_eval(args, logger):
    """Load a trained policy and run it on the real robot."""
    log_message(logger, f"Loading policy from '{args.policy}'...")
    config = PreTrainedConfig.from_pretrained(args.policy)
    if args.device:
        config.device = args.device
    policy_cls = get_policy_class(config.type)
    policy = policy_cls.from_pretrained(args.policy, config=config)

    preprocessor, postprocessor = make_pre_post_processors(
        policy_cfg=config,
        pretrained_path=args.policy,
        preprocessor_overrides={
            "device_processor": {"device": config.device},
        },
    )

    device = get_safe_torch_device(config.device)

    use_rtc = args.rtc
    if use_rtc:
        from lerobot.policies.rtc.configuration_rtc import RTCConfig
        from lerobot.configs.types import RTCAttentionSchedule

        schedule_map = {
            "linear": RTCAttentionSchedule.LINEAR,
            "exp": RTCAttentionSchedule.EXP,
            "ones": RTCAttentionSchedule.ONES,
            "zeros": RTCAttentionSchedule.ZEROS,
        }
        policy.config.rtc_config = RTCConfig(
            enabled=True,
            execution_horizon=args.rtc_execution_horizon,
            max_guidance_weight=args.rtc_guidance_weight,
            prefix_attention_schedule=schedule_map[args.rtc_schedule],
        )
        policy.init_rtc_processor()
        log_message(
            logger,
            f"Policy loaded ({config.type}), device={device}, RTC enabled "
            f"(horizon={args.rtc_execution_horizon}, weight={args.rtc_guidance_weight}, schedule={args.rtc_schedule}).",
        )
    else:
        log_message(logger, f"Policy loaded ({config.type}), device={device}.")

    robot, cfg = load_robot(args.config)
    robot.connect()

    if not robot.is_connected:
        raise ValueError("Robot is not connected!")

    if args.fps is not None:
        cfg.fps = args.fps

    _, robot_action_processor, robot_observation_processor = (
        make_default_processors()
    )
    obs_features = hw_to_dataset_features(robot.observation_features, OBS_STR)
    ds_features = {**obs_features, **hw_to_dataset_features(robot.action_features, "action")}

    try:
        for ep in range(args.n_episodes):
            if ep > 0:
                input("Reset the scene, then press Enter to start the next episode...")
            duration = f"{args.episode_time_s:.0f}s" if args.episode_time_s else "until Ctrl-C"
            log_message(logger, f"Episode {ep + 1}/{args.n_episodes} ({duration}) — press Ctrl-C to stop.")
            policy.reset()
            preprocessor.reset()
            postprocessor.reset()

            if use_rtc:
                _run_episode_rtc(
                    ep, args, cfg, robot, ds_features,
                    policy, preprocessor, postprocessor, device,
                    robot_observation_processor, robot_action_processor,
                    logger,
                )
            else:
                _run_episode(
                    ep, args, cfg, robot, ds_features,
                    policy, preprocessor, postprocessor, device,
                    robot_observation_processor, robot_action_processor,
                    logger,
                )

    except KeyboardInterrupt:
        log_message(logger, "\nEval interrupted.")
    finally:
        robot.disconnect()


def _episode_done(t_start, episode_time_s):
    return episode_time_s is not None and time.perf_counter() - t_start >= episode_time_s


def _run_episode(
    ep, args, cfg, robot, ds_features,
    policy, preprocessor, postprocessor, device,
    robot_observation_processor, robot_action_processor,
    logger,
):
    step = 0
    t_start = time.perf_counter()
    while not _episode_done(t_start, args.episode_time_s):
        t0 = time.perf_counter()

        obs = robot.get_observation()
        obs_processed = robot_observation_processor(obs)
        observation_frame = build_dataset_frame(ds_features, obs_processed, prefix=OBS_STR)

        t_infer_start = time.perf_counter()
        action_values = predict_action(
            observation=observation_frame,
            policy=policy,
            device=device,
            preprocessor=preprocessor,
            postprocessor=postprocessor,
            use_amp=policy.config.use_amp,
            task=args.task,
            robot_type=robot.robot_type,
        )
        t_infer = time.perf_counter() - t_infer_start

        robot_action = make_robot_action(action_values, ds_features)
        action_to_send = robot_action_processor((robot_action, obs))
        robot.send_action(action_to_send)

        t_loop = time.perf_counter() - t0
        step += 1
        if step % 100 == 0:
            log_message(
                logger,
                f"[ep {ep + 1} step {step:4d}] infer={t_infer * 1000:.1f}ms  loop={t_loop * 1000:.1f}ms  hz={1.0 / t_loop:.1f}",
            )

        precise_sleep(max(1.0 / cfg.fps - (time.perf_counter() - t0), 0.0))


def _run_episode_rtc(
    ep, args, cfg, robot, ds_features,
    policy, preprocessor, postprocessor, device,
    robot_observation_processor, robot_action_processor,
    logger,
):
    from lerobot.policies.rtc.action_queue import ActionQueue

    action_queue = ActionQueue(policy.config.rtc_config)
    infer_time = 0.0
    infer_error: BaseException | None = None

    def _run_chunk_inference(observation_frame, index_at_start, est_delay):
        nonlocal infer_error
        try:
            _infer_chunk(observation_frame, index_at_start, est_delay)
        except BaseException as e:  # surfaced to the control loop below
            infer_error = e

    def _infer_chunk(observation_frame, index_at_start, est_delay):
        nonlocal infer_time
        prev_actions = action_queue.get_left_over()
        t_s = time.perf_counter()
        obs_inf = copy(observation_frame)
        obs_inf = prepare_observation_for_inference(obs_inf, device, args.task, robot.robot_type)
        obs_inf = preprocessor(obs_inf)
        chunk = policy.predict_action_chunk(
            obs_inf,
            inference_delay=est_delay,
            prev_chunk_left_over=prev_actions,
        )
        infer_time = time.perf_counter() - t_s
        chunk = chunk.squeeze(0).cpu()  # (n_action_steps, action_dim)
        original_actions = chunk
        processed = torch.stack([postprocessor(chunk[i : i + 1]).squeeze(0) for i in range(chunk.shape[0])])
        real_delay = action_queue.get_action_index() - index_at_start
        action_queue.merge(
            original_actions,
            processed,
            real_delay,
            action_index_before_inference=index_at_start,
        )

    # First inference: synchronous, no delay
    obs = robot.get_observation()
    obs_processed = robot_observation_processor(obs)
    observation_frame = build_dataset_frame(ds_features, obs_processed, prefix=OBS_STR)
    _infer_chunk(observation_frame, 0, 0)

    infer_thread = None
    step = 0
    t_start = time.perf_counter()
    while not _episode_done(t_start, args.episode_time_s):
        t0 = time.perf_counter()
        if infer_error is not None:
            raise RuntimeError("Background RTC inference failed") from infer_error

        obs = robot.get_observation()
        obs_processed = robot_observation_processor(obs)
        observation_frame = build_dataset_frame(ds_features, obs_processed, prefix=OBS_STR)

        # Start background inference when queue is low
        if action_queue.qsize() <= policy.config.rtc_config.execution_horizon:
            if infer_thread is None or not infer_thread.is_alive():
                est_delay = max(0, round(infer_time * cfg.fps))
                idx = action_queue.get_action_index()
                infer_thread = threading.Thread(
                    target=_run_chunk_inference,
                    args=(observation_frame, idx, est_delay),
                    daemon=True,
                )
                infer_thread.start()

        # If queue is exhausted, wait for background inference to finish
        if action_queue.empty() and infer_thread is not None:
            infer_thread.join()
            if infer_error is not None:
                raise RuntimeError("Background RTC inference failed") from infer_error

        action_values = action_queue.get()
        if action_values is None:
            continue

        # The queue returns one unbatched action. LeRobot removes the batch axis.
        robot_action = make_robot_action(action_values.unsqueeze(0), ds_features)
        action_to_send = robot_action_processor((robot_action, obs))
        robot.send_action(action_to_send)

        t_loop = time.perf_counter() - t0
        step += 1
        if step % 100 == 0:
            log_message(
                logger,
                f"[ep {ep + 1} step {step:4d}] infer={infer_time * 1000:.1f}ms  loop={t_loop * 1000:.1f}ms  hz={1.0 / t_loop:.1f}  queue={action_queue.qsize()}",
            )

        precise_sleep(max(1.0 / cfg.fps - (time.perf_counter() - t0), 0.0))

    # Don't let an in-flight chunk inference overlap with the next episode's policy.reset()
    if infer_thread is not None:
        infer_thread.join()
