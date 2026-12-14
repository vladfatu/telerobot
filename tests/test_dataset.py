"""Exercise LeRobot's recording API locally, without hardware or a Hub account."""

import logging
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import numpy as np
from lerobot.datasets.lerobot_dataset import LeRobotDataset

from telerobot.config import DatasetConfig, RobotConfig
from telerobot.dataset import end_active_episode, finalize_dataset, record_step, setup_dataset


class DatasetTests(unittest.TestCase):
    def test_record_resume_and_read_video(self):
        logger = logging.getLogger(__name__)
        robot = SimpleNamespace(
            name="test_arm",
            action_features={"joint.pos": float},
            observation_features={"joint.pos": float, "main": (64, 64, 3)},
        )
        with TemporaryDirectory() as tmp:
            root = Path(tmp) / "recording"
            dataset = DatasetConfig(repo_id="local/test", single_task="move", root=str(root))
            cfg = RobotConfig(id="test", fps=30, cameras={}, arms={}, dataset=dataset)
            for episode in range(2):
                writer = setup_dataset(robot, cfg, logger)
                try:
                    for step in range(5):
                        action = {"joint.pos": float(episode + step)}
                        image = np.full((64, 64, 3), episode * 100 + step, dtype=np.uint8)
                        record_step(writer, cfg, {**action, "main": image}, action)
                    end_active_episode(writer, logger)
                finally:
                    finalize_dataset(writer, push_to_hub=False, logger=logger)

            reader = LeRobotDataset(dataset.repo_id, root=root, video_backend="pyav")
            self.assertEqual((reader.num_episodes, reader.num_frames), (2, 10))
            self.assertEqual(reader[0]["action"].item(), 0)
            last = reader[9]
            self.assertEqual(last["action"].item(), 5)
            self.assertEqual(tuple(last["observation.images.main"].shape), (3, 64, 64))
