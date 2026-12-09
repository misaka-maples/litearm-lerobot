#!/usr/bin/env python3
"""Record a LiteArm teleop episode into a LeRobotDataset (no cameras).

Uses LeRobot's ``hw_to_dataset_features`` and ``build_dataset_frame`` so the
recorded dataset layout matches ``lerobot-record`` and ``lerobot-train``.
"""
import argparse
import time
from pathlib import Path

from lerobot.datasets.lerobot_dataset import LeRobotDataset
from lerobot.datasets.utils import build_dataset_frame, hw_to_dataset_features
from lerobot.utils.constants import ACTION, OBS_STR

from litearm_lerobot import LiteArmRobot, LiteArmRobotConfig, joint_names_for


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", default=None,
                    help="CDC port (default: auto-detect)")
    ap.add_argument("--repo-id", default="litearm_demo", help="dataset repo id")
    ap.add_argument("--root", default="data", help="dataset root directory")
    ap.add_argument("--fps", type=int, default=30, help="recording frequency")
    ap.add_argument("--task", default="push", help="task label")
    ap.add_argument("--episodes", type=int, default=1, help="number of episodes")
    ap.add_argument("--episode-length", type=int, default=50,
                    help="frames per episode")
    args = ap.parse_args()

    cfg = LiteArmRobotConfig(port=args.port)
    with LiteArmRobot(cfg) as robot:
        obs_features = hw_to_dataset_features(
            robot.observation_features, OBS_STR, use_video=False
        )
        act_features = hw_to_dataset_features(
            robot.action_features, ACTION, use_video=False
        )
        features = {**obs_features, **act_features}

        dataset_root = Path(args.root) / args.repo_id
        if dataset_root.exists():
            raise SystemExit(
                f"dataset already exists: {dataset_root} — pick a new --repo-id "
                f"or delete the directory to re-record."
            )
        dataset = LeRobotDataset.create(
            repo_id=args.repo_id,
            fps=args.fps,
            root=dataset_root,
            robot_type=robot.name,
            features=features,
            use_videos=False,
        )
        print(f"dataset: {dataset}")
        names = joint_names_for(robot.config.num_joints)

        for episode in range(args.episodes):
            print(f"--- episode {episode}/{args.episodes}: move the arm ... ---")
            dataset.episode_buffer = dataset.create_episode_buffer()
            for _ in range(args.episode_length):
                obs = robot.get_observation()
                action = {k: obs[k] for k in names}
                sent = robot.send_action(action)
                frame = {
                    **build_dataset_frame(obs_features, obs, prefix=OBS_STR),
                    **build_dataset_frame(act_features, sent, prefix=ACTION),
                    "task": args.task,
                }
                dataset.add_frame(frame)
                time.sleep(1.0 / args.fps)
            dataset.save_episode()
            print(f"--- episode {episode} saved ---")


if __name__ == "__main__":
    main()
