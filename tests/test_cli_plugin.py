"""Tests for native LeRobot CLI plugin discovery, draccus parsing, and datasets."""
from __future__ import annotations

import re
import tomllib
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import draccus
from lerobot.cameras.opencv.configuration_opencv import OpenCVCameraConfig  # noqa: F401
from lerobot.datasets.utils import build_dataset_frame, hw_to_dataset_features
import lerobot.processor  # noqa: F401
from lerobot.robots.config import RobotConfig
from lerobot.robots.utils import make_robot_from_config
from lerobot.teleoperators.config import TeleoperatorConfig
from lerobot.teleoperators.utils import make_teleoperator_from_config
from lerobot.utils.constants import ACTION, OBS_STR

import lerobot_robot_litearm
from litearm_lerobot import (
    LiteArmGripCameraRobot,
    LiteArmGripCameraRobotConfig,
    LiteArmLeader,
    LiteArmLeaderConfig,
    LiteArmRobot,
    LiteArmRobotConfig,
    LiteGripOptions,
)


def test_pyproject_uses_lerobot_robot_plugin_prefix():
    pyproject = Path(__file__).resolve().parents[1] / "pyproject.toml"
    data = tomllib.loads(pyproject.read_text(encoding="utf-8"))
    name = data["project"]["name"]
    assert name == "lerobot_robot_litearm"
    assert name.startswith("lerobot_robot_")


def test_plugin_shim_exports_all_classes_without_hardcoded_version():
    for sym in (
        "LiteArmRobot",
        "LiteArmRobotConfig",
        "LiteArmGripCameraRobot",
        "LiteArmGripCameraRobotConfig",
        "LiteArmLeader",
        "LiteArmLeaderConfig",
    ):
        assert hasattr(lerobot_robot_litearm, sym)

    shim_dir = Path(lerobot_robot_litearm.__file__).parent
    hardcoded = re.compile(r"""^\s*(?:__version__|VERSION|version)\s*=\s*["']\d+\.\d+""", re.M)
    for py in shim_dir.rglob("*.py"):
        assert not hardcoded.search(py.read_text(encoding="utf-8"))


def test_native_factories_instantiate_without_register(tmp_path):
    assert "litearm" in RobotConfig.get_known_choices()
    assert "litearm_grip_camera" in RobotConfig.get_known_choices()
    assert "litearm_leader" in TeleoperatorConfig.get_known_choices()

    robot = make_robot_from_config(LiteArmRobotConfig())
    assert isinstance(robot, LiteArmRobot)

    grip_cam = make_robot_from_config(
        LiteArmGripCameraRobotConfig(
            cameras={
                "wrist": OpenCVCameraConfig(
                    index_or_path=0, fps=30, width=640, height=480
                )
            },
            enable_on_connect=True,
            gripper=LiteGripOptions(
                enabled=True,
                calibration_file=str(tmp_path / "cal.json"),
            ),
        )
    )
    assert isinstance(grip_cam, LiteArmGripCameraRobot)

    teleop = make_teleoperator_from_config(LiteArmLeaderConfig())
    assert isinstance(teleop, LiteArmLeader)


def test_draccus_parses_lerobot_cli_args():
    @dataclass
    class _CliRoot:
        robot: RobotConfig
        teleop: Optional[TeleoperatorConfig] = None

    parsed = draccus.parse(
        _CliRoot,
        args=[
            "--robot.type=litearm",
            "--robot.id=follower_0",
            "--robot.port=/dev/ttyACM0",
            "--robot.gripper.enabled=true",
            "--robot.gripper.channel=can1",
            "--robot.cameras={front: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 30}}",
            "--teleop.type=litearm_leader",
            "--teleop.id=leader_0",
            "--teleop.port=/dev/ttyACM1",
            "--teleop.gripper_enabled=true",
        ],
    )
    assert isinstance(parsed.robot, LiteArmRobotConfig)
    assert parsed.robot.port == "/dev/ttyACM0"
    assert parsed.robot.gripper.enabled is True
    assert parsed.robot.gripper.channel == "can1"
    assert "front" in parsed.robot.cameras
    assert isinstance(parsed.teleop, LiteArmLeaderConfig)
    assert parsed.teleop.port == "/dev/ttyACM1"
    assert parsed.teleop.gripper_enabled is True


def test_dataset_feature_pipeline_and_leader_action_compatibility():
    robot_arm = LiteArmRobot(LiteArmRobotConfig())
    obs_ds = hw_to_dataset_features(robot_arm.observation_features, OBS_STR, use_video=False)
    act_ds = hw_to_dataset_features(robot_arm.action_features, ACTION, use_video=False)
    assert obs_ds["observation.state"]["shape"] == (7,)
    assert act_ds["action"]["shape"] == (7,)

    leader = LiteArmLeader(LiteArmLeaderConfig())
    assert set(leader.action_features) == set(robot_arm.action_features)

    # Round-trip with gripper + camera
    robot_full = LiteArmRobot(
        LiteArmRobotConfig(
            cameras={
                "front": OpenCVCameraConfig(index_or_path=0, width=640, height=480, fps=30)
            },
            gripper=LiteGripOptions(enabled=True),
        )
    )
    leader_full = LiteArmLeader(LiteArmLeaderConfig(gripper_enabled=True))
    assert set(leader_full.action_features) == set(robot_full.action_features)

    obs_full_ds = hw_to_dataset_features(
        robot_full.observation_features, OBS_STR, use_video=True
    )
    act_full_ds = hw_to_dataset_features(
        robot_full.action_features, ACTION, use_video=True
    )
    assert obs_full_ds["observation.state"]["shape"] == (8,)
    assert act_full_ds["action"]["shape"] == (8,)
    assert obs_full_ds["observation.images.front"]["shape"] == (480, 640, 3)

    sample_action = {name: 0.1 for name in robot_full.action_features}
    frame = build_dataset_frame(act_full_ds, sample_action, prefix=ACTION)
    assert frame["action"].shape == (8,)
