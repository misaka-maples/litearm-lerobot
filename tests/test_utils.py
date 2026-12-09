"""Tests for the LeRobot integration helper (register)."""
from __future__ import annotations

import litearm

from litearm_lerobot import (
    LiteArmGripCameraRobot,
    LiteArmGripCameraRobotConfig,
    LiteArmLeader,
    LiteArmLeaderConfig,
    LiteArmRobot,
    LiteArmRobotConfig,
    LiteGripOptions,
    register,
)


def test_register_is_idempotent():
    import lerobot.processor  # noqa: F401
    from lerobot.robots import utils as robot_utils
    from lerobot.teleoperators import utils as teleop_utils

    register()
    patched_robot = robot_utils.make_robot_from_config
    patched_teleop = teleop_utils.make_teleoperator_from_config
    assert getattr(patched_robot, "_litearm_registered", False) is True
    assert getattr(patched_teleop, "_litearm_registered", False) is True
    register()  # second call must not break anything
    assert robot_utils.make_robot_from_config is patched_robot
    assert teleop_utils.make_teleoperator_from_config is patched_teleop


def test_register_returns_litearm_devices(monkeypatch, tmp_path):
    from lerobot.cameras.opencv import OpenCVCameraConfig
    import lerobot.processor  # noqa: F401
    from lerobot.robots import utils as robot_utils
    from lerobot.teleoperators import utils as teleop_utils

    from conftest import FakeArm

    monkeypatch.setattr(litearm, "Arm", lambda *a, **kw: FakeArm())
    register()

    robot = robot_utils.make_robot_from_config(LiteArmRobotConfig())
    assert isinstance(robot, LiteArmRobot)

    grip_cam = robot_utils.make_robot_from_config(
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

    leader = teleop_utils.make_teleoperator_from_config(LiteArmLeaderConfig())
    assert isinstance(leader, LiteArmLeader)


def test_register_falls_through_for_other_types(monkeypatch):
    import lerobot.processor  # noqa: F401
    from lerobot.robots import utils as robot_utils
    from lerobot.teleoperators import utils as teleop_utils

    sentinel_robot = object()
    sentinel_teleop = object()

    monkeypatch.setattr(robot_utils, "make_robot_from_config", lambda cfg: sentinel_robot)
    monkeypatch.setattr(
        teleop_utils, "make_teleoperator_from_config", lambda cfg: sentinel_teleop
    )
    register()

    class _OtherConfig:
        type = "so100_follower"

    assert robot_utils.make_robot_from_config(_OtherConfig()) is sentinel_robot
    assert teleop_utils.make_teleoperator_from_config(_OtherConfig()) is sentinel_teleop
