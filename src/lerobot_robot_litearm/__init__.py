"""LeRobot third-party plugin entrypoint for LiteArm, LiteGrip, and LiteArmLeader.

LeRobot's ``register_third_party_plugins()`` discovers distributions whose name
starts with ``lerobot_robot_`` and imports this package at CLI startup, which
registers ``litearm``, ``litearm_grip_camera``, and ``litearm_leader`` in
Draccus without requiring any manual monkey-patching.
"""
from __future__ import annotations

from litearm_lerobot import (
    ACTION_NAMES,
    GRIPPER_ACTION_NAME,
    GRIPPER_FEATURE,
    JOINT_ACTION_NAMES,
    GripperError,
    GripperSample,
    LiteArmGripCameraRobot,
    LiteArmGripCameraRobotConfig,
    LiteArmLeader,
    LiteArmLeaderConfig,
    LiteArmRobot,
    LiteArmRobotConfig,
    LiteGripController,
    LiteGripOptions,
    joint_names_for,
    register,
)

__all__ = [
    "ACTION_NAMES",
    "GRIPPER_ACTION_NAME",
    "GRIPPER_FEATURE",
    "GripperError",
    "GripperSample",
    "JOINT_ACTION_NAMES",
    "LiteArmGripCameraRobot",
    "LiteArmGripCameraRobotConfig",
    "LiteArmLeader",
    "LiteArmLeaderConfig",
    "LiteArmRobot",
    "LiteArmRobotConfig",
    "LiteGripController",
    "LiteGripOptions",
    "joint_names_for",
    "register",
]
