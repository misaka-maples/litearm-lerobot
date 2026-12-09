"""litearm-lerobot: LeRobot robot and teleoperator plugins for LiteArm and LiteGrip.

Wraps **litearm-python**'s direct USB CDC client behind LeRobot's ``Robot`` and
``Teleoperator`` interfaces, with optional LiteGrip CAN gripper and camera
support. There is no litearm-server in this path.

This package deliberately defines no ``__version__``. The git tag is the only
source of truth for the version (``AGENTS.md`` §3); a literal here would be a
second copy that ``semantic-release`` never rewrites, so it could only drift.
For the installed distribution's version use
``importlib.metadata.version("lerobot_robot_litearm")``; for the code you
actually have, use the git commit.
"""

from .config import LiteArmRobotConfig, joint_names_for
from .grip_camera_robot import (
    ACTION_NAMES,
    GRIPPER_ACTION_NAME,
    JOINT_ACTION_NAMES,
    LiteArmGripCameraRobot,
    LiteArmGripCameraRobotConfig,
)
from .gripper import (
    GRIPPER_FEATURE,
    GripperError,
    GripperSample,
    LiteGripController,
    LiteGripOptions,
)
from .robot import LiteArmRobot
from .teleop import LiteArmLeader, LiteArmLeaderConfig
from .utils import register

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
