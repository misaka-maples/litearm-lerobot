"""LeRobot adapter for a LiteArm, a LiteGrip, and exactly one camera.

The arm follows position targets through ``LiteArmRobot``'s background servo
loop, and the gripper is commanded through ``LiteGripController``. This
adapter enforces the strict 8-D policy deployment contract (7 joints +
``gripper.pos`` + 1 camera) and requires explicit opt-in for both actuators.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict

from lerobot.cameras.utils import make_cameras_from_configs
from lerobot.robots.config import RobotConfig

from .config import LiteArmRobotConfig, joint_names_for
from .gripper import GRIPPER_FEATURE
from .robot import LiteArmRobot

JOINT_ACTION_NAMES = joint_names_for(7)
GRIPPER_ACTION_NAME = GRIPPER_FEATURE
ACTION_NAMES = (*JOINT_ACTION_NAMES, GRIPPER_ACTION_NAME)


@RobotConfig.register_subclass("litearm_grip_camera")
@dataclass(kw_only=True)
class LiteArmGripCameraRobotConfig(LiteArmRobotConfig):
    """Configure a seven-joint LiteArm, one LiteGrip, and one camera.

    This adapter exists to run a trained policy; it has no hand-guided mode.
    ``enable_on_connect`` and ``gripper.enabled`` must agree, and a connected
    session requires both to be true.
    """

    #: Override the base driver's motion-on-connect default. Policy deployment
    #: must opt in explicitly for both actuators.
    enable_on_connect: bool = False

    def validate(self) -> None:
        super().validate()
        if self.num_joints != 7:
            raise ValueError(
                "litearm_grip_camera has a fixed seven-joint contract; "
                f"received num_joints={self.num_joints}"
            )
        if self.enable_on_connect != self.gripper.enabled:
            raise ValueError(
                "policy motion must enable the arm and gripper together; "
                "set enable_on_connect and gripper.enabled to the same value"
            )
        if len(self.cameras) != 1:
            raise ValueError(
                "litearm_grip_camera requires exactly one camera; "
                f"received {len(self.cameras)}"
            )
        if (self.gripper.calibration_file is None) == (self.gripper.mount is None):
            raise ValueError(
                "configure exactly one gripper calibration source: "
                "calibration_file or mount"
            )
        if not str(self.gripper.channel).strip():
            raise ValueError("gripper.channel must not be empty")


class LiteArmGripCameraRobot(LiteArmRobot):
    """Expose the training-time 8-D state/action contract to LeRobot 0.4."""

    name = "litearm_grip_camera"
    config_class = LiteArmGripCameraRobotConfig

    def _build_cameras(self, camera_configs: Dict[str, Any]) -> Dict[str, Any]:
        return make_cameras_from_configs(camera_configs) if camera_configs else {}

    @property
    def is_enabled(self) -> bool:
        return super().is_enabled and self._gripper is not None

    def connect(self, calibrate: bool = True) -> None:
        if self._fully_connected:
            return
        self.config.validate()
        if not (self.config.enable_on_connect and self.config.gripper.enabled):
            raise RuntimeError(
                "litearm_grip_camera is a policy adapter; set enable_on_connect and "
                "gripper.enabled to true to drive the arm and gripper"
            )
        super().connect(calibrate=calibrate)

    def __str__(self) -> str:
        return f"{self.id} LiteArmGripCameraRobot"
