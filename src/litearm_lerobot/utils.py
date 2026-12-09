"""Integration helpers for the LeRobot toolchain."""
from __future__ import annotations


def register() -> None:
    """Register LiteArm robots and teleoperators with LeRobot factories.

    In ``lerobot >= 0.4``, installing this package (``lerobot_robot_litearm``)
    already enables automatic plugin discovery via
    ``register_third_party_plugins()`` and ``make_device_from_device_class()``.
    Calling ``register()`` remains supported for older LeRobot versions or
    custom Python entrypoints that do not run third-party plugin discovery.

    Idempotent: repeated calls are safe.
    """
    from .config import LiteArmRobotConfig  # noqa: F401
    from .grip_camera_robot import LiteArmGripCameraRobotConfig  # noqa: F401
    from .teleop import LiteArmLeaderConfig  # noqa: F401

    import lerobot.processor  # noqa: F401
    import lerobot.robots.utils as robot_utils
    import lerobot.teleoperators.utils as teleop_utils

    original_robot = robot_utils.make_robot_from_config
    if not getattr(original_robot, "_litearm_registered", False):
        def patched_robot(config):
            kind = getattr(config, "type", None)
            if kind == "litearm":
                from .robot import LiteArmRobot

                return LiteArmRobot(config)
            if kind == "litearm_grip_camera":
                from .grip_camera_robot import LiteArmGripCameraRobot

                return LiteArmGripCameraRobot(config)
            return original_robot(config)

        patched_robot._litearm_registered = True  # type: ignore[attr-defined]
        patched_robot._litearm_grip_camera_registered = True  # type: ignore[attr-defined]
        robot_utils.make_robot_from_config = patched_robot

    original_teleop = teleop_utils.make_teleoperator_from_config
    if not getattr(original_teleop, "_litearm_registered", False):
        def patched_teleop(config):
            if getattr(config, "type", None) == "litearm_leader":
                from .teleop import LiteArmLeader

                return LiteArmLeader(config)
            return original_teleop(config)

        patched_teleop._litearm_registered = True  # type: ignore[attr-defined]
        teleop_utils.make_teleoperator_from_config = patched_teleop
