"""LeRobot teleoperator plugin for a LiteArm leader arm (+ optional gripper trigger).

Connects to a leader LiteArm over USB CDC (``litearm.Arm``), optionally puts it
into firmware zero-gravity drag-teaching mode (``arm.zero_g_start``), and
exposes its measured joint angles as flat LeRobot action dictionaries
(``joint1.pos``..``jointN.pos``, plus optional ``gripper.pos``).
"""
from __future__ import annotations

import logging
import math
import threading
from dataclasses import dataclass
from typing import Any, Dict, Optional

import lerobot.processor  # noqa: F401  # avoid lerobot 0.4.x circular import
from lerobot.teleoperators.config import TeleoperatorConfig
from lerobot.teleoperators.teleoperator import Teleoperator

import litearm

from .config import joint_names_for
from .gripper import GRIPPER_FEATURE
from .servo import hold_at_current

log = logging.getLogger(__name__)


@TeleoperatorConfig.register_subclass("litearm_leader")
@dataclass(kw_only=True)
class LiteArmLeaderConfig(TeleoperatorConfig):
    """Configuration for a LiteArm leader arm teleoperator."""

    #: CDC port for the leader arm. Specify explicitly when both leader and
    #: follower LiteArms are connected to the same host.
    port: Optional[str] = None
    #: Timeout (seconds) for hand-off ``movej`` calls on disconnect.
    move_timeout: float = 15.0
    #: Joint count checked against ``arm.n`` on ``connect()``.
    num_joints: int = 7

    #: Enter firmware zero-gravity drag-teaching mode on ``connect()``.
    #: ``False`` opens a passive unpowered read-only session.
    zero_g: bool = True
    #: Keepalive period (seconds) for ``arm.zero_g_start``; firmware watchdog is 0.10 s.
    zero_g_period: float = 0.04
    #: When ``zero_g=True``, ``False`` hands the leader arm back with ``movej``
    #: hold; ``True`` disables motors after stopping zero-g.
    disable_on_disconnect: bool = False

    #: Include ``gripper.pos`` in ``action_features`` and ``get_action()``.
    gripper_enabled: bool = False
    #: Open-limit target (rad) emitted when gripper is open.
    gripper_open_rad: float = 1.3934
    #: Closed-limit target (rad) emitted when gripper is closed.
    gripper_closed_rad: float = 0.0
    #: Initial gripper state on ``connect()``.
    gripper_initial_open: bool = True
    #: Keyboard key (single printable character) to open the gripper.
    gripper_open_key: str = "o"
    #: Keyboard key (single printable character) to close the gripper.
    gripper_close_key: str = "c"
    #: Start a non-blocking ``pynput`` keyboard listener when ``gripper_enabled=True``.
    use_keyboard: bool = True

    def validate(self) -> None:
        if self.num_joints <= 0:
            raise ValueError(f"num_joints 必须为正，收到 {self.num_joints}")
        if not math.isfinite(self.zero_g_period) or not (0.005 <= self.zero_g_period < 0.10):
            raise ValueError(
                f"zero_g_period 必须满足 0.005 <= period < 0.10，收到 {self.zero_g_period}"
            )
        if not (
            math.isfinite(self.gripper_closed_rad)
            and math.isfinite(self.gripper_open_rad)
            and 0.0 <= self.gripper_closed_rad <= self.gripper_open_rad
        ):
            raise ValueError(
                "gripper_closed_rad 和 gripper_open_rad 必须有限且满足 "
                f"0 <= {self.gripper_closed_rad} <= {self.gripper_open_rad}"
            )
        if self.gripper_enabled:
            for field_name in ("gripper_open_key", "gripper_close_key"):
                key = getattr(self, field_name)
                if not isinstance(key, str) or len(key) != 1 or not key.isprintable():
                    raise ValueError(
                        f"{field_name} 必须是单个可打印字符，收到 {key!r}"
                    )
            if self.gripper_open_key.lower() == self.gripper_close_key.lower():
                raise ValueError(
                    "gripper_open_key 与 gripper_close_key 不能相同"
                )


class LiteArmLeader(Teleoperator):
    """Drive teleoperation from a LiteArm leader arm over USB CDC."""

    name = "litearm_leader"
    config_class = LiteArmLeaderConfig

    def __init__(self, config: LiteArmLeaderConfig) -> None:
        super().__init__(config)
        self.config = config
        self._arm: Optional[litearm.Arm] = None
        self._zero_g_active = False
        self._lock = threading.Lock()
        self._gripper_target: float = (
            float(config.gripper_open_rad)
            if config.gripper_initial_open
            else float(config.gripper_closed_rad)
        )
        self._listener: Any = None

    @property
    def action_features(self) -> Dict[str, Any]:
        features: Dict[str, Any] = {
            name: float for name in joint_names_for(self.config.num_joints)
        }
        if self.config.gripper_enabled:
            features[GRIPPER_FEATURE] = float
        return features

    @property
    def feedback_features(self) -> Dict[str, Any]:
        return {}

    @property
    def is_connected(self) -> bool:
        return self._arm is not None

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        """No-op — the LiteArm reports absolute joint positions."""
        return None

    def configure(self) -> None:
        """No-op — zero-gravity parameters live in the firmware."""
        return None

    def send_feedback(self, feedback: Dict[str, Any]) -> None:
        """No-op — leader feedback is not used."""
        return None

    def set_gripper_open(self, is_open: bool) -> None:
        """Set the teleoperated gripper target to open or closed (thread-safe)."""
        target = (
            float(self.config.gripper_open_rad)
            if is_open
            else float(self.config.gripper_closed_rad)
        )
        with self._lock:
            self._gripper_target = target

    def set_gripper_rad(self, pos_rad: float) -> None:
        """Set a custom teleoperated gripper opening target in radians."""
        value = float(pos_rad)
        if not math.isfinite(value):
            raise ValueError(f"gripper opening must be finite, got {pos_rad}")
        clamped = min(
            max(value, float(self.config.gripper_closed_rad)),
            float(self.config.gripper_open_rad),
        )
        with self._lock:
            self._gripper_target = clamped

    def _start_keyboard_listener(self) -> None:
        if not (self.config.gripper_enabled and self.config.use_keyboard):
            return
        try:
            from pynput import keyboard  # type: ignore[import-not-found]
        except Exception as exc:  # noqa: BLE001
            log.warning("pynput 不可用，跳过键盘夹爪监听：%s", exc)
            return

        open_key = self.config.gripper_open_key.lower()
        close_key = self.config.gripper_close_key.lower()

        def on_press(key: Any) -> None:
            char = getattr(key, "char", None)
            if not isinstance(char, str):
                return
            c = char.lower()
            if c == open_key:
                self.set_gripper_open(True)
            elif c == close_key:
                self.set_gripper_open(False)

        try:
            listener = keyboard.Listener(on_press=on_press)
            listener.start()
            self._listener = listener
        except Exception as exc:  # noqa: BLE001
            log.warning("无法启动键盘监听（无桌面环境或权限不足），将保持当前夹爪设定：%s", exc)
            self._listener = None

    def _stop_keyboard_listener(self) -> None:
        listener, self._listener = self._listener, None
        if listener is not None:
            try:
                listener.stop()
            except Exception:  # noqa: BLE001
                log.exception("停止键盘监听失败")

    def connect(self, calibrate: bool = True) -> None:
        if self.is_connected:
            return
        self.config.validate()

        with self._lock:
            self._gripper_target = (
                float(self.config.gripper_open_rad)
                if self.config.gripper_initial_open
                else float(self.config.gripper_closed_rad)
            )

        arm = litearm.Arm(
            port=self.config.port,
            move_timeout=self.config.move_timeout,
        )
        zero_g_started = False
        try:
            arm.connect()
            if arm.n != self.config.num_joints:
                raise ValueError(
                    f"主臂关节数不符：固件报 {arm.n}，配置是 {self.config.num_joints}"
                )
            if self.config.zero_g:
                arm.enable()
                arm.zero_g_start(period=self.config.zero_g_period)
                zero_g_started = True
        except BaseException:
            if zero_g_started:
                try:
                    arm.zero_g_stop()
                except Exception:  # noqa: BLE001
                    log.exception("连接失败清理 zero_g_stop 失败")
            arm.close()
            raise

        self._arm = arm
        self._zero_g_active = zero_g_started
        self._start_keyboard_listener()
        if calibrate:
            self.calibrate()

    def get_action(self) -> Dict[str, float]:
        if not self.is_connected:
            raise RuntimeError("LiteArmLeader is not connected")
        state = self._arm.get_state(refresh=False).value
        if state is None:
            raise RuntimeError("No leader arm state received yet")
        joint_names = joint_names_for(self.config.num_joints)
        if len(state.q) != len(joint_names):
            raise RuntimeError(
                f"leader arm state has {len(state.q)} joints, expected {len(joint_names)}"
            )
        action: Dict[str, float] = {
            name: float(v)
            for name, v in zip(joint_names, state.q, strict=True)
        }
        if not all(math.isfinite(v) for v in action.values()):
            raise RuntimeError("leader arm state contains non-finite joint positions")
        if self.config.gripper_enabled:
            with self._lock:
                action[GRIPPER_FEATURE] = float(self._gripper_target)
        return action

    def disconnect(self) -> None:
        self._stop_keyboard_listener()
        arm, self._arm = self._arm, None
        zg_active, self._zero_g_active = self._zero_g_active, False
        if arm is None:
            return
        try:
            if zg_active:
                arm.zero_g_stop()
                if self.config.disable_on_disconnect:
                    arm.disable()
                else:
                    hold_at_current(arm)
        except Exception:  # noqa: BLE001
            log.exception("LiteArmLeader 收尾退出 zero-g / 持位失败")
        finally:
            arm.close()

    def __str__(self) -> str:
        return f"{self.id} LiteArmLeader"
