"""Offline tests for the LiteArmLeader teleoperator plugin."""
from __future__ import annotations

import pytest

import litearm
from conftest import FakeArm
from litearm_lerobot import LiteArmLeader, LiteArmLeaderConfig, joint_names_for


def _make_leader(monkeypatch, **cfg):
    arm = FakeArm()

    def _factory(*args, **kwargs):
        arm.ctor_kwargs = dict(kwargs)
        arm.port = kwargs.get("port")
        return arm

    monkeypatch.setattr(litearm, "Arm", _factory)
    cfg.setdefault("use_keyboard", False)
    return LiteArmLeader(LiteArmLeaderConfig(**cfg)), arm


def test_leader_config_defaults_and_type():
    cfg = LiteArmLeaderConfig()
    assert cfg.type == "litearm_leader"
    assert cfg.num_joints == 7
    assert cfg.zero_g is True
    assert cfg.zero_g_period == 0.04
    assert cfg.disable_on_disconnect is False
    assert cfg.gripper_enabled is False
    cfg.validate()


@pytest.mark.parametrize(
    "kwargs",
    [
        {"num_joints": 0},
        {"zero_g_period": 0.001},
        {"zero_g_period": 0.10},
        {"gripper_closed_rad": -0.1},
        {"gripper_closed_rad": 2.0, "gripper_open_rad": 1.0},
        {"gripper_enabled": True, "gripper_open_key": "x", "gripper_close_key": "x"},
        {"gripper_enabled": True, "gripper_open_key": "oo"},
    ],
)
def test_leader_config_validation_rejects_invalid_values(kwargs):
    with pytest.raises(ValueError):
        LiteArmLeaderConfig(**kwargs).validate()


def test_leader_zero_g_lifecycle_and_hold_on_disconnect(monkeypatch):
    leader, arm = _make_leader(monkeypatch, port="/dev/ttyACM5")
    assert leader.is_connected is False
    assert leader.is_calibrated is True
    assert leader.calibrate() is None
    assert leader.configure() is None
    assert leader.send_feedback({}) is None
    assert leader.feedback_features == {}
    assert leader.action_features == {name: float for name in joint_names_for(7)}

    with pytest.raises(RuntimeError):
        leader.get_action()

    leader.connect()
    try:
        assert leader.is_connected is True
        assert arm.port == "/dev/ttyACM5"
        assert arm.calls_named("enable")
        assert arm.calls_named("zero_g_start") == [("zero_g_start", 0.04)]
        assert arm.zero_g_active is True

        arm.q = [0.1, -0.2, 0.3, -0.4, 0.5, -0.6, 0.7]
        action = leader.get_action()
        assert [action[f"joint{i}.pos"] for i in range(1, 8)] == pytest.approx(arm.q)
    finally:
        leader.disconnect()

    assert leader.is_connected is False
    assert arm.calls_named("zero_g_stop")
    assert arm.zero_g_active is False
    assert arm.calls_named("movej"), "默认退出时应 movej 持位交接"
    assert not arm.calls_named("disable")
    assert arm.closed is True

    # Idempotent disconnect
    leader.disconnect()


def test_leader_disable_on_disconnect(monkeypatch):
    leader, arm = _make_leader(monkeypatch, disable_on_disconnect=True)
    leader.connect()
    leader.disconnect()
    assert arm.calls_named("zero_g_stop")
    assert arm.calls_named("disable")
    assert not arm.calls_named("movej")
    assert arm.closed is True


def test_leader_passive_read_only_mode(monkeypatch):
    leader, arm = _make_leader(monkeypatch, zero_g=False)
    leader.connect()
    try:
        assert not arm.calls_named("enable")
        assert not arm.calls_named("zero_g_start")
        action = leader.get_action()
        assert len(action) == 7
    finally:
        leader.disconnect()
    assert not arm.calls_named("zero_g_stop")
    assert not arm.calls_named("movej")
    assert arm.closed is True


def test_leader_rejects_joint_count_mismatch_and_cleans_up(monkeypatch):
    leader, arm = _make_leader(monkeypatch, num_joints=7)
    arm.n = 1
    with pytest.raises(ValueError, match="关节数"):
        leader.connect()
    assert arm.closed is True
    assert not arm.calls_named("zero_g_start")


def test_leader_gripper_enabled_and_non_finite_rejection(monkeypatch):
    leader, arm = _make_leader(
        monkeypatch,
        zero_g=False,
        gripper_enabled=True,
        gripper_open_rad=1.2,
        gripper_closed_rad=0.1,
        gripper_initial_open=True,
    )
    assert "gripper.pos" in leader.action_features

    leader.connect()
    try:
        assert leader.get_action()["gripper.pos"] == pytest.approx(1.2)
        leader.set_gripper_open(False)
        assert leader.get_action()["gripper.pos"] == pytest.approx(0.1)
        leader.set_gripper_rad(9.9)
        assert leader.get_action()["gripper.pos"] == pytest.approx(1.2)
        with pytest.raises(ValueError, match="finite"):
            leader.set_gripper_rad(float("nan"))

        arm.q[0] = float("nan")
        with pytest.raises(RuntimeError, match="non-finite"):
            leader.get_action()
    finally:
        leader.disconnect()


def test_leader_native_factory_without_register(monkeypatch):
    import lerobot.processor  # noqa: F401
    from lerobot.teleoperators.utils import make_teleoperator_from_config

    monkeypatch.setattr(litearm, "Arm", lambda *a, **kw: FakeArm())
    teleop = make_teleoperator_from_config(LiteArmLeaderConfig(use_keyboard=False))
    assert isinstance(teleop, LiteArmLeader)
