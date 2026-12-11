# litearm-lerobot

`litearm-lerobot` is a [LeRobot](https://github.com/huggingface/lerobot) `Robot`
adapter for the **LiteArm** robotic arm, for engineers who record datasets or run
policies on the arm.

Use the LiteArm with LeRobot's standard `Robot` interface: read observations, send
actions, and record `LeRobotDataset` episodes for policy training — with no
changes to LeRobot tooling.

```text
LeRobot Robot API ──→ LiteArmRobot ──→ litearm.Arm ──→ USB CDC ──→ STM32 ──→ motors
```

> Quickstart: [docs/QUICKSTART.md](docs/QUICKSTART.md)
> · Full operator guide: [docs/OPERATOR_GUIDE.md](docs/OPERATOR_GUIDE.md)
> · Developer guide: [docs/DEVELOPER_GUIDE.md](docs/DEVELOPER_GUIDE.md)
> · 中文文档：[README.zh-CN.md](README.zh-CN.md)

---

## Table of contents

- [Overview & architecture](#overview--architecture)
- [Requirements](#requirements)
- [Installation](#installation)
- [Quick start](#quick-start)
- [Configuration](#configuration)
- [Motion and safety](#motion-and-safety)
- [Observation / action loop](#observation--action-loop)
- [Record a dataset](#record-a-dataset)
- [LeRobot CLI integration](#lerobot-cli-integration)
- [Examples](#examples)
- [Troubleshooting](#troubleshooting)
- [Package layout](#package-layout)
- [Documentation & license](#documentation--license)

---

## Overview & architecture

`litearm-lerobot` implements the abstract `lerobot.robots.robot.Robot` interface
on top of [litearm-python](https://pypi.org/project/litearm-python)'s **direct USB
CDC** client (`litearm.Arm`). There is no `litearm-server` and no zenoh on this
path. Anything that drives a LeRobot robot — policy loops, dataset pipelines,
evaluation scripts — can drive a LiteArm unchanged.

| Concern | Implementation |
|---|---|
| Distribution / plugin name | `lerobot_robot_litearm` (auto-discovered by LeRobot CLI) |
| Robot type names | `"litearm"` (7-DOF arm + optional gripper/cameras), `"litearm_grip_camera"` (strict 8-D policy adapter) |
| Teleoperator type name | `"litearm_leader"` (zero-gravity leader arm + optional gripper key trigger) |
| Observation | `{"joint1.pos": float, ..., "joint7.pos": float}` (+ optional `"gripper.pos"`, camera frames) |
| Action | `{"joint1.pos": float, ..., "joint7.pos": float}` (+ optional `"gripper.pos"`) |
| Calibration | No-op — the arm reports absolute encoder positions, no homing |
| Motion | `arm.joint_follow (0x08)` via a background servo loop |
| Backend | `litearm.Arm` → USB CDC (`1d50:606f`) → STM32 → motors |

The LiteArm reports **absolute** joint positions from the arm controller, so
`calibrate()` is a no-op and `is_calibrated` is always `True`.

## Requirements

| Item | Requirement |
|---|---|
| Python | 3.10+ |
| LeRobot | `lerobot>=0.3.0,<0.5` |
| Base SDK | `litearm-python>=2.1.0` (not on PyPI — install from its git repository) |
| Firmware | `Litearm1.5.0` or newer, with `CMD_JOINT_FOLLOW` (`0x08`) |
| Hardware | The arm connected over USB CDC (`1d50:606f`) to this machine |

> LeRobot is usually installed in its own conda/venv. Install this package into
> **that same environment** so both `lerobot` and `litearm` are importable
> together (see [Installation](#installation)).

## Installation

```bash
pip install -e .                       # arm + cameras + LiteArmLeader teleop
pip install -e ".[gripper]"            # also install LiteGrip CAN gripper support
```

If you use a dedicated LeRobot environment, install into it instead:

```bash
conda run -n lerobot pip install -e .
```

Run the tests on any machine (no hardware — `litearm.Arm` is faked):

```bash
python -m pytest tests/ -q
```

## Quick start

```python
from litearm_lerobot import LiteArmRobot, LiteArmRobotConfig, joint_names_for

# port=None finds the CDC port by VID:PID 1d50:606f.
with LiteArmRobot(LiteArmRobotConfig(port=None)) as robot:
    obs = robot.get_observation()             # {"joint1.pos": q0, ..., "joint7.pos": q6}
    print(robot.observation_features)         # {"joint1.pos": float, ..., "joint7.pos": float}

    names = joint_names_for(robot.config.num_joints)
    action = {k: obs[k] for k in names}       # read the pose the arm is in
    action[names[0]] += 0.05                  # then offset from it
    robot.send_action(action)                 # non-blocking
```

`LiteArmRobot` is registered with LeRobot's config registry under the name
**`litearm`** (`RobotConfig.register_subclass("litearm")`), so you can also
instantiate it from a YAML config or a `RobotConfig`:

```python
from litearm_lerobot import LiteArmRobot
robot = LiteArmRobot(LiteArmRobotConfig.from_yaml("config.yaml"))
```

## Configuration

`LiteArmRobotConfig(RobotConfig)` — all fields:

| Field | Default | Description |
|---|---|---|
| `port` | `None` | CDC port. `None` = find it by VID:PID `1d50:606f`. Do not hard-code `/dev/ttyACM0`. |
| `move_timeout` | `15.0` | Timeout for one blocking `movej`, in seconds. `movej` returns early once it settles; this is only a ceiling. |
| `num_joints` | `7` | Joint count. Checked against `arm.n` on `connect()`; a mismatch raises. The 1J bench board reports `1`. |
| `servo_hz` | `250.0` | Servo loop rate in Hz. It feeds `slew_target`'s `dt`, so it should match the real loop period. Setting it **higher** than the loop can actually run does not over-slew: the loop re-anchors when it falls behind, so the reference advances less per real second and the arm moves slower than asked. The error direction is safe. |
| `actuator` | `"joint_follow"` | Which firmware channel to stream: `"joint_follow"` (`0x08`, default) or `"move_js"` (`0x03`). |
| `k_p` | `None` | Position gains, one per joint. `None` = the built-in table. Ignored when `actuator="move_js"`. |
| `k_d` | `None` | Damping gains, one per joint. `None` = the built-in table. Ignored when `actuator="move_js"`. |
| `speed_limit` | `None` | Speed ceilings (rad/s), one per joint. `None` = the conservative general table. |
| `accel_limit` | `None` | Acceleration ceilings (rad/s²), one per joint. `None` = the conservative general table. |
| `engage_sec` | `0.3` | Seconds the loop spends holding the measured pose at low gain before it starts following. This runs in the host loop, not in the firmware. |
| `limit_margin` | `0.01` | Inset applied to the soft limits, in rad. Do not raise it — see [Motion and safety](#motion-and-safety). |
| `enable_on_connect` | `True` | Call `enable()` on `connect()`. `True` (the default) starts the servo loop; a failure raises. `False` gives an **observation-only** session: the motors stay unpowered, `get_observation()` still works off the firmware's passive stream, and `send_action()` raises — the firmware rejects a servo frame on a disabled arm. |
| `disable_on_disconnect` | `False` | Call `disable()` instead of handing the arm back with a zero-motion `movej`. The arm goes limp. |

## Motion and safety

`send_action` is non-blocking. It clamps the target into the soft limits read
from the firmware and hands it to a background servo loop, which streams
`arm.joint_follow` (`0x08`) at `servo_hz`. The servo loop, the soft-limit wall
and the gravity feedforward all run in the firmware.

**Do not** assume the arm holds when your process dies. Kill the process and the
servo stream stops; the firmware's 0.1 s command watchdog then fail-softs the arm
— it goes limp and **slowly sags** under its own weight. This is inherent to the
continuous-servo channel, not a bug. Keep the workspace clear and run long jobs
with someone nearby.

**Do not** call `disable()` on exit. Disabling drops the arm under gravity and it
can drift out of the soft limits into a latched fault that only a person can
clear by pushing the joint back. `disconnect()` hands the arm back with a
zero-motion `movej`, which keeps it rigid. Set `disable_on_disconnect=True` only
when the arm is already resting on a support.

**Do not** raise `limit_margin`. J4's upper soft limit is only `+0.017547 rad`
(1°). A margin of `0.02` puts J4's upper bound at `-0.0025`, silently removing its
entire positive range — and nothing raises an error.

**Do not** hard-code `/dev/ttyACM0`. The two CDC ports on this machine swap
numbers between boots; leave `port=None` and let the SDK match `VID:PID 1d50:606f`.

**Do** run the session inside `with`, so `disconnect()` always runs.

## Observation / action loop

Both observation and action use LeRobot's flat per-joint dictionary schema (plus
optional `"gripper.pos"` in radians when `gripper.enabled=True`, and camera images
when `cameras` is configured):

```text
observation_features = {"joint1.pos": float, ..., "joint7.pos": float}
action_features      = {"joint1.pos": float, ..., "joint7.pos": float}
```

```python
while not done:
    obs = robot.get_observation()          # {"joint1.pos": q0, ..., "joint7.pos": q6}
    action = policy(obs)
    robot.send_action(action)
```

`send_action` validates the input (every `joint{i}.pos` key — and `"gripper.pos"`
when gripper is enabled — must exist and hold finite floats) and then does three things:

- Clamps the target into the soft limits read from the firmware. A clamped axis
  is logged with its name and the original value.
- Records the result as the servo loop's target. This is the only thing
  `send_action` does to the arm, and it returns immediately.
- Returns the clamped vector, so the caller can record what was actually
  commanded.

The background loop wakes at `servo_hz`, advances a rate-limited reference with
`slew_target`, and streams it through a single dispatch point to
`arm.joint_follow`. Because the loop is the only path to the motors, a dead loop
is loud: `get_observation()` and `send_action()` raise with the loop's original
error rather than return stale data.

That loop is why a LeRobot policy loop never stalls. No call blocks on motion.

## Record a dataset

`LeRobotDataset` requires **full feature specs**. Use LeRobot's
`hw_to_dataset_features()` and `build_dataset_frame()` helpers to convert the
flat `observation_features` / `action_features` dictionaries:

```python
from pathlib import Path
from lerobot.datasets.lerobot_dataset import LeRobotDataset
from lerobot.datasets.utils import build_dataset_frame, hw_to_dataset_features
from lerobot.utils.constants import ACTION, OBS_STR
from litearm_lerobot import LiteArmRobot, LiteArmRobotConfig, joint_names_for

with LiteArmRobot(LiteArmRobotConfig()) as robot:
    obs_features = hw_to_dataset_features(
        robot.observation_features, OBS_STR, use_video=False
    )
    act_features = hw_to_dataset_features(
        robot.action_features, ACTION, use_video=False
    )
    dataset = LeRobotDataset.create(
        repo_id="litearm_demo",
        fps=30,
        root=Path("data") / "litearm_demo",      # this directory must NOT exist
        robot_type=robot.name,
        features={**obs_features, **act_features},
        use_videos=False,
    )
    dataset.episode_buffer = dataset.create_episode_buffer()
    obs = robot.get_observation()
    names = joint_names_for(robot.config.num_joints)
    sent = robot.send_action({k: obs[k] for k in names})
    dataset.add_frame({
        **build_dataset_frame(obs_features, obs, prefix=OBS_STR),
        **build_dataset_frame(act_features, sent, prefix=ACTION),
        "task": "push",
    })
    dataset.save_episode()
```

Key points:

- `LeRobotDataset.create(...)` stores the dataset directly at `<root>`
  and **refuses to overwrite** an existing directory — pick a fresh `repo_id` or
  delete the directory to re-record.
- Every frame must contain a `"task"` key and numpy **float32** arrays for each
  feature.
- The full loop is `create_episode_buffer()` → `add_frame(...)` × N →
  `save_episode()`.

The ready-made recording script is
[examples/03_record_dataset.py](examples/03_record_dataset.py).

## LeRobot CLI integration

This package installs under the distribution name **`lerobot_robot_litearm`**,
which matches LeRobot's third-party plugin discovery prefix
(`lerobot_robot_*`). LeRobot 0.4.x provides split `lerobot-*` entry points (there
is no `lerobot` meta-command): `lerobot-info`, `lerobot-find-port`,
`lerobot-find-cameras`, `lerobot-teleoperate`, `lerobot-record`,
`lerobot-replay`, and `lerobot-calibrate`.

Because both follower and leader LiteArms expose VID:PID `1d50:606f` (and
`find_cdc_port()` only returns the first match), bind stable
`/dev/serial/by-id/...` (or `/dev/serial/by-path/...`) paths instead of
`/dev/ttyACM*` in two-arm sessions. For full step-by-step instructions on dual
CDC binding, V4L2 multi-node camera selection, and SocketCAN `can0` setup, see
[docs/QUICKSTART.md](docs/QUICKSTART.md) and
[docs/OPERATOR_GUIDE.md](docs/OPERATOR_GUIDE.md).

```bash
# Teleoperate follower LiteArm from a zero-gravity leader LiteArm
lerobot-teleoperate \
  --robot.type=litearm --robot.port=/dev/serial/by-id/<follower> --robot.id=follower \
  --teleop.type=litearm_leader --teleop.port=/dev/serial/by-id/<leader> --teleop.id=leader

# Record a dataset with camera + LiteGrip gripper
# Note: both robot.gripper.enabled and teleop.gripper_enabled default to false,
# and can0 must already be UP at 1 Mbit/s.
lerobot-record \
  --robot.type=litearm --robot.port=/dev/serial/by-id/<follower> --robot.id=follower \
  --robot.gripper.enabled=true --robot.gripper.channel=can0 \
  --robot.cameras="{front: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 30}}" \
  --teleop.type=litearm_leader --teleop.port=/dev/serial/by-id/<leader> --teleop.gripper_enabled=true \
  --dataset.repo_id=local/litearm_demo --dataset.single_task="pick and place"

# Replay a recorded episode or calibrate (no-op check)
lerobot-replay --robot.type=litearm --robot.port=/dev/serial/by-id/<follower> --robot.id=follower --dataset.repo_id=local/litearm_demo
lerobot-calibrate --robot.type=litearm --robot.port=/dev/serial/by-id/<follower> --robot.id=follower
```

To use `--robot.cameras`, run `lerobot-find-cameras` first (some multi-node
cameras such as Orbbec Gemini 305 expose non-color/metadata nodes that log
timeouts; pass only the working YUYV/MJPG color node index or path). For custom
Python entrypoints that do not call `register_third_party_plugins()`,
`litearm_lerobot.utils.register()` remains available as an idempotent helper.

## Examples

| Example | Description |
|---|---|
| [examples/01_read_observation.py](examples/01_read_observation.py) | Read-only: connect and print observations |
| [examples/02_send_action.py](examples/02_send_action.py) | Drive a scripted sinusoidal trajectory (**motion** — keep the E-stop nearby) |
| [examples/03_record_dataset.py](examples/03_record_dataset.py) | Record teleop episodes into a `LeRobotDataset` |

Runnable commands (pass `--port` only when auto-detection picks the wrong device):

```bash
python examples/01_read_observation.py --count 5
python examples/02_send_action.py --duration 10 --amplitude 0.05
python examples/03_record_dataset.py \
  --repo-id litearm_demo --root data --episodes 1 --episode-length 50 --task push
```

Examples 02 and 03 **drive the real arm**. Start with small `--amplitude` values,
clear the workspace, and keep your hand near the emergency stop. Example 02
offsets from the pose the arm is in when it starts; **do not** change it to send
absolute joint angles, which would command the arm across its full range on the
first step. Each example's options are described in
[examples/README.md](examples/README.md).

## Troubleshooting

| Symptom | Likely cause / fix |
|---|---|
| `ModuleNotFoundError: No module named 'lerobot'` | This package was installed into a different environment than LeRobot. `conda run -n lerobot pip install -e .`. |
| `ModuleNotFoundError: No module named 'litearm'` | `litearm-python` is missing from the python running the script. Install it from its git repository. |
| `litearm.TransportError: 未找到 STM32 CDC (VID:PID 1d50:606f), 请用 --port 指定` | No CDC device matches. Connect the arm, or pass `port=` explicitly. |
| `litearm.TransportError: 打开串口 /dev/ttyACMn 失败: ... Could not exclusively lock port` | Another process holds the port. Stop it. Do not run two processes against one CDC port: on Linux they split the same byte stream and both break. |
| `RuntimeError: LiteArmRobot is not connected` | Call `robot.connect()` before `get_observation()`/`send_action()`. |
| `RuntimeError: No robot state received yet` | The link is up but no state frame has arrived yet. Retry after a moment. |
| `RuntimeError: 伺服环已停（joint_follow 下发失败）：...` | The servo loop died and the arm is no longer under control. The message carries the original error. Reconnect and check the link. |
| `ValueError: action is missing required keys: [...]` | `send_action` expects flat keys `{"joint1.pos": ..., ..., "joint7.pos": ...}` (plus `"gripper.pos"` when `gripper.enabled=True`). |
| `ValueError: NonFiniteTarget` / `must be finite` | Action contains `NaN` or `Inf`. Ensure all joint and gripper values are finite floats. |
| `ValueError: 关节数不符：固件报 1，配置是 7` | The firmware reports a different joint count than `num_joints`. The 1J bench board reports `1`; a 7J arm reports `7`. |
| `enable()` fails on connect | A direct link cannot be read-only, so this means the arm is not answering. Check the power and the CDC cable. |
| Dataset already exists at `<root>` | `LeRobotDataset.create` refuses to overwrite. Pick a new `--repo-id` or delete the directory. |

## Package layout

```text
litearm-lerobot/
├── pyproject.toml             package metadata (lerobot_robot_litearm) + pytest config
├── src/lerobot_robot_litearm/
│   └── __init__.py            LeRobot CLI plugin entrypoint (re-exports litearm_lerobot)
├── src/litearm_lerobot/
│   ├── __init__.py            public API
│   ├── config.py              LiteArmRobotConfig (with cameras & LiteGrip options)
│   ├── robot.py               LiteArmRobot — LeRobot Robot implementation
│   ├── grip_camera_robot.py   LiteArmGripCameraRobot — strict 8-D policy adapter
│   ├── gripper.py             LiteGripController — CAN gripper worker
│   ├── teleop.py              LiteArmLeader — zero-g leader arm Teleoperator
│   ├── servo.py               ServoLoop (background thread), the single _send()
│   ├── safety.py              soft-limit read + clamp + rate-limited reference
│   └── utils.py               register() — optional LeRobot factory helper
├── examples/
│   ├── 01_read_observation.py
│   ├── 02_send_action.py
│   ├── 03_record_dataset.py
│   └── README.md / README.zh-CN.md
├── tests/                     mock unit tests (no hardware)
└── docs/
    ├── QUICKSTART.md
    ├── QUICKSTART.zh-CN.md
    ├── OPERATOR_GUIDE.md
    ├── OPERATOR_GUIDE.zh-CN.md
    ├── DEVELOPER_GUIDE.md
    └── DEVELOPER_GUIDE.zh-CN.md
```

## Documentation & license

- One-page quickstart (install → bind ports → teleop → record):
  [docs/QUICKSTART.md](docs/QUICKSTART.md)
- Full operator guide (dual CDC ports, cameras, LiteGrip CAN, recording, replay):
  [docs/OPERATOR_GUIDE.md](docs/OPERATOR_GUIDE.md)
- Developer guide & API reference (interface details, dataset recording, CLI
  integration internals): [docs/DEVELOPER_GUIDE.md](docs/DEVELOPER_GUIDE.md)
- 中文使用说明：[README.zh-CN.md](README.zh-CN.md)
- 中文快速上手：[docs/QUICKSTART.zh-CN.md](docs/QUICKSTART.zh-CN.md)
- 中文操作手册：[docs/OPERATOR_GUIDE.zh-CN.md](docs/OPERATOR_GUIDE.zh-CN.md)
- 中文开发指南：[docs/DEVELOPER_GUIDE.zh-CN.md](docs/DEVELOPER_GUIDE.zh-CN.md)
- License: see `pyproject.toml` (`LicenseRef-Proprietary`).
