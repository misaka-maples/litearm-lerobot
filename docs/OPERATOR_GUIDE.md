# LiteArm LeRobot Operator Guide

Step-by-step operator guide for bringing up a LiteArm (+ optional LiteGrip and cameras)
with LeRobot 0.4.x CLI tools. For quick commands, see [QUICKSTART.md](QUICKSTART.md).
· 中文操作手册：[OPERATOR_GUIDE.zh-CN.md](OPERATOR_GUIDE.zh-CN.md)

---

## 1. Environment & Installation

Install `litearm-python` and `lerobot_robot_litearm` into the **same** Python/conda/venv
environment where `lerobot` (`>=0.3.0,<0.5`) is installed:

```bash
pip install "litearm-python @ git+https://github.com/nexform-tech/litearm-python"
pip install -e .                  # arm + cameras + litearm_leader teleop
pip install -e ".[gripper]"       # optional: adds litegrip for CAN gripper control
```

Verify that LeRobot discovers the plugin types (`litearm`, `litearm_grip_camera`, and
`litearm_leader`):

```bash
lerobot-info
```

---

## 2. LeRobot 0.4.x CLI Entry Points

LeRobot 0.4.x does **not** ship a single `lerobot` meta-command; it provides individual
`lerobot-*` entry points:

| Command | Purpose |
|---|---|
| `lerobot-info` | Print LeRobot & environment diagnostics |
| `lerobot-find-port` | Interactive helper to detect newly connected/disconnected serial ports |
| `lerobot-find-cameras` | Probe OpenCV / RealSense cameras and report supported resolutions/fps |
| `lerobot-teleoperate` | Run live teleoperation (`--robot.type=litearm --teleop.type=litearm_leader`) |
| `lerobot-record` | Record teleop episodes or evaluate a policy into a `LeRobotDataset` |
| `lerobot-replay` | Replay recorded actions onto the follower arm |
| `lerobot-calibrate` | Calibration entrypoint (no-op for LiteArm absolute encoders) |

---

## 3. Dual-Arm USB CDC Binding

Both leader and follower LiteArms expose the exact same USB VID:PID (`1d50:606f`), and
`/dev/ttyACM0` / `/dev/ttyACM1` can swap across reboots or re-plugs. Calling `connect()`
with `port=None` uses `litearm.find_cdc_port()`, which only returns the **first** match.

1. List stable symlinks on Linux:

   ```bash
   ls -l /dev/serial/by-id/
   ls -l /dev/serial/by-path/
   ```

2. If both arms have distinct USB serial strings, use `/dev/serial/by-id/<device>`.
3. If both boards share an identical serial string (so `/dev/serial/by-id/` has only one
   entry), bind by physical USB port using `/dev/serial/by-path/<pci-usb-port>`.
4. Never open the same CDC port from two processes at once (e.g. an open GUI or test script
   alongside `lerobot-*`); Linux splits the byte stream and breaks both sessions.

---

## 4. Camera Discovery & Multi-Node Selection

1. Probe connected cameras:

   ```bash
   lerobot-find-cameras
   ```

2. **Multi-node cameras (e.g. Orbbec Gemini 305)**: a single depth/RGB camera often registers
   multiple `/dev/video*` capture nodes (depth, IR, color) plus metadata nodes. During
   discovery, `lerobot-find-cameras` may log RealSense or OpenCV timeout errors for the
   non-color nodes — this is normal. Only the color YUYV/MJPG node works as an OpenCV
   camera.
3. To inspect nodes directly with `v4l2-ctl`:

   ```bash
   v4l2-ctl --list-devices
   v4l2-ctl -d /dev/videoN --list-formats-ext
   ```

4. Configure `width`, `height`, and `fps` to match a supported mode of that color node:

   ```text
   --robot.cameras="{front: {type: opencv, index_or_path: /dev/video4, width: 640, height: 480, fps: 30}}"
   ```

   - `litearm` accepts 0, 1, or more cameras (any key name without `.`).
   - `litearm_grip_camera` requires **strictly 1** camera (intended for fixed 8-D policy
     deployment).

---

## 5. LiteGrip CAN Gripper Setup

1. **Bring up SocketCAN at 1 Mbit/s** before starting any LeRobot command:

   ```bash
   sudo ip link set can0 up type can bitrate 1000000
   ip -details link show can0
   ```

   If the USB-CAN adapter is re-plugged or multiple adapters exist, check `ip link show` —
   the interface name (`can0`, `can1`, ...) can change. Override it with
   `--robot.gripper.channel=can1` if needed.

2. **Both enable flags default to `false`**:
   - `--robot.gripper.enabled=true` opens the CAN gripper controller and adds `gripper.pos`
     to `LiteArmRobot`'s observation and action features.
   - `--teleop.gripper_enabled=true` adds `gripper.pos` to `LiteArmLeader.action_features`.
   - When recording or teleoperating with a gripper, **both** flags must be set; otherwise
     `gripper.pos` is either omitted from the dataset or rejected as a missing action key.

3. **Current teleoperation control (`o` / `c` two-state trigger)**:
   - While `lerobot-teleoperate` or `lerobot-record` runs with `--teleop.gripper_enabled=true`,
     `LiteArmLeader` starts a global `pynput` keyboard listener (requires desktop/input access;
     headless environments log a warning and keep the initial state).
   - Press **`o`** to emit `gripper_open_rad` (default `1.3934` rad) and **`c`** to emit
     `gripper_closed_rad` (default `0.0` rad).
   - Intermediate continuous openings are not yet mapped from hardware operator input during
     CLI teleop (`LiteGripController` maps `<= 0.5 * travel_rad` to grasp and `> 0.5 * travel_rad`
     to open).

4. **Calibration source**:
   - Leave `--robot.gripper.calibration_file` unset to use the shipped factory calibration (or
     `$LITEGRIP_CALIB`), or pass a calibrated JSON path explicitly.
   - On `litearm_grip_camera`, configure **exactly one** of `gripper.calibration_file` or
     `gripper.mount`.

---

## 6. Teleoperation, Recording, Replay, and Policy Rollout

### Safety rules before enabling power

- Keep the workspace clear and keep a hardware emergency stop within reach.
- Do **not** kill the process with `kill -9` while the arm is raised: stopping the `250 Hz`
  servo stream trips the firmware `0.1 s` watchdog and the arm fail-softs (sags under gravity).
- Normal exit (`Ctrl+C` or clean completion) calls `disconnect()`, which stops the host servo
  loop and hands the arm back with a zero-displacement `movej` hold.

### Teleoperation

```bash
lerobot-teleoperate \
  --robot.type=litearm \
  --robot.port=/dev/serial/by-id/<follower> \
  --robot.id=follower \
  --teleop.type=litearm_leader \
  --teleop.port=/dev/serial/by-id/<leader> \
  --teleop.id=leader
```

### Dataset recording & reset-window guidance

```bash
lerobot-record \
  --robot.type=litearm \
  --robot.port=/dev/serial/by-id/<follower> \
  --robot.id=follower \
  --robot.gripper.enabled=true \
  --robot.gripper.channel=can0 \
  --robot.cameras="{front: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 30}}" \
  --teleop.type=litearm_leader \
  --teleop.port=/dev/serial/by-id/<leader> \
  --teleop.id=leader \
  --teleop.gripper_enabled=true \
  --dataset.repo_id=local/litearm_demo \
  --dataset.single_task="pick and place" \
  --dataset.num_episodes=10 \
  --dataset.episode_time_s=20 \
  --dataset.reset_time_s=10 \
  --dataset.push_to_hub=false
```

- **Between episodes (`reset_time_s` and episode save)**: avoid moving the leader arm far away
  from the follower arm while `dataset.save_episode()` or video encoding is pausing the loop,
  or leaving a large pose gap before the next episode starts; otherwise `slew_target` will catch
  up toward the leader pose at up to the configured `speed_limit` (default `2.0 rad/s`).
- Look at `lerobot-record` keyboard shortcuts (`->` right arrow to finish episode early, `<-`
  left arrow to re-record, `ESC` to stop).

### Replay and policy evaluation

```bash
# Replay episode 0 onto the follower arm
lerobot-replay \
  --robot.type=litearm \
  --robot.port=/dev/serial/by-id/<follower> \
  --robot.id=follower \
  --dataset.repo_id=local/litearm_demo \
  --dataset.episode=0

# Evaluate a trained 8-D policy with litearm_grip_camera (requires explicit opt-in flags)
lerobot-record \
  --robot.type=litearm_grip_camera \
  --robot.port=/dev/serial/by-id/<follower> \
  --robot.id=follower \
  --robot.enable_on_connect=true \
  --robot.gripper.enabled=true \
  --robot.gripper.channel=can0 \
  --robot.gripper.mount=normal \
  --robot.cameras="{wrist: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 30}}" \
  --policy.path=outputs/train/act/checkpoints/last/pretrained_model \
  --dataset.repo_id=local/litearm_eval \
  --dataset.single_task="pick and place" \
  --dataset.num_episodes=5 \
  --dataset.push_to_hub=false
```

---

## 7. Hardware Troubleshooting

| Symptom | Cause / Fix |
|---|---|
| `lerobot` command not found | LeRobot 0.4.x uses `lerobot-info`, `lerobot-teleoperate`, `lerobot-record`, etc. |
| Wrong arm connects or both fail | Specify distinct `/dev/serial/by-id/...` or `/dev/serial/by-path/...` for `--robot.port` and `--teleop.port`. |
| `Could not exclusively lock port` | Another process holds `/dev/ttyACMn`. Close it before running LeRobot. |
| `lerobot-find-cameras` logs timeouts | Multi-node camera (e.g. Gemini 305) exposes depth/IR/metadata nodes; pass the YUYV/MJPG color node. |
| `gripper.pos` missing in dataset | Pass **both** `--robot.gripper.enabled=true` and `--teleop.gripper_enabled=true`. |
| `LiteGrip did not enable ... check that can0 is UP` | Bring up CAN: `sudo ip link set can0 up type can bitrate 1000000` (or verify interface name with `ip link`). |
| `o` / `c` keys do not toggle gripper | Headless session or missing input permissions for `pynput`; run from an active desktop/X11 session or call `set_gripper_open()`. |
| `litegrip is not installed` | Install optional gripper dependency: `pip install -e ".[gripper]"`. |
