# LiteArm LeRobot Quickstart

One-page guide for the standard path: **install -> bind both arms -> teleoperate -> record**.
For multi-node camera debugging, SocketCAN details, replay, and policy rollout, see
[OPERATOR_GUIDE.md](OPERATOR_GUIDE.md). · 中文版：[QUICKSTART.zh-CN.md](QUICKSTART.zh-CN.md)

---

## 1. Install into your LeRobot environment

```bash
pip install "litearm-python @ git+https://github.com/nexform-tech/litearm-python"
pip install -e .                  # arm + cameras + LiteArmLeader teleop
pip install -e ".[gripper]"       # add this if you also use LiteGrip over CAN
lerobot-info                      # verify lerobot CLI works in this environment
```

## 2. Bind both LiteArms with stable port paths

Both leader and follower LiteArms expose the same USB VID:PID (`1d50:606f`), and
`find_cdc_port()` only returns the first match. Always pass explicit `/dev/serial/by-id/`
paths (or `/dev/serial/by-path/` if two boards share an identical serial string):

```bash
ls -l /dev/serial/by-id/
# or unplug/re-plug one arm at a time with:
lerobot-find-port
```

## 3. Optional: prepare camera and LiteGrip CAN

- **Camera**: run `lerobot-find-cameras` (or `v4l2-ctl --list-devices`) and note the working
  color node (e.g. OpenCV index or `/dev/videoN`). Multi-node cameras such as Orbbec Gemini 305
  expose non-color/metadata nodes that log errors during discovery; pick the YUYV/MJPG color node.
- **LiteGrip CAN**: bring up `can0` at 1 Mbit/s before connecting:

```bash
sudo ip link set can0 up type can bitrate 1000000
ip -details link show can0
```

## 4. Teleoperate (arm-only or arm + gripper)

Clear the workspace and keep the emergency stop within reach. The leader arm enters firmware
zero-gravity drag mode (`zero_g=True`), and the follower tracks at `servo_hz=250`.

```bash
# Arm-only teleoperation
lerobot-teleoperate \
  --robot.type=litearm --robot.port=/dev/serial/by-id/<follower> --robot.id=follower \
  --teleop.type=litearm_leader --teleop.port=/dev/serial/by-id/<leader> --teleop.id=leader

# Arm + LiteGrip teleoperation (o = open, c = close/grasp; both gripper flags are required)
lerobot-teleoperate \
  --robot.type=litearm --robot.port=/dev/serial/by-id/<follower> --robot.id=follower \
  --robot.gripper.enabled=true --robot.gripper.channel=can0 \
  --teleop.type=litearm_leader --teleop.port=/dev/serial/by-id/<leader> --teleop.id=leader \
  --teleop.gripper_enabled=true
```

## 5. Record a dataset

Both `--robot.gripper.enabled=true` and `--teleop.gripper_enabled=true` default to `false` and
must both be set when recording `gripper.pos`. During `reset_time_s` between episodes, avoid
large sudden leader/follower offsets before the next episode starts.

```bash
lerobot-record \
  --robot.type=litearm --robot.port=/dev/serial/by-id/<follower> --robot.id=follower \
  --robot.gripper.enabled=true --robot.gripper.channel=can0 \
  --robot.cameras="{front: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 30}}" \
  --teleop.type=litearm_leader --teleop.port=/dev/serial/by-id/<leader> --teleop.id=leader \
  --teleop.gripper_enabled=true \
  --dataset.repo_id=local/litearm_demo \
  --dataset.single_task="pick and place" \
  --dataset.num_episodes=10 \
  --dataset.episode_time_s=20 \
  --dataset.reset_time_s=10 \
  --dataset.push_to_hub=false
```
