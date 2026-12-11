# LiteArm LeRobot 操作手册

本文档面向现场测试与数据采集人员，介绍如何使用 LeRobot 0.4.x 官方 CLI 驱动
LiteArm 机械臂（含可选 LiteGrip 夹爪与相机）。快速命令清单见
[QUICKSTART.zh-CN.md](QUICKSTART.zh-CN.md)。 · English: [OPERATOR_GUIDE.md](OPERATOR_GUIDE.md)

---

## 1. 环境准备与安装

请将 `litearm-python` 与 `lerobot_robot_litearm` 安装到**同一个**包含 `lerobot`
（`>=0.3.0,<0.5`）的 Python / conda / venv 环境中：

```bash
pip install "litearm-python @ git+https://github.com/nexform-tech/litearm-python"
pip install -e .                  # 机械臂 + 相机 + litearm_leader 遥操器
pip install -e ".[gripper]"       # 可选：安装 CAN 夹爪依赖 litegrip
```

安装完成后运行以下命令确认环境正常：

```bash
lerobot-info
```

---

## 2. LeRobot 0.4.x CLI 入口一览

LeRobot 0.4.x **没有**顶层 `lerobot` 元命令，所有功能均为独立入口命令：

| 命令 | 用途 |
|---|---|
| `lerobot-info` | 查看当前环境与已安装的 LeRobot 版本信息 |
| `lerobot-find-port` | 通过插拔辅助识别新增/移除的串口设备 |
| `lerobot-find-cameras` | 探测 OpenCV / RealSense 相机并列出可用分辨率与帧率 |
| `lerobot-teleoperate` | 启动实时主从遥操（`--robot.type=litearm --teleop.type=litearm_leader`） |
| `lerobot-record` | 遥操录制 `LeRobotDataset` 或运行策略评估录制 |
| `lerobot-replay` | 将已录制数据集中的动作回放到从臂 |
| `lerobot-calibrate` | 标定检查入口（LiteArm 为绝对编码器，直接通过为空操作） |

---

## 3. 双臂 USB CDC 端口绑定

主臂与从臂使用完全相同的 USB VID:PID（`1d50:606f`），而 `/dev/ttyACM0` 与
`/dev/ttyACM1` 在重启或重新插拔后编号可能互换；省略 `--port` 时 `find_cdc_port()`
也只会返回第一个匹配项。

1. 在 Linux 下查看稳定的设备软链接：

   ```bash
   ls -l /dev/serial/by-id/
   ls -l /dev/serial/by-path/
   ```

2. 若两台设备的 USB 序列号不同，优先使用 `/dev/serial/by-id/<设备名>`。
3. 若两块板序列号相同（`/dev/serial/by-id/` 下只能看到一个链接），则改用绑定物理 USB
   口位置的 `/dev/serial/by-path/<物理路径>`。
4. 切勿让两个进程同时打开同一个 CDC 端口（例如一边跑测试脚本/上位机，一边启动
   `lerobot-*`），Linux 上会拆吃同一条字节流并报错锁冲突。

---

## 4. 相机探测与多节点筛选

1. 列出可用相机：

   ```bash
   lerobot-find-cameras
   ```

2. **多节点相机（例如 Orbbec Gemini 305）**：一台深度/RGB 相机会同时注册多个
   `/dev/video*` 视频节点（深度、红外、彩色）和元数据节点。`lerobot-find-cameras`
   在探测非彩色节点时打印 RealSense 或 OpenCV 超时日志属正常现象，只需选用支持
   YUYV/MJPG 的彩色图像节点即可。
3. 使用 `v4l2-ctl` 精确定位彩色节点与支持的格式：

   ```bash
   v4l2-ctl --list-devices
   v4l2-ctl -d /dev/videoN --list-formats-ext
   ```

4. `--robot.cameras` 中的 `width`、`height`、`fps` 必须匹配该节点实际支持的模式：

   ```text
   --robot.cameras="{front: {type: opencv, index_or_path: /dev/video4, width: 640, height: 480, fps: 30}}"
   ```

   - `litearm` 支持 0、1 或多路相机（相机键名不能包含 `.`）。
   - `litearm_grip_camera` 要求**严格配置 1 路相机**（面向 8 维策略部署）。

---

## 5. LiteGrip CAN 夹爪配置与遥操说明

1. **先以 1 Mbit/s 拉起 SocketCAN**：

   ```bash
   sudo ip link set can0 up type can bitrate 1000000
   ip -details link show can0
   ```

   重新插拔 USB-CAN 适配器后接口名可能变成 `can1`，请先用 `ip link show` 确认，并在
   CLI 中通过 `--robot.gripper.channel=can1` 指定。

2. **两端开关默认均为 `false`**：
   - `--robot.gripper.enabled=true`：开启从臂 CAN 夹爪控制器并在 `LiteArmRobot` 的
     观测与动作特征中加入 `gripper.pos`。
   - `--teleop.gripper_enabled=true`：在 `LiteArmLeader.action_features` 中加入
     `gripper.pos`。
   - 使用夹爪遥操或录数据时**两端必须同时设为 `true`**，否则不会写入 `gripper.pos`
     或因动作键缺失报错。

3. **当前遥操控制方式（`o` / `c` 两态开关）**：
   - 当 `--teleop.gripper_enabled=true` 时，`LiteArmLeader` 默认启动全局 `pynput`
     键盘监听（无桌面环境或缺少输入权限时会打印告警并保持初始状态）。
   - 按 **`o`** 下发张开目标 `gripper_open_rad`（默认 `1.3934` rad），按 **`c`**
     下发闭合抓取目标 `gripper_closed_rad`（默认 `0.0` rad）。
   - 当前键盘遥操路径仅提供两态开合（`LiteGripController` 将 `<= 0.5 * travel_rad`
     映射为抓取闭合，大于中点映射为张开），暂未接入连续开度硬件输入。

4. **标定来源**：
   - `litearm` 下默认使用随包出厂标定（或 `$LITEGRIP_CALIB`），也可显式传
     `--robot.gripper.calibration_file=...`。
   - `litearm_grip_camera` 要求在 `gripper.calibration_file` 与 `gripper.mount`
     之间**二选一**。

---

## 6. 遥操、录制、回放与策略部署

### 上电操作安全须知

- 确保工作区无障碍物，并将硬件急停放在触手可及的位置。
- 机械臂悬空时**切勿**使用 `kill -9` 强杀进程：中断 `250 Hz` 伺服流会在 `0.1 s` 后
  触发固件看门狗 fail-soft，导致机械臂卸力下垂。
- 正常退出（`Ctrl+C` 或脚本结束）会调用 `disconnect()`，停止上位机伺服线程并以零位移
  `movej` 把机械臂交回固件持位。

### 启动遥操

```bash
lerobot-teleoperate \
  --robot.type=litearm \
  --robot.port=/dev/serial/by-id/<follower> \
  --robot.id=follower \
  --teleop.type=litearm_leader \
  --teleop.port=/dev/serial/by-id/<leader> \
  --teleop.id=leader
```

### 录制数据集与回合重置窗口安全提示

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

- **回合之间（`reset_time_s` 与保存回合阶段）**：在 `dataset.save_episode()` 或视频
  编码阻塞主循环期间，以及进入下一回合前，请尽量保持主臂与从臂位姿接近；若两臂积累了
  较大角度差，下一回合开始时从臂会按 `speed_limit`（默认 `2.0 rad/s`）快速追赶主臂。
- `lerobot-record` 支持键盘快捷键：右方向键 `->` 提前结束当前回合，左方向键 `<-` 重录
  当前回合，`ESC` 停止录制。

### 数据回放与策略评估

```bash
# 在从臂上回放第 0 条回合
lerobot-replay \
  --robot.type=litearm \
  --robot.port=/dev/serial/by-id/<follower> \
  --robot.id=follower \
  --dataset.repo_id=local/litearm_demo \
  --dataset.episode=0

# 使用 litearm_grip_camera 部署训练好的 8 维策略（需显式开启双端使能开关）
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

## 7. 现场排查速查表

| 现象 | 原因 / 处理方式 |
|---|---|
| 提示找不到 `lerobot` 命令 | LeRobot 0.4.x 已拆分为 `lerobot-info`、`lerobot-teleoperate`、`lerobot-record` 等独立命令。 |
| 选错机械臂或第二台连不上 | 为 `--robot.port` 与 `--teleop.port` 分别指定 `/dev/serial/by-id/...` 或 `/dev/serial/by-path/...`。 |
| `Could not exclusively lock port` | 另一个进程正在占用同一串口，先关闭占用进程。 |
| `lerobot-find-cameras` 报超时/RealSense 错误 | 多节点相机（如 Gemini 305）含非彩色节点属正常现象，改用其中 YUYV/MJPG 彩色节点。 |
| 数据集缺少 `gripper.pos` | 确认**同时**传入 `--robot.gripper.enabled=true` 和 `--teleop.gripper_enabled=true`。 |
| `LiteGrip did not enable ... check that can0 is UP` | 执行 `sudo ip link set can0 up type can bitrate 1000000`，并用 `ip link` 核对接口名。 |
| 按 `o` / `c` 夹爪无响应 | 无桌面环境或 `pynput` 缺少监听权限；请在桌面会话中运行或由程序调用 `set_gripper_open()`。 |
| `litegrip is not installed` | 安装可选夹爪依赖：`pip install -e ".[gripper]"`。 |
