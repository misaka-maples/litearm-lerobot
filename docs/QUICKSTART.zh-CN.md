# LiteArm LeRobot 快速上手

一页跑通标准流程：**安装 -> 绑定双臂端口 -> 遥操 -> 录制数据集**。
关于多节点相机筛选、SocketCAN 细节、回放与策略部署，请见
[OPERATOR_GUIDE.zh-CN.md](OPERATOR_GUIDE.zh-CN.md)。 · English: [QUICKSTART.md](QUICKSTART.md)

---

## 1. 安装到你的 LeRobot 环境

```bash
pip install "litearm-python @ git+https://github.com/nexform-tech/litearm-python"
pip install -e .                  # 机械臂 + 相机 + LiteArmLeader 遥操插件
pip install -e ".[gripper]"       # 如需使用 LiteGrip CAN 夹爪，请追加此项
lerobot-info                      # 验证当前环境中的 lerobot CLI 可用
```

## 2. 使用稳定端口路径绑定主/从双臂

主臂与从臂的 USB VID:PID 均为 `1d50:606f`，且 `find_cdc_port()` 只会返回第一个匹配项。
双臂连接务必显式指定 `/dev/serial/by-id/`（若两块板序列号完全一致，则改用 `/dev/serial/by-path/`）：

```bash
ls -l /dev/serial/by-id/
# 或逐一插拔机械臂后执行：
lerobot-find-port
```

## 3. 可选：准备相机与 LiteGrip CAN

- **相机**：运行 `lerobot-find-cameras`（或 `v4l2-ctl --list-devices`）确认可用的彩色节点
  （如索引号或 `/dev/videoN`）。Orbbec Gemini 305 等多节点相机会暴露多个非彩色/元数据节点，
  探测时可能打印超时或 RealSense 报错；只取其中支持 YUYV/MJPG 的彩色节点即可。
- **LiteGrip CAN**：连接前先以 1 Mbit/s 拉起 `can0`：

```bash
sudo ip link set can0 up type can bitrate 1000000
ip -details link show can0
```

## 4. 启动主从遥操（纯机械臂 或 机械臂+夹爪）

清空工作区并把急停放在手边。主臂会进入固件零重力拖动模式（`zero_g=True`），从臂按
`servo_hz=250` 跟随。

```bash
# 纯机械臂遥操
lerobot-teleoperate \
  --robot.type=litearm --robot.port=/dev/serial/by-id/<follower> --robot.id=follower \
  --teleop.type=litearm_leader --teleop.port=/dev/serial/by-id/<leader> --teleop.id=leader

# 机械臂 + LiteGrip 夹爪遥操（键盘按 o 张开、c 闭合抓取；两端开关必须同时启用）
lerobot-teleoperate \
  --robot.type=litearm --robot.port=/dev/serial/by-id/<follower> --robot.id=follower \
  --robot.gripper.enabled=true --robot.gripper.channel=can0 \
  --teleop.type=litearm_leader --teleop.port=/dev/serial/by-id/<leader> --teleop.id=leader \
  --teleop.gripper_enabled=true
```

## 5. 录制数据集

`--robot.gripper.enabled` 与 `--teleop.gripper_enabled` 默认均为 `false`，需要录制
`gripper.pos` 时两者必须同时开启。在回合间隔的 `reset_time_s` 窗口内，尽量避免主臂与从臂产生过大位姿差。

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
