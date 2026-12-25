<p align="center">
  <img src="docs/images/modi.png" alt="墨的智能 MODI" width="300">
</p>

<h1 align="center">CoArm7 ROS2</h1>

<p align="center">
  基于 MoveIt2 的 CoArm7 双臂与夹爪控制
</p>

<p align="center">
  <img src="https://img.shields.io/badge/Version-v0.1.0-2f80ed" alt="Version v0.1.0">
  <img src="https://img.shields.io/badge/Platform-Linux-fcc624?logo=linux&amp;logoColor=black" alt="Linux">
  <img src="https://img.shields.io/badge/Arch-x86__64%20%7C%20ARM64-5c6bc0" alt="x86_64 and ARM64">
  <img src="https://img.shields.io/badge/ROS%202-Humble-22314e?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Planning-MoveIt%202-0082c9" alt="MoveIt2">
  <img src="https://img.shields.io/badge/CAN-SocketCAN-2e7d32" alt="SocketCAN">
</p>

<p align="center">
  <a href="docs/INSTALL.md"><strong>安装编译</strong></a>
  ·
  <a href="docs/CONFIGURATION.md"><strong>配置说明</strong></a>
  ·
  <a href="#hardware"><strong>真机运行</strong></a>
  ·
  <a href="#rviz"><strong>RViz 操作</strong></a>
  ·
  <a href="docs/REMOTE_RVIZ.md"><strong>远程 RViz（可选）</strong></a>
</p>

---

CoArm7 ROS 2 提供双臂运动规划、夹爪开合控制及 RViz 可视化操作，支持单臂、双臂和双夹爪联合目标。

| 功能 | 说明 |
| --- | --- |
| 双臂规划与执行 | 拖动末端或设置关节目标，使用 OMPL 规划运动 |
| 夹爪开合 | 选择 open / closed 或指定开度，使用 PTP 规划与终点式控制 |
| 离线演示 | 使用 fake 验证模型、规划和操作流程 |

<a id="hardware"></a>
## 真机运行

> **实机运行前：** 控制与 SYNC 周期为 **5 ms（200 Hz）**，控制器需要稳定的实时调度和 CAN 通信。请先完成 [实时权限与 CPU 配置](docs/CONFIGURATION.md#realtime)。通用模板不固定 CPU 编号；应按本机核心、内核及负载核对配置并验证周期，不能直接照搬其他机器的 CPU 编号。

完成 [安装编译](docs/INSTALL.md)，按 [配置说明](docs/CONFIGURATION.md) 准备实机配置。以下示例使用 `~/.config/coarm7/hardware_reviewed.yaml`。

```bash
source /opt/ros/humble/setup.bash
source ~/coarm7_ws/install/setup.bash
ros2 run coarm7_bringup start_coarm7.py --mode hardware \
  --hardware-config ~/.config/coarm7/hardware_reviewed.yaml
```

启动会读取反馈、使能保持并启动双臂与夹爪控制器。确认其他程序已交出 CAN，等待终端显示 `CoArm7 startup: Ready:` 后，在 RViz 中设置目标。

<a id="rviz"></a>
## RViz 操作

### 双臂规划与执行

1. Planning Group 选择 `left_arm`、`right_arm` 或 `both_arms`，Start State 选择 `<current>`。
2. 拖动末端标记或在 Joints 中设置目标；也可选择 `home` / `ready` 命名状态。
3. 点击 **Plan** 预览路径，再点击 **Execute**；也可直接使用 **Plan & Execute**。

**拖动末端设置目标**

![拖动末端进行双臂规划与执行](docs/images/arms-plan-execute.gif)

**修改关节角设置目标**

![修改关节角进行双臂规划与执行](docs/images/arms-joint-goal.gif)

### 夹爪开合

1. Planning Group 选择 `left_gripper`、`right_gripper` 或 `both_grippers`。
2. Goal State 选择 `open` / `closed`，或在 Joints 中设置夹爪关节角。
3. 点击 **Plan & Execute**，观察实际开合和反馈模型。

![夹爪开合操作](docs/images/grippers-open-close.gif)

## 离线演示

加载工作区后启动 fake，使用模拟反馈控制双臂和夹爪，RViz 操作方式与实机一致：

```bash
ros2 run coarm7_bringup start_coarm7.py --mode fake
```

## 许可证

除另有声明的第三方内容外，本仓库内容采用 [Apache License 2.0](LICENSE) 许可证。

CanEvo SDK 及其他第三方依赖遵循各自的许可证；本仓库的许可证不改变其授权条款。

## VR 遥操作仿真

双臂 VR 遥操作可使用 CoArm7 自带的 Fake Hardware。安装、启动与控制器切换见 [VR 仿真指南](docs/VR_FAKE.md)。
