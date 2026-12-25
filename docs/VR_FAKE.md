# CoArm7 VR 遥操作仿真

本仓库的 Fake Hardware 支持在 200 Hz 控制循环内运行双臂 VR 跟随。Quest 前端和 `vr_teleop_msgs` 由 [MODI VR Teleop](https://github.com/modi-robot/modi_vr_teleop) 提供。这里的启动器使用 CoArm7 的离线硬件配置。

## 1. 准备环境与依赖

使用 Ubuntu 22.04 和 ROS 2 Humble。首次使用时，先按 [ROS 2 Humble 安装说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 配置软件源并安装 ROS Base 或 Desktop，再安装仿真、VR 前端和构建依赖。

```bash
sudo apt update
sudo apt install \
  build-essential cmake git python3 python3-colcon-common-extensions python3-yaml python3-pytest \
  libeigen3-dev libyaml-cpp-dev libspdlog-dev libgtest-dev libboost-system-dev libjsoncpp-dev libssl-dev \
  ca-certificates curl openssl iproute2 util-linux openssh-client \
  ros-humble-ament-cmake ros-humble-ament-cmake-gtest ros-humble-ament-cmake-pytest \
  ros-humble-ament-index-cpp ros-humble-ament-index-python \
  ros-humble-rclcpp ros-humble-rclcpp-action ros-humble-rclpy ros-humble-ros2run ros-humble-ros2pkg \
  ros-humble-builtin-interfaces ros-humble-std-msgs ros-humble-geometry-msgs \
  ros-humble-sensor-msgs ros-humble-diagnostic-msgs \
  ros-humble-rosidl-default-generators ros-humble-rosidl-default-runtime \
  ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-control-msgs \
  ros-humble-controller-manager-msgs ros-humble-moveit ros-humble-pilz-industrial-motion-planner \
  ros-humble-pinocchio ros-humble-eiquadprog ros-humble-xacro ros-humble-rviz2
```

首次构建需要联网，以下载并校验锁定的 [CanEvo SDK v0.0.4](https://github.com/modi-robot/modi_canevo_sdk/releases/tag/v0.0.4)。本流程使用 Fake Hardware，无需安装 MODI SDK、ADB 或连接实体机械臂。

## 2. 将两个仓库克隆到同一个工作区

以下命令创建一个用于 CoArm7 VR 仿真的工作区。后续命令都在 `~/coarm7_vr_ws` 执行。

```bash
mkdir -p ~/coarm7_vr_ws/src
cd ~/coarm7_vr_ws
git clone https://github.com/modi-robot/modi_coarm7_ros2.git src/modi_coarm7_ros2
git clone https://github.com/modi-robot/modi_vr_teleop.git src/modi_vr_teleop
```

如果已经克隆过两库，可复用已有目录。把下面的路径改为实际路径，并在同一工作区中各保留一份源码。

## 3. 编译联合工作区

普通 MoveIt 构建会跳过 `vr/` 中的可选包。联合构建需显式列出三个包目录和 VR 仓库的 `interfaces/`，其中包含 `vr_teleop_msgs`。

```bash
cd ~/coarm7_vr_ws
source /opt/ros/humble/setup.bash
export MODI_VR_DRIVER=ros2_control_interface
colcon build --base-paths src/modi_coarm7_ros2 \
  src/modi_coarm7_ros2/vr/{coarm7_dik,coarm7_kinematics,coarm7_vr_controller} \
  src/modi_vr_teleop src/modi_vr_teleop/interfaces \
  --packages-up-to coarm7_vr_controller modi_vr_teleop --cmake-clean-cache \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 4. 启动仿真并连接头显

让 Quest 3 与运行节点的 Ubuntu 主机接入可互相访问的可信局域网。在工作区终端运行以下命令，同时启动仿真和 VR 网页服务。

```bash
cd ~/coarm7_vr_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch coarm7_vr_controller vr_fake.launch.py rviz:=true lan:=true
```

1. 在 Quest 浏览器打开终端打印的 HTTPS 地址，核对证书指纹并输入配对码，然后点击 **Start Teleop**。
2. 按住一侧握键移动手柄，观察 RViz 中对应的手臂。松开握键观察制动。两侧握键松开时，可以按摇杆请求回位。
3. 结束时先松开握键，再退出头显会话并在启动终端按 `Ctrl+C`。

如果无桌面环境，可以用 `rviz:=false`。仅验证控制器时可加 `server:=false`。双网卡虚拟机若打印了 NAT 网卡地址，可在启动命令前设置 `TELEOP_HOST`，取头显所在局域网可达的桥接网卡 IPv4 地址。

## 5. 切换到 MoveIt

在另一个已加载同一工作区的终端执行。先松开两侧握键，等模型停稳。模式工具只接受运行中的离线 CoArm7 Hardware。

```bash
ros2 run coarm7_vr_controller mode moveit
```

这会停用 VR 关节控制器，并激活左右臂的轨迹控制器。用 `mode vr` 可切回。两个控制器在任一时刻只会有一方占用手臂关节。只使用 MoveIt 时可照原有方式独立启动。

```bash
ros2 launch coarm7_bringup offline.launch.py rviz:=true
```

ROS 2 的标准 MoveIt 入口与仿真测试可独立运行，本指南覆盖 Fake Hardware 路径。

## 许可

三个 VR 控制包采用本仓库的 [Apache-2.0](../LICENSE)。安装各包时会附带许可证全文。
