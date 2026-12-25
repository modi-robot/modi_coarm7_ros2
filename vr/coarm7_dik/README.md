# CoArm7 微分逆运动学

`coarm7_dik` 为一条七轴 CoArm7 臂计算一个控制周期的候选关节速度。保留分层二次规划、速度与加速度限制、关节限位前制动、J4 伸直保护和零空间姿态优化。控制器负责给出已对齐的状态、计算正运动学、检查碰撞并提交指令。

## 使用

依赖 Eigen3 和 eiquadprog。库通过 ament 导出 CMake 目标。ROS 2 节点和硬件均可离线。

```cmake
find_package(coarm7_dik REQUIRED)
target_link_libraries(my_target PRIVATE coarm7_dik::coarm7_dik)
```

包含 `coarm7_dik/differential_ik.hpp`。每臂单独构造一个 `coarm7_dik::DifferentialIk`，在循环外分配。构造时提供 `Limits` 和按 J1 至 J7 排列的全局关节下标。配置无效时抛出 `std::invalid_argument`。应用关节限位后再构造，限位变更需在停止后重新构造。

| 输入 | 约定 |
|---|---|
| `Limits` | `dt` 单位为秒，200 Hz 对应 0.005。末端线速度与角速度上限单位为 m/s、rad/s。全局关节位置范围、最大速度和加速度单位依次为 rad、rad/s、rad/s² |
| `q, dq, rest` | 上次有效指令位置和速度、本段初始参考姿态。与限位和输出共用同一关节顺序，激活时从实测状态对齐 |
| `masked` | 当前要求速度为零的关节全局下标，已有速度时可能与加速度约束冲突 |
| `jacobian` | 6×7 TCP 几何雅可比，上三行为线速度，下三行为角速度，按臂内 J1 至 J7 排列 |
| `desired, rotation_error` | TCP 目标速度和旋转误差向量，均与雅可比在同一坐标系。旋转误差由目标旋转乘当前旋转的转置取轴角得到 |
| `servo` | true 时优先跟踪可行位姿速度，允许小范围姿态让步。false 时按比例缩放六维速度 |

当前模型的 TCP 为 `L_4C2_ee_link_4`、`R_4C2_ee_link_4`。若目标在整机坐标系，Pinocchio 应使用同一整机模型的 `LOCAL_WORLD_ALIGNED` 帧雅可比。对本项目的 MoveIt 组，`getJacobian(group)` 使用各臂根关节父连杆坐标系。取该父连杆到整机的旋转矩阵 R，将雅可比的上下两个 3×7 块分别左乘 R。保持同一 TCP 参考点，避免重复叠加工具偏移或旋转。换模型后建议用正运动学中心差分复核。

## 输出与边界

`Solve()` 返回 true 表示本拍有可行速度，可能是制动。输出向量应预分配为全局关节数，仅改写本臂对应元素。`scale` 为零时检查制动状态。`qp_status` 记录尝试过的未成功求解，后续仍可能有可行候选。返回 false 时丢弃整个双臂候选，走控制器故障处置流程。

双臂控制应在两次调用后共同校验。按 `q_next = q + dt * dq_cmd` 积分，再检查正解残差、跟随偏差、限位与场景碰撞。两臂都通过后才能推进历史。此库不占用关节接口，编译安装后不改变轨迹控制器的行为。

## 单元测试

在 ROS 2 工作区根目录执行以下命令。

```bash
colcon build --base-paths src/modi_coarm7_ros2/vr/coarm7_dik --packages-select coarm7_dik --cmake-args -DBUILD_TESTING=ON
colcon test --base-paths src/modi_coarm7_ros2/vr/coarm7_dik --packages-select coarm7_dik --return-code-on-test-failure
colcon test-result --test-result-base build/coarm7_dik --verbose
```
