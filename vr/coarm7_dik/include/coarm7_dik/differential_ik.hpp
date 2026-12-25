// SPDX-License-Identifier: Apache-2.0
// Modified for standalone CoArm7 ROS 2 use.
// Adapted to expose a standalone interface for the controller.

#pragma once

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <eiquadprog/eiquadprog-fast.hpp>
#include <set>
#include <utility>
#include <vector>

namespace coarm7_dik {

// All joint arrays use the same global order as q. SI units throughout.
struct Limits {
  double dt{};
  double linear{};
  double angular{};
  std::vector<std::pair<double, double>> position;
  std::vector<double> speed;
  std::vector<double> accel;
};

struct Twist {
  Eigen::Vector3d vel = Eigen::Vector3d::Zero();
  Eigen::Vector3d rot = Eigen::Vector3d::Zero();
  Twist() = default;
  Twist(const Eigen::Vector3d& linear, const Eigen::Vector3d& angular)
      : vel(linear), rot(angular) {}
};

// Additional per-cycle joint velocity bounds in arm order (rad/s).
// These only tighten the solver's normal speed, position and braking limits.
struct ServoBounds {
  std::array<std::pair<double, double>, 7> interval{};
  // Only used when the arm is released. The same hard constraints apply.
  std::array<double, 7> brake{};
};

struct DifferentialIkStatus {
  /// 速度模式为方向缩放比，伺服为限速比例乘加权误差降低率。零表示保持或制动。
  double scale{0.};
  /// 按特征长度归一后的最小奇异值。
  double sigma_min{0.};
  /// 剩余速度余量最小的执行器下标，无跟踪请求时为负。
  int joint_index{-1};
  /// eiquadprog 最后一次未成功的状态码，零表示正常。
  int qp_status{0};
  /// 本拍是否使用了伺服姿态让步。
  bool relaxed{false};
};

// One preallocated workspace per arm. Do not share across concurrent updates.
// Commit motion history only after all arms have passed downstream checks.
class DifferentialIk {
 public:
  // Indices are J1..J7 in chain order. Invalid configuration throws
  // std::invalid_argument before starting the control loop.
  DifferentialIk(const Limits& limits, const std::vector<std::size_t>& indices);

  /** @brief 按指令类型求可行末端速度，再锁定该速度优化构型。
   * @param[in] q 上次成功输出的位置。
   * @param[in] dq 上次成功输出的速度。
   * @param[in] rest 本段开始时的位置。
   * @param[in] masked 屏蔽的执行器。
   * @param[in] jacobian 当前臂世界系几何雅可比。
   * @param[in] desired 世界系目标速度。
   * @param[in] rotation_error 伺服目标相对当前姿态的旋转向量。
   * @param[in] servo
   * 伺服采用最近可行速度并允许受阻时让步姿态，速度模式保持方向。
   * @param[in,out] velocities 仅填入当前臂候选速度。
   * @param[out] achieved 实现的六维速度。
   * @param[out] diagnostics 跟踪进展、最小奇异值、限制轴下标、求解状态。
   * @return 能生成符合硬约束的跟踪或制动指令时为 true。
   */
  bool Solve(const std::vector<double>& q, const std::vector<double>& dq,
             const std::vector<double>& rest,
             const std::set<std::size_t>& masked,
             const Eigen::MatrixXd& jacobian, const Twist& desired,
             const Eigen::Vector3d& rotation_error, const bool& servo,
             std::vector<double>& velocities, Twist& achieved,
             DifferentialIkStatus& diagnostics);

  // Optional live intervals for direct, incremental flange tracking.
  bool Solve(const std::vector<double>& q, const std::vector<double>& dq,
             const std::vector<double>& rest,
             const std::set<std::size_t>& masked,
             const Eigen::MatrixXd& jacobian, const Twist& desired,
             const Eigen::Vector3d& rotation_error, const bool& servo,
             std::vector<double>& velocities, Twist& achieved,
             DifferentialIkStatus& diagnostics, const ServoBounds* bounds);

  // For a virtual wrist task, penalize proximal motion during turns. The
  // caller supplies a blended linear Jacobian and its wrist fraction [0,1].
  // Zero uses the original TCP objective, including for all brake steps.
  bool Solve(const std::vector<double>& q, const std::vector<double>& dq,
             const std::vector<double>& rest,
             const std::set<std::size_t>& masked,
             const Eigen::MatrixXd& jacobian, const Twist& desired,
             const Eigen::Vector3d& rotation_error, const bool& servo,
             std::vector<double>& velocities, Twist& achieved,
             DifferentialIkStatus& diagnostics, const ServoBounds* bounds,
             double wrist_fraction);

 private:
  /** @brief 计算本拍位置积分和随后的停车总行程。
   * @param[in] velocity 本拍候选关节速度，单位 rad/s。
   * @param[in] index 臂内关节下标。
   * @param[in] servo 是否还需为显式停车的加加速度约束预留行程。
   * @return 非负行程，单位 rad。
   */
  double StoppingTravel(const double& velocity, const int& index,
                        const bool& servo) const;

  /// 模型关节下标和世界系控制周期。
  std::vector<std::size_t> indices_;
  double dt_;

  /// 机械限位和制动可达速度范围。
  Eigen::VectorXd lower_, upper_, speed_, acceleration_, lo_, hi_, brake_;

  /// @brief 默认停车减速度与整机最小关节加速度限值中的较小值。
  double stop_acceleration_{0.};

  /// 末端限值。
  double linear_limit_{0.0};
  double angular_limit_{0.0};

  /// 不同等式秩的求解器。两个层级串行共享，均从冷启动解算。
  std::array<eiquadprog::solvers::EiquadprogFast, 7> solvers_;
  std::array<Eigen::MatrixXd, 7> equality_;
  std::array<Eigen::VectorXd, 7> rhs_;

  /// 左端不等式、严格正定目标、秩筛选和解向量。
  Eigen::MatrixXd bounds_, hessian_, task_, basis_;
  Eigen::VectorXd offsets_, gradient_, row_, solution_, candidate_;
};
}  // namespace coarm7_dik
