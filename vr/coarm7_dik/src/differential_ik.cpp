// SPDX-License-Identifier: Apache-2.0
// Modified for standalone CoArm7 ROS 2 use.
// This version uses caller-supplied limits and joint indices.
#include "coarm7_dik/differential_ik.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace coarm7_dik {
namespace {
constexpr double kJointTolerance = 1e-9;
constexpr int kQpMaxIterations = 100;
constexpr double kDerivativeRankTolerance = (1e-9);
constexpr double kLengthM = (0.25);
constexpr double kManipDamping = (0.025);
constexpr double kRestGain = (0.35);
constexpr double kMarginRad = (0.30);
constexpr double kLimitGain = (0.5);
constexpr double kManipGain = (0.015);
constexpr double kBiasLimit = (0.35);
constexpr double kContinuityWeight = (3.0);
constexpr double kScaleEps = (1e-6);
constexpr double kDamping = (1e-7);
constexpr double kElbowMarginRad = (2.0 * 3.14159265358979323846 / 180.0);
constexpr double kElbowDampingRangeRad = (0.6);
constexpr double kElbowDamping = (0.015);
constexpr double kMaxAngleRad = (3.14159265358979323846 / 180.0);
constexpr double kJointLimitMarginRad = (3.0 * 3.14159265358979323846 / 180.0);
constexpr double kJerkAccelerationScale = (3.0);

bool Positive(double value) { return std::isfinite(value) && value > 0.; }
}  // namespace

DifferentialIk::DifferentialIk(const Limits& limits,
                               const std::vector<std::size_t>& indices)
    : indices_(indices),
      dt_(limits.dt),
      stop_acceleration_(8.0),
      linear_limit_(limits.linear),
      angular_limit_(limits.angular) {
  constexpr int n = 7;
  const auto count = limits.position.size();
  if (!Positive(dt_) || !Positive(linear_limit_) || !Positive(angular_limit_) ||
      indices.size() != n || limits.speed.size() != count ||
      limits.accel.size() != count ||
      std::set<std::size_t>(indices.begin(), indices.end()).size() != n)
    throw std::invalid_argument(
        "Expected seven distinct axes, consistent limits and positive "
        "period/TCP speeds");

  // Stopping is shared by both arms, using the lowest actuator acceleration.
  for (const double a : limits.accel) {
    if (!Positive(a)) throw std::invalid_argument("Invalid acceleration");
    stop_acceleration_ = std::min(stop_acceleration_, a);
  }
  for (auto* v :
       {&lower_, &upper_, &speed_, &acceleration_, &lo_, &hi_, &brake_})
    v->resize(n);
  for (int i = 0; i < n; ++i) {
    const auto j = indices[i];
    if (j >= count)
      throw std::invalid_argument("Arm index outside supplied limits");
    const auto [lower, upper] = limits.position[j];
    if (!std::isfinite(lower) || !std::isfinite(upper) ||
        lower + kJointLimitMarginRad >= upper - kJointLimitMarginRad ||
        !Positive(limits.speed[j]) || !Positive(dt_ * limits.accel[j]))
      throw std::invalid_argument("Invalid joint limits");
    lower_[i] = lower;
    upper_[i] = upper;
    speed_[i] = limits.speed[j];
    acceleration_[i] = limits.accel[j];
  }
  const int dim = n + 1;
  bounds_ = Eigen::MatrixXd::Zero(2 * dim, dim);
  bounds_.topRows(dim).setIdentity();
  bounds_.bottomRows(dim).diagonal().setConstant(-1.);
  offsets_.resize(2 * dim);
  hessian_.resize(dim, dim);
  basis_.resize(6, dim);
  task_.resize(6, dim);
  for (auto* v : {&gradient_, &row_, &solution_, &candidate_}) v->resize(dim);
  for (int r = 0; r <= std::min(6, dim); ++r) {
    solvers_[r].reset(dim, r, 2 * dim);
    solvers_[r].setMaxIter(kQpMaxIterations);
    equality_[r].resize(r, dim);
    rhs_[r].resize(r);
  }
}

double DifferentialIk::StoppingTravel(const double& velocity, const int& index,
                                      const bool& servo) const {
  const double v = std::abs(velocity);
  if (v == 0.) return 0.;
  const double dv = acceleration_[index] * dt_;
  const double k = std::ceil(v / dv);
  const double discrete = dt_ * k * (v - .5 * (k - 1.) * dv);
  if (!servo) return discrete;

  // StopMotion 从零加速度开始，逐轴按对称 S 曲线刹停。加速度曲线
  // 分三角形和梯形两种，制动行程为初速乘以半程时间，另计本拍位移。
  const double a = stop_acceleration_;
  const double jerk = a * kJerkAccelerationScale;
  const double ramp_time = a / jerk;
  const double half_time =
      v <= a * ramp_time ? std::sqrt(v / jerk) : .5 * (v / a + ramp_time);
  return std::max(discrete, v * (dt_ + half_time));
}

bool DifferentialIk::Solve(const std::vector<double>& q,
                           const std::vector<double>& dq,
                           const std::vector<double>& rest,
                           const std::set<std::size_t>& masked,
                           const Eigen::MatrixXd& jacobian,
                           const Twist& desired,
                           const Eigen::Vector3d& rotation_error,
                           const bool& servo, std::vector<double>& velocities,
                           Twist& achieved, DifferentialIkStatus& diagnostics) {
  return Solve(q, dq, rest, masked, jacobian, desired, rotation_error, servo,
               velocities, achieved, diagnostics, nullptr);
}

bool DifferentialIk::Solve(
    const std::vector<double>& q, const std::vector<double>& dq,
    const std::vector<double>& rest, const std::set<std::size_t>& masked,
    const Eigen::MatrixXd& jacobian, const Twist& desired,
    const Eigen::Vector3d& rotation_error, const bool& servo,
    std::vector<double>& velocities, Twist& achieved,
    DifferentialIkStatus& diagnostics, const ServoBounds* bounds) {
  return Solve(q, dq, rest, masked, jacobian, desired, rotation_error, servo,
               velocities, achieved, diagnostics, bounds, 0.);
}

bool DifferentialIk::Solve(
    const std::vector<double>& q, const std::vector<double>& dq,
    const std::vector<double>& rest, const std::set<std::size_t>& masked,
    const Eigen::MatrixXd& jacobian, const Twist& desired,
    const Eigen::Vector3d& rotation_error, const bool& servo,
    std::vector<double>& velocities, Twist& achieved,
    DifferentialIkStatus& diagnostics, const ServoBounds* bounds,
    double wrist_fraction) {
  if (!(wrist_fraction >= 0. && wrist_fraction <= 1.) ||
      (!servo && wrist_fraction != 0.))
    return false;
  const int n = static_cast<int>(indices_.size()), dim = n + 1;
  diagnostics = {};
  if (n <= 0 || jacobian.rows() != 6 || jacobian.cols() != n ||
      q.size() != dq.size() || q.size() != rest.size() ||
      velocities.size() != q.size() ||
      !(dt_ > 0 && linear_limit_ > 0 && angular_limit_ > 0) ||
      !std::isfinite(linear_limit_) || !std::isfinite(angular_limit_) ||
      !desired.vel.allFinite() || !desired.rot.allFinite() ||
      !rotation_error.allFinite() || !jacobian.allFinite())
    return false;

  // 半隐式积分 q+=dt*v。含首步在内，k 步制动距离为
  // dt*(k*v - k*(k-1)*a*dt/2)，对可用行程精确求逆。
  constexpr double tol = kJointTolerance;
  constexpr double margin = kJointLimitMarginRad;
  constexpr int kElbow = 3;
  const bool protect_elbow = servo || bounds;
  for (int i = 0; i < n; ++i) {
    const auto j = indices_[i];
    if (j >= q.size() || !std::isfinite(rest[j]) || !std::isfinite(dq[j]))
      return false;
    const double dv = acceleration_[i] * dt_;
    if (!std::isfinite(dv) || dv <= 0 || !std::isfinite(speed_[i]) ||
        speed_[i] <= 0 || lower_[i] + margin >= upper_[i] - margin ||
        !(q[j] >= lower_[i] - tol && q[j] <= upper_[i] + tol))
      return false;
    for (int sign : {-1, 1}) {
      // 原始限位校验起点，规划限位约束输出。已在余量区时，
      // 向外可用行程为零，仍允许静止或向内退出。
      const double distance = std::max(
          0., (sign > 0 ? upper_[i] - q[j] : q[j] - lower_[i]) - margin);
      double vmax = speed_[i];
      if (distance == 0.) {
        vmax = 0.;
      } else if (servo && StoppingTravel(vmax, i, servo) > distance) {
        // 行程随速度单调增加，固定迭代次数，始终取可停稳的一侧。
        double valid = 0., invalid = vmax;
        for (int step = 0; step < 28; ++step) {
          const double v = .5 * (valid + invalid);
          if (StoppingTravel(v, i, servo) <= distance)
            valid = v;
          else
            invalid = v;
        }
        vmax = valid;
      } else if (!servo && distance < dt_ * vmax * (1 + vmax / dv)) {
        const double k = std::max(
            1., std::ceil((std::sqrt(1 + 8 * distance / (dv * dt_)) - 1) * .5));
        vmax = std::min(vmax, distance / (k * dt_) + .5 * (k - 1) * dv);
      }
      // 越界目标会让 J4 反复穿过零位。仅限制向伸直方向的速度，
      // 按剩余角度减速，已在余量内时不强制回弹，也不限制屈肘回拉。
      if (protect_elbow && i == kElbow && sign * q[j] < 0.) {
        const double room = std::max(0., std::abs(q[j]) - kElbowMarginRad);
        // 速度上限每拍最多收紧 a*dt。若接管时已有速度，保留可行制动。
        const double rate = std::min(1. / dt_, acceleration_[i] / speed_[i]);
        vmax = std::min(vmax, std::max(sign * dq[j] - dv, rate * room));
      }
      if (masked.count(j)) vmax = 0;
      if (sign > 0)
        hi_[i] = std::min(vmax, dq[j] + dv);
      else
        lo_[i] = std::max(-vmax, dq[j] - dv);
    }
    if (bounds) {
      const auto [lo, hi] = bounds->interval[i];
      if (!std::isfinite(lo) || !std::isfinite(hi) || lo > 0. || hi < 0.)
        return false;
      // An encoder may stop between two updates. Keep the fastest feasible
      // deceleration when the new soft bound tightens more than a * dt.
      lo_[i] = std::max(lo_[i], std::min(lo, dq[j] + dv));
      hi_[i] = std::min(hi_[i], std::max(hi, dq[j] - dv));
    }
    if (lo_[i] > hi_[i] + tol) return false;
    lo_[i] = std::min(lo_[i], hi_[i]);
    const double preferred = bounds && !servo ? bounds->brake[i] : 0.;
    if (!std::isfinite(preferred)) return false;
    brake_[i] = std::clamp(preferred, lo_[i], hi_[i]);
  }

  using Matrix6 = Eigen::Matrix<double, 6, 6>;
  using Vector6 = Eigen::Matrix<double, 6, 1>;
  Vector6 target;
  target << desired.vel, desired.rot;
  double scale_limit = 1.;
  if (desired.vel.norm() > linear_limit_)
    scale_limit = linear_limit_ / desired.vel.norm();
  if (desired.rot.norm() > angular_limit_)
    scale_limit = std::min(scale_limit, angular_limit_ / desired.rot.norm());
  if (!std::isfinite(target.squaredNorm())) return false;
  task_.leftCols(n) = jacobian;
  task_.col(n) = -target;
  task_.bottomRows(3) *= kLengthM;
  Matrix6 gram;
  gram.noalias() = task_.leftCols(n) * task_.leftCols(n).transpose();
  if (!gram.allFinite()) return false;
  const Eigen::SelfAdjointEigenSolver<Matrix6> spectrum(gram);
  if (spectrum.info() != Eigen::Success) return false;
  diagnostics.sigma_min = std::sqrt(std::max(0., spectrum.eigenvalues()[0]));
  offsets_.head(n) = -lo_;
  offsets_.segment(dim, n) = hi_;
  offsets_[n] = 0.;
  offsets_[dim + n] = scale_limit;
  candidate_.head(n) = brake_;
  candidate_[n] = 0.;

  // ServoLine 在限速后的目标附近求加权最小二乘解。转动用特征长度
  // 换算到平移量纲，辅助变量只约束角速度沿目标方向，不锁定平移方向。
  // 非伺服分支使用同一比例缩放六维速度，保留请求方向。
  const Vector6 requested = -scale_limit * task_.col(n);
  const double requested_norm = requested.norm();
  // In a fast turn a change of axis may be impossible in a single tick.
  // Cross-fade only the objective. Keep all bounds and the original solver
  // for slow tracking, release, pose control and the legacy tool mode.
  const double turn = bounds && wrist_fraction > 0.
                          ? std::clamp((desired.rot.norm() - 1.5) / 1.5, 0., 1.)
                          : 0.;
  bool translation_blocked = true;
  for (int stage = 0; stage < 3 && target.squaredNorm() > 1.e-22; ++stage) {
    const bool secondary = stage == 2;
    // At speed, matching the exact axis can strand useful wrist motion
    // even above 60% progress. Compare both solutions, retaining the
    // strict one unless the full twist error decreases within one degree.
    const bool transition = stage == 1 && turn > 0. && candidate_[n] < 1.;
    if (stage == 1 && !transition &&
        (!servo || !translation_blocked || desired.vel.norm() <= 1.e-10 ||
         rotation_error.norm() > kMaxAngleRad))
      continue;
    if (secondary && candidate_[n] <= kScaleEps) break;
    // 先严格跟踪角速度方向。平移受阻或快速转腕无法跟上时再尝试近似解。
    // 次任务固定主任务实际实现的六维速度，不再沿原目标重建速度。
    const int first_row = secondary || !servo ? 0 : (stage == 0 ? 3 : 6);
    int rank = 0;
    for (int r = first_row; r < 6 && rank < dim; ++r) {
      row_ = task_.row(r).transpose();
      if (secondary) row_[n] = 0.;
      for (int pass = 0; pass < 2; ++pass)
        for (int k = 0; k < rank; ++k)
          row_ -= basis_.row(k).dot(row_) * basis_.row(k).transpose();
      const double norm = row_.norm();
      if (norm > kDerivativeRankTolerance)
        basis_.row(rank++) = row_.transpose() / norm;
    }
    if (secondary && rank >= n) break;
    auto& eq = equality_[rank];
    auto& rhs = rhs_[rank];
    eq = basis_.topRows(rank);
    rhs.setZero();
    hessian_.setZero();
    gradient_.setZero();
    if (!secondary) {
      hessian_.diagonal().setConstant(kDamping);
      if (servo) {
        // min ||J dq - v||² + λ||dq||²。微小正则项保证冗余构型下仍正定。
        const auto j = task_.leftCols(n);
        hessian_.topLeftCorner(n, n).noalias() += j.transpose() * j;
        // 伸直附近微小的径向误差会被放大为很大的关节速度。
        // 只增加关节速度项的阻尼，保留角速度等式和零空间任务优先级。
        if (protect_elbow) {
          const double ratio = q[indices_[kElbow]] / kElbowDampingRangeRad;
          const double damping =
              kElbowDamping * std::max(0., 1. - ratio * ratio);
          hessian_.diagonal().head(n).array() += damping * damping;
        }
        gradient_.head(n).noalias() = -j.transpose() * requested;
        // This is a soft velocity cost. Never lock the shoulder or elbow,
        // particularly at wrist limits. Offset the higher angular priority
        // with a higher proximal cost so the wrist remains preferred.
        if (wrist_fraction > 0.)
          hessian_.diagonal().head(4).array() +=
              (.04 + .65 * turn) * wrist_fraction * wrist_fraction;
        if (bounds || wrist_fraction > 0.) {
          // Penalize lateral drift, especially while turning in place. The
          // rotational rows already carry the characteristic length factor.
          // All temporaries have a fixed size on the control thread.
          const double lateral = bounds ? 16. - 12. * turn : 0.;
          const double turn_extra =
              (bounds ? 1. : 0.) + (6. + 230. * turn) * wrist_fraction;
          const Eigen::Vector3d v = requested.head<3>();
          const Eigen::Vector3d unit = v / std::max(.01, v.norm());
          const Eigen::Matrix<double, 3, 7> jt = task_.topLeftCorner<3, 7>();
          const Eigen::Matrix<double, 3, 7> jr = task_.block<3, 7>(3, 0);
          // Weight the full wrist velocity error as the angular task rises.
          // A lateral cost alone lets the solver buy rotation by overshooting
          // along the direction of the hand. This carries no position debt.
          if (turn > 0.) {
            const double linear = 60. * turn * wrist_fraction;
            hessian_.topLeftCorner<7, 7>().noalias() +=
                linear * jt.transpose() * jt;
            gradient_.head<7>().noalias() -=
                linear * jt.transpose() * requested.head<3>();
          }
          if (transition) {
            const Eigen::Vector3d axis = desired.rot.normalized();
            const Eigen::Matrix<double, 3, 7> off_axis =
                jr - axis * (axis.transpose() * jr);
            hessian_.topLeftCorner<7, 7>().noalias() +=
                40. * off_axis.transpose() * off_axis;
          }
          const Eigen::Matrix<double, 3, 7> side =
              jt - unit * (unit.transpose() * jt);
          hessian_.topLeftCorner<7, 7>().noalias() +=
              lateral * side.transpose() * side;
          hessian_.topLeftCorner<7, 7>().noalias() +=
              turn_extra * jr.transpose() * jr;
          gradient_.head<7>().noalias() -=
              turn_extra * jr.transpose() * requested.tail<3>();
        }
        if (bounds) {
          // Prefer a continuous allocation across the seven joints, including
          // the primary task when the preferred rotation axis changes.
          // Scale with the same wrist / fast-turn blend as angular tracking.
          // No pose backlog, and no change to any inequality or stop solve.
          const double continuity = .06 + 11. * turn * wrist_fraction;
          for (int i = 0; i < n; ++i) {
            hessian_(i, i) += continuity;
            gradient_[i] -= continuity * dq[indices_[i]];
          }
        }
        gradient_[n] = -kDamping * scale_limit;
      } else {
        hessian_(n, n) = 1.;
        gradient_[n] = -1.;
      }
    } else {
      rhs.noalias() = -eq * candidate_;
      hessian_.setIdentity();
      // In the redundancy space prefer the wrist without changing the
      // primary six-dimensional result, even at rank-deficient poses.
      // Keep the wrist preference but let the proximal axes share a
      // fast turn before a single wrist axis runs out of acceleration.
      if (wrist_fraction > 0.)
        hessian_.diagonal().head(4).array() +=
            (25. - 15. * turn) * wrist_fraction;
      gradient_[n] = -candidate_[n];
      // d log det(JJ'+lambda² I)/2 = tr(J' (JJ'+lambda² I)^-1 dJ)。
      // 串联链几何雅可比的列导数由世界轴叉乘直接得到。
      const double lambda = kManipDamping;
      const Matrix6 inverse = spectrum.eigenvectors() *
                              (spectrum.eigenvalues().array() + lambda * lambda)
                                  .inverse()
                                  .matrix()
                                  .asDiagonal() *
                              spectrum.eigenvectors().transpose();
      const double gain =
          std::min(1., candidate_[n] * task_.col(n).norm() / kManipDamping);
      for (int k = 0; k < n; ++k) {
        const auto j = indices_[k];
        const Eigen::Vector3d axis = jacobian.col(k).tail<3>();
        double manipulability = 0.;
        for (int i = 0; i < n; ++i) {
          const Eigen::Vector3d omega = jacobian.col(i).tail<3>();
          Vector6 derivative;
          if (i > k) {
            derivative.head<3>() = axis.cross(jacobian.col(i).head<3>());
            derivative.tail<3>() = kLengthM * axis.cross(omega);
          } else {
            derivative.head<3>() = omega.cross(jacobian.col(k).head<3>());
            derivative.tail<3>().setZero();
          }
          manipulability += task_.col(i).dot(inverse * derivative);
        }
        const double zone = kMarginRad;
        double escape = std::max(0., 1 - (q[j] - lower_[k] - margin) / zone) -
                        std::max(0., 1 - (upper_[k] - q[j] - margin) / zone);
        const double bias = kRestGain * (rest[j] - q[j]) + kLimitGain * escape +
                            kManipGain * manipulability;
        gradient_[k] = -(kContinuityWeight * dq[j] +
                         gain * std::clamp(bias, -kBiasLimit, kBiasLimit)) /
                       (1. + kContinuityWeight);
      }
    }
    if (!gradient_.allFinite() || !hessian_.allFinite()) return false;
    auto& qp = solvers_[rank];
    const auto status = qp.solve_quadprog(hessian_, gradient_, eq, rhs, bounds_,
                                          offsets_, solution_);
    if (status != eiquadprog::solvers::EIQUADPROG_FAST_OPTIMAL) {
      diagnostics.qp_status = status;
      // 正定目标和有限速度区间下，反向时等式与加速度约束冲突也可能
      // 返回 UNBOUNDED。丢弃该解，保留已验证的主任务或逐轴制动候选。
      if (secondary ||
          status == eiquadprog::solvers::EIQUADPROG_FAST_INFEASIBLE ||
          status == eiquadprog::solvers::EIQUADPROG_FAST_UNBOUNDED)
        continue;
      return false;
    }
    if (!solution_.allFinite()) return false;
    if ((solution_.head(n).array() < lo_.array() - tol).any() ||
        (solution_.head(n).array() > hi_.array() + tol).any() ||
        solution_[n] < -tol || solution_[n] > scale_limit + tol)
      continue;
    const Vector6 twist = jacobian * solution_.head(n);
    if (!twist.allFinite()) return false;
    if (twist.head<3>().norm() > linear_limit_ + tol ||
        twist.tail<3>().norm() > angular_limit_ + tol)
      continue;
    if (secondary) {
      const Vector6 primary = jacobian * candidate_.head(n);
      if ((twist - primary).norm() > tol) continue;
      solution_[n] = candidate_[n];
    } else if (servo) {
      if (stage == 0 &&
          (twist.tail<3>() - solution_[n] * desired.rot).norm() > tol)
        continue;
      if (stage == 1 &&
          (rotation_error - dt_ * twist.tail<3>()).norm() > kMaxAngleRad)
        continue;
      Vector6 residual = twist;
      residual.tail<3>() *= kLengthM;
      residual -= requested;
      // 投影后一般不再共线。以相对误差的减少量表示跟踪进展，
      // 没有改善时使用可行制动，避免把反向惯性当成新的跟踪目标。
      const double progress =
          scale_limit * (1. - residual.norm() / requested_norm);
      if (progress <= candidate_[n] + kScaleEps) continue;
      const double along = twist.head<3>().dot(desired.vel);
      translation_blocked = along <= kScaleEps * desired.vel.squaredNorm();
      // A nearly stationary wrist can still make positive angular progress.
      // The one-degree check and full twist improvement test above still apply.
      if (stage == 1 && translation_blocked &&
          !(transition && twist.tail<3>().dot(desired.rot) > 0.))
        continue;
      diagnostics.relaxed = stage == 1;
      solution_[n] = progress;
    } else if (solution_[n] <= kScaleEps ||
               (twist - target * solution_[n]).norm() > tol) {
      continue;
    }
    candidate_ = solution_;
  }
  // 制动同样受末端速度、关节约束，不能因主任务无解跳过校验。
  const Vector6 result = jacobian * candidate_.head(n);
  if (!result.allFinite() || result.head<3>().norm() > linear_limit_ + tol ||
      result.tail<3>().norm() > angular_limit_ + tol)
    return false;
  diagnostics.scale = candidate_[n];
  double min_slack = std::numeric_limits<double>::infinity();
  for (int i = 0; i < n; ++i) {
    const auto j = indices_[i];
    const double v = candidate_[i], slack = std::min(v - lo_[i], hi_[i] - v);
    if (slack < min_slack) {
      min_slack = slack;
      diagnostics.joint_index = static_cast<int>(j);
    }
    if (!std::isfinite(v) || slack < -tol || std::abs(v) > speed_[i] + tol ||
        std::abs(v - dq[j]) > acceleration_[i] * dt_ + tol ||
        q[j] + dt_ * v < std::min(q[j], lower_[i] + margin) - tol ||
        q[j] + dt_ * v > std::max(q[j], upper_[i] - margin) + tol)
      return false;
  }
  for (int i = 0; i < n; ++i) velocities[indices_[i]] = candidate_[i];
  if (target.squaredNorm() <= 1.e-22) diagnostics.joint_index = -1;
  achieved = Twist(result.head<3>(), result.tail<3>());
  return true;
}
}  // namespace coarm7_dik
