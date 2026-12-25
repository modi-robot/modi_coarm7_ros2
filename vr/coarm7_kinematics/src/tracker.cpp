// SPDX-License-Identifier: Apache-2.0
// Modified for CoArm7 ROS 2 pose tracking and candidate verification.

#include "coarm7_kinematics/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <stdexcept>

namespace coarm7_kinematics {
namespace {
constexpr std::size_t kAxes = 14;
// Pose tracking and verification thresholds.
constexpr double kGain = 25.;
constexpr double kFkDistance = 0.0005;
constexpr double kFkAngle = 0.00174532925199433;
constexpr double kMaxRelaxedAngle = 0.0174532925199433;

bool ValidPose(const Eigen::Isometry3d& pose) {
  const auto r = pose.linear();
  return pose.matrix().allFinite() && r.isUnitary(1.e-7) &&
         r.determinant() > 0. &&
         pose.matrix().row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1), 1.e-9);
}
}  // namespace

struct Tracker::Impl {
  pinocchio::Model model;
  std::unique_ptr<pinocchio::Data> data;
  Eigen::VectorXd config;
  pinocchio::Data::Matrix6x full;
  Eigen::MatrixXd jac{6, 7};
  std::array<int, kAxes> q_index{}, v_index{};
  std::array<pinocchio::FrameIndex, 2> frame{}, flange{};
  std::array<double, 2> elbow_brake{};
  std::array<std::unique_ptr<coarm7_dik::DifferentialIk>, 2> solver,
      brake_solver;
  const std::set<std::size_t> unmasked{};
  Joints position = Joints(kAxes);
  Joints velocity = Joints(kAxes);
  coarm7_dik::Limits limits;

  Impl(const std::string& urdf, const coarm7_dik::Limits& requested,
       const Joints& brake_accel, Endpoint endpoint)
      : limits(requested) {
    if (limits.position.size() != kAxes || limits.speed.size() != kAxes ||
        limits.accel.size() != kAxes)
      throw std::invalid_argument("Expected 14 joint limits");
    if (!brake_accel.empty()) {
      if (brake_accel.size() != kAxes)
        throw std::invalid_argument("Expected 14 braking limits");
      // DifferentialIk::StoppingTravel reserves an S-curve stop with
      // acceleration min(8, all configured joint accelerations). Keep at
      // least this reserve per axis, including the high-acceleration OS
      // profile.
      for (std::size_t i = 0; i < kAxes; ++i)
        if (!std::isfinite(brake_accel[i]) ||
            brake_accel[i] < std::min(8., limits.accel[i]))
          throw std::invalid_argument("Insufficient reserved deceleration");
    }
    pinocchio::urdf::buildModelFromXML(urdf, model);
    data = std::make_unique<pinocchio::Data>(model);
    config.setZero(model.nq);
    full.resize(6, model.nv);
    for (std::size_t arm = 0; arm < 2; ++arm) {
      const std::string side = arm == 0 ? "L_" : "R_";
      const auto tcp =
          side + (endpoint == Endpoint::Flange ? "Link8" : "4C2_ee_link_4");
      if (endpoint == Endpoint::Flange &&
          (model.nv != int(kAxes) ||
           model.existFrame(side + "4C2_base_link", pinocchio::BODY)))
        throw std::invalid_argument(
            "Arm-only operation requires the bare 14-axis model");
      if (!model.existFrame(tcp, pinocchio::BODY))
        throw std::invalid_argument("Missing TCP " + tcp);
      frame[arm] = model.getFrameId(tcp, pinocchio::BODY);
      auto id = model.frames[frame[arm]].parentJoint;
      flange[arm] = model.getFrameId(side + "Link8", pinocchio::BODY);
      if (flange[arm] < model.frames.size() &&
          model.frames[flange[arm]].parentJoint != id)
        flange[arm] = model.nframes;
      elbow_brake[arm] =
          (brake_accel.empty() ? limits.accel : brake_accel)[7 * arm + 3];
      // Trace the actual ancestors. Pinocchio can reorder joints and includes
      // gripper branches, so q and v offsets must be resolved separately.
      for (int i = 6; i >= 0; --i) {
        const auto name = side + "joint" + std::to_string(i + 1);
        if (!id || model.names[id] != name || model.nqs[id] != 1 ||
            model.nvs[id] != 1)
          throw std::invalid_argument("Invalid TCP chain at " + name);
        const auto j = arm * 7 + i;
        const int idx = model.idx_qs[id];
        q_index[j] = idx;
        v_index[j] = model.idx_vs[id];
        auto& interval = limits.position[j];
        if (!std::isfinite(interval.first) || !std::isfinite(interval.second) ||
            !std::isfinite(limits.speed[j]))
          throw std::invalid_argument("Non-finite limit at " + name);
        interval.first =
            std::max(interval.first, model.lowerPositionLimit[idx]);
        interval.second =
            std::min(interval.second, model.upperPositionLimit[idx]);
        limits.speed[j] =
            std::min(limits.speed[j], model.velocityLimit[v_index[j]]);
        id = model.parents[id];
      }
      if (id != 0) throw std::invalid_argument("Expected fixed CoArm7 base");
      std::vector<std::size_t> axes(7);
      std::iota(axes.begin(), axes.end(), arm * 7);
      solver[arm] = std::make_unique<coarm7_dik::DifferentialIk>(limits, axes);
      if (!brake_accel.empty() && brake_accel != limits.accel) {
        auto decel = limits;
        decel.accel = brake_accel;
        brake_solver[arm] =
            std::make_unique<coarm7_dik::DifferentialIk>(decel, axes);
      }
    }
  }

  bool update(const Joints& q, Poses& tcp, bool with_jacobian) {
    if (q.size() != kAxes) return false;
    for (std::size_t j = 0; j < kAxes; ++j) {
      if (!std::isfinite(q[j])) return false;
      config[q_index[j]] = q[j];
    }
    if (with_jacobian) {
      pinocchio::computeJointJacobians(model, *data, config);
      pinocchio::updateFramePlacements(model, *data);
    } else {
      pinocchio::framesForwardKinematics(model, *data, config);
    }
    for (std::size_t arm = 0; arm < 2; ++arm) {
      tcp[arm].matrix() = data->oMf[frame[arm]].toHomogeneousMatrix();
      if (!ValidPose(tcp[arm])) return false;
    }
    return true;
  }

  // Along the straightening direction DIK protects the elbow with the
  // tracking acceleration. Also reserve a complete release at the possibly
  // lower braking acceleration, including the current semi-implicit step.
  bool elbow_can_stop(std::size_t arm, const Joints& q) const {
    const auto j = arm * 7 + 3;
    if (q[j] * velocity[j] >= 0.) return true;
    const double speed = std::abs(velocity[j]);
    const double dv = elbow_brake[arm] * limits.dt;
    const double steps = std::ceil(speed / dv);
    const double travel = limits.dt * steps * (speed - .5 * (steps - 1.) * dv);
    constexpr double margin = 2. * 3.14159265358979323846 / 180.;
    return travel <= std::max(0., std::abs(q[j]) - margin) + 1.e-9;
  }

  void extract(std::size_t arm) {
    full.setZero();
    pinocchio::getFrameJacobian(model, *data, frame[arm],
                                pinocchio::LOCAL_WORLD_ALIGNED, full);
    for (int i = 0; i < 7; ++i) jac.col(i) = full.col(v_index[arm * 7 + i]);
  }
};

Tracker::Tracker(const std::string& urdf, const coarm7_dik::Limits& limits)
    : Tracker(urdf, limits, {}) {}
Tracker::Tracker(const std::string& urdf, const coarm7_dik::Limits& limits,
                 const Joints& brake_accel)
    : Tracker(urdf, limits, brake_accel, Endpoint::Gripper) {}
Tracker::Tracker(const std::string& urdf, const coarm7_dik::Limits& limits,
                 const Joints& brake_accel, Endpoint endpoint)
    : impl_(std::make_unique<Impl>(urdf, limits, brake_accel, endpoint)) {}
Tracker::~Tracker() = default;

bool Tracker::fk(const Joints& q, Poses& tcp) {
  return impl_->update(q, tcp, false);
}

bool Tracker::jacobians(const Joints& q, Jacobians& result) {
  Poses tcp;
  if (!impl_->update(q, tcp, true)) return false;
  for (std::size_t arm = 0; arm < 2; ++arm) {
    impl_->extract(arm);
    result[arm] = impl_->jac;
  }
  return true;
}

bool Tracker::geometry(const Joints& q, Geometry& result, Jacobians* jacobians) {
  auto& w = *impl_;
  if (!w.update(q, result.tcp, jacobians != nullptr)) return false;
  for (std::size_t a = 0; a < 2; ++a) {
    if (w.flange[a] >= w.model.frames.size()) return false;
    const auto j7 = w.model.frames[w.flange[a]].parentJoint;
    const auto j6 = w.model.parents[j7];
    result.flange[a] = w.data->oMf[w.flange[a]].translation();
    result.wrist[a] = w.data->oMi[j6].translation();
    if (!result.wrist[a].allFinite() || !result.flange[a].allFinite())
      return false;
    if (jacobians) {
      w.extract(a);
      (*jacobians)[a] = w.jac;
    }
  }
  return true;
}

const coarm7_dik::Limits& Tracker::effective_limits() const {
  return impl_->limits;
}

bool Tracker::step(const Joints& q, const Joints& dq, const Joints& rest,
                   const Poses& goal, const std::array<bool, 2>& active,
                   Joints& q_next, Joints& dq_next) {
  return step(q, dq, rest, goal, active, q_next, dq_next, nullptr);
}

bool Tracker::step(const Joints& q, const Joints& dq, const Joints& rest,
                   const Poses& goal, const std::array<bool, 2>& active,
                   Joints& q_next, Joints& dq_next,
                   const LinearVelocities* feedforward) {
  return step_impl(q, dq, rest, &goal, active, q_next, dq_next, feedforward,
                   nullptr);
}

bool Tracker::step_velocity(const Joints& q, const Joints& dq,
                            const Joints& rest,
                            const std::array<coarm7_dik::Twist, 2>& rates,
                            const std::array<bool, 2>& active, Joints& q_next,
                            Joints& dq_next) {
  return step_velocity(q, dq, rest, rates, active, q_next, dq_next, nullptr);
}

bool Tracker::step_velocity(const Joints& q, const Joints& dq,
                            const Joints& rest,
                            const std::array<coarm7_dik::Twist, 2>& rates,
                            const std::array<bool, 2>& active, Joints& q_next,
                            Joints& dq_next, const ServoBounds* bounds) {
  return step_impl(q, dq, rest, nullptr, active, q_next, dq_next, nullptr,
                   &rates, bounds);
}

bool Tracker::step_wrist_velocity(
    const Joints& q, const Joints& dq, const Joints& rest,
    const std::array<coarm7_dik::Twist, 2>& rates,
    const std::array<bool, 2>& active, Joints& q_next, Joints& dq_next,
    const ServoBounds* bounds) {
  return step_impl(q, dq, rest, nullptr, active, q_next, dq_next, nullptr,
                   &rates, bounds, true);
}

bool Tracker::step_impl(const Joints& q, const Joints& dq, const Joints& rest,
                        const Poses* targets, const std::array<bool, 2>& active,
                        Joints& q_next, Joints& dq_next,
                        const LinearVelocities* feedforward,
                        const std::array<coarm7_dik::Twist, 2>* rates,
                        const ServoBounds* bounds, bool wrist) {
  auto& w = *impl_;
  const double dt = w.limits.dt;
  if (dq.size() != kAxes || rest.size() != kAxes || q_next.size() != kAxes ||
      dq_next.size() != kAxes || &q_next == &dq_next)
    return false;
  Poses predicted, verified;
  if (!w.update(q, predicted, true)) return false;
  std::array<coarm7_dik::DifferentialIkStatus, 2> status;
  for (std::size_t arm = 0; arm < 2; ++arm) {
    auto& pose = predicted[arm];
    coarm7_dik::Twist desired, achieved;
    Eigen::Vector3d rotation = Eigen::Vector3d::Zero();
    Eigen::Vector3d offset = Eigen::Vector3d::Zero();
    if (rates) {
      if (w.flange[arm] >= w.model.frames.size()) return false;
      offset = w.data->oMf[w.flange[arm]].translation() - pose.translation();
      if (!offset.allFinite()) return false;
      if (active[arm]) {
        desired = (*rates)[arm];
        if (!desired.vel.allFinite() || !desired.rot.allFinite()) return false;
        // A twist at the gripper origin has a different linear velocity at
        // Link8. Apply one scale to keep the requested screw direction.
        const Eigen::Vector3d wrist = desired.vel + desired.rot.cross(offset);
        const double ratio = std::max({1., desired.vel.norm() / w.limits.linear,
                                       wrist.norm() / w.limits.linear,
                                       desired.rot.norm() / w.limits.angular});
        if (!std::isfinite(ratio)) return false;
        desired.vel /= ratio;
        desired.rot /= ratio;
        rotation = dt * desired.rot;
      }
    } else if (active[arm]) {
      const auto& goal = *targets;
      if (!ValidPose(goal[arm])) return false;
      // Scaling all seven velocities to zero together needs at least T =
      // max(|dq_i| / a_i). Under uniform deceleration, stopping consumes
      // approximately twist * T/2 at the current Jacobian. Blend that horizon
      // with the nominal response time, preserving the requested twist
      // direction and the original gain at rest. DIK enforces the hard bounds.
      double brake_time = 0.;
      for (std::size_t j = 7 * arm; j < 7 * (arm + 1); ++j)
        brake_time = std::max(brake_time, std::abs(dq[j]) / w.limits.accel[j]);
      const double gain =
          1. / std::hypot(std::max(dt, 1. / kGain), .5 * brake_time);
      const Eigen::AngleAxisd delta(goal[arm].linear() *
                                    pose.linear().transpose());
      rotation = delta.angle() * delta.axis();
      const Eigen::Vector3d distance =
          goal[arm].translation() - pose.translation();
      if (distance.norm() >= 1.e-8) desired.vel = gain * distance;
      if (feedforward) {
        // Velocity of the mapped target, never a new pose or an extended lease.
        // Suppress the component that would reinforce a straight approach near
        // the goal. Lateral motion and reversal must still be able to slow or
        // redirect a lagging arm before the position error changes sign.
        const auto& v = (*feedforward)[arm];
        if (!v.allFinite() || v.norm() > w.limits.linear + 1.e-9) return false;
        const double error = distance.norm();
        if (v.squaredNorm() > 1.e-12 && error > 1.e-8) {
          const double alignment =
              std::clamp(v.dot(distance) / (v.norm() * error), 0., 1.);
          const double turn = 1. - alignment * alignment;
          const double lag = std::clamp((error - .035) / .025, 0., 1.);
          const double weight =
              std::max(turn, lag) * std::min(1., error / .010);
          // Use half the feedback response time, increasing the correction
          // for a long stopping time. Cap it in both time and distance.
          const double lead =
              std::min(.5, .5 / gain + 2. * std::max(0., brake_time - .15));
          const double horizon =
              std::min(weight * lead, 1.5 * error / v.norm());
          desired.vel += (gain * horizon) * v;
        }
      }
      if (rotation.norm() >= 1.e-8) desired.rot = gain * rotation;
    }
    w.extract(arm);
    double fraction = 0.;
    Eigen::Matrix<double, 3, 7> tcp_linear;
    if (wrist && rates && active[arm] && desired.rot.squaredNorm() > 0.) {
      // A hand twist is an incremental velocity, never an absolute goal.
      // At 1 rad/s and 0.125 m/s give translation and rotation equal weight.
      // This blends two instantaneous Jacobians without moving the anchor
      // or differentiating the changing blend factor.
      constexpr double radius = .125;
      const double angular = radius * radius * desired.rot.squaredNorm();
      fraction = angular / (angular + desired.vel.squaredNorm() + 1.e-20);
      const auto j7 = w.model.frames[w.flange[arm]].parentJoint;
      const auto j6 = w.model.parents[j7];
      const Eigen::Vector3d shift =
          fraction * (w.data->oMi[j6].translation() - pose.translation());
      if (!shift.allFinite()) return false;
      tcp_linear = w.jac.topRows<3>();
      // J1..J6 act at the J6 origin. J7 is downstream and cannot translate
      // that point. A rigid offset from the flange would get J7 wrong.
      for (int j = 0; j < 6; ++j)
        w.jac.col(j).head<3>() += w.jac.col(j).tail<3>().cross(shift);
      w.jac.col(6).head<3>() *= 1. - fraction;
    }
    // Only the released side uses the zero-target braking envelope. Both
    // solvers still validate joint and TCP speed, stopping travel and FK.
    auto& solver = !active[arm] && w.brake_solver[arm] ? w.brake_solver[arm]
                                                       : w.solver[arm];
    // Servo mode selects the constrained nearest-twist QP with elbow
    // protection and reserved stop distance. It adds no pose feedback.
    const auto solve = [&] {
      if (!solver->Solve(q, dq, rest, w.unmasked, w.jac, desired, rotation,
                         active[arm], w.velocity, achieved, status[arm],
                         bounds ? &(*bounds)[arm] : nullptr, fraction))
        return false;
      // Restore the actual TCP velocity for both checks and FK prediction.
      // This also runs on the bounded deceleration retry below.
      if (fraction > 0.) {
        const Eigen::Map<const Eigen::Matrix<double, 7, 1>> dq_arm(
            w.velocity.data() + 7 * arm);
        achieved.vel.noalias() = tcp_linear * dq_arm;
        if (!achieved.vel.allFinite()) return false;
      }
      return true;
    };
    if (!solve()) return false;
    if (rates) {
      const auto valid = [&] {
        return w.elbow_can_stop(arm, q) &&
               achieved.vel.norm() <= w.limits.linear + 1.e-9 &&
               (achieved.vel + achieved.rot.cross(offset)).norm() <=
                   w.limits.linear + 1.e-9;
      };
      if (!valid()) {
        // A constrained solution need not be collinear with the request.
        // Try a bounded deceleration before rejecting the entire batch.
        desired = {};
        rotation.setZero();
        if (!active[arm] || !solve() || !valid()) return false;
      }
    }
    pose.translation() += dt * achieved.vel;
    const double speed = achieved.rot.norm();
    if (speed > 0.)
      pose.linear() =
          Eigen::AngleAxisd(dt * speed, achieved.rot / speed) * pose.linear();
  }
  for (std::size_t j = 0; j < kAxes; ++j) {
    w.position[j] = q[j] + dt * w.velocity[j];
    if (w.position[j] < w.limits.position[j].first ||
        w.position[j] > w.limits.position[j].second)
      return false;
  }
  if (!w.update(w.position, verified, false)) return false;
  for (std::size_t arm = 0; arm < 2; ++arm) {
    const auto& actual = verified[arm];
    const auto& estimate = predicted[arm];
    if ((actual.translation() - estimate.translation()).norm() > kFkDistance ||
        Eigen::AngleAxisd(actual.linear() * estimate.linear().transpose())
                .angle() > kFkAngle ||
        (targets && status[arm].relaxed &&
         Eigen::AngleAxisd(actual.linear() *
                           (*targets)[arm].linear().transpose())
                 .angle() > kMaxRelaxedAngle))
      return false;
  }
  std::copy(w.position.begin(), w.position.end(), q_next.begin());
  std::copy(w.velocity.begin(), w.velocity.end(), dq_next.begin());
  return true;
}
}  // namespace coarm7_kinematics
