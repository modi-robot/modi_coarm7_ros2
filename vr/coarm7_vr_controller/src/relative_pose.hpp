#pragma once

#include <Eigen/Cholesky>
#include <algorithm>
#include <array>
#include <cmath>
#include <coarm7_kinematics/tracker.hpp>

#include "pose_prediction.hpp"
#include "real_motion.hpp"
#include "servo_envelope.hpp"

namespace coarm7_vr_controller {

// Controller-local state. The mapped hand poses already use robot world axes.
// The two grip origins survive packet jitter but never a release or fault.
class RelativePose {
  using Tracker = coarm7_kinematics::Tracker;
  using Pose = Eigen::Isometry3d;
  using Poses = coarm7_kinematics::Poses;
  using Joints = coarm7_kinematics::Joints;
  using Flags = std::array<bool, 2>;
  using Vector7 = Eigen::Matrix<double, 7, 1>;
  using Matrix7 = Eigen::Matrix<double, 7, 7>;
  using Vector6 = Eigen::Matrix<double, 6, 1>;
  using Jacobians = coarm7_kinematics::Jacobians;
  using Bounds = coarm7_kinematics::ServoBounds;

  struct Grip {
    Pose hand = Pose::Identity(), origin = Pose::Identity(),
         last = Pose::Identity();
    Pose goal = Pose::Identity();
    std::array<double, 2> shoulder{};
    PosePrediction resample;
    CartesianTrend trend;
    double fraction = 0.;
    double client = 0.;
    bool engaged = false;
    // A compressed axis returns to the original grip, even after a long
    // unreachable excursion. Other axes retain the full hand displacement.
    struct Range {
      double peak = 0., reach = 0., slope = 1.;
      double map(double input, bool edge, double reached) {
        const double d = std::abs(input);
        const double sign = std::copysign(1., input);
        const double progress = sign * reached;
        if (input * peak <= 0.)
          *this = {};
        if (!peak) {
          if (!edge || d < .004 || progress < -.001 || progress + .003 >= d)
            return input;
          peak = input;
          reach = std::max(0., progress + .0005);
        }
        if (d >= std::abs(peak)) {
          if (!edge && d > std::abs(peak)) {
            reach += d - std::abs(peak);
            slope = 1.;
          } else {
            slope = 0.;
          }
          peak = input;
          return sign * reach;
        }
        // At the turn use unit gain before smoothly reducing it. The
        // remaining travel ends exactly at the grip, even on partial
        // reversals. This map is monotone and its derivative is in [0,1].
        const double back = std::abs(peak) - d;
        const double width = std::min(.035, reach);
        if (width <= 1.e-8) {
          slope = 0.;
          return 0.;
        }
        const double base =
            (reach - .5 * width) / (std::abs(peak) - .5 * width);
        const double u = std::min(1., back / width);
        slope = 1. - (1. - base) * u;
        return sign *
               (reach - base * back - (1. - base) * width * u * (1. - .5 * u));
      }
    };
    std::array<Range, 3> range{};
    int misses = 0;
  };

public:
  void reset() { grips_ = {}; }
  int misses(int a) const { return grips_[a].misses; }
#ifdef COARM7_TEST_URDF
  void fail_once(int a) { inject_[a] = true; }
#endif

  // Only a fresh reanchor can start tracking. Validate the hand before
  // computing servo bounds so a dropped side cannot keep a live drive lease.
  bool observe(int a, bool anchor, bool enabled, bool fresh, const Pose &hand,
               int64_t stamp, double client, double age, bool* lease_gap = nullptr) {
    if (lease_gap) *lease_gap = false;
    auto &grip = grips_[a];
    if (anchor || !enabled)
      grip = {};
    if (!enabled || !(anchor || grip.engaged))
      return false;
    if (!fresh)
      return grip.engaged;
    if (!hand.matrix().allFinite() || !hand.linear().isUnitary(1e-7) ||
        hand.linear().determinant() < 0. ||
        (client > 0. && grip.client > 0. && client <= grip.client) ||
        !grip.resample.observe(hand, stamp, client, age, lease_gap)) {
      grip = {};
      return false;
    }
    grip.client = client;
    return true;
  }

  bool step(Tracker &tracker, bool wrist, const Poses &hands, bool fresh,
            double age, const Poses &feedback, const Joints &q,
            const Joints &dq, const Flags &tracking, const Bounds *bounds,
            Joints &next, Joints &speed) {
    const auto &limits = tracker.effective_limits();
    Tracker::Geometry start;
    Jacobians jac;
    if (!tracker.geometry(q, start, &jac))
      return false;
    Poses targets = start.tcp, current = start.tcp, stopped;
    if (bounds) {
      for (int i = 0; i < 14; ++i)
        goal_[i] =
            q[i] + ServoEnvelope::remaining_travel(dq[i], limits.accel[i]);
      if (!tracker.fk(goal_, stopped))
        return false;
    }
    for (int a = 0; a < 2; ++a) {
      if (!tracking[a])
        continue;
      auto &g = grips_[a];
      const Eigen::Vector3d lever = start.wrist[a] - start.tcp[a].translation();
      if (fresh) {
        if (!g.engaged) {
          g.hand = hands[a];
          g.origin = start.tcp[a];
          g.shoulder = {q[a * 7], q[a * 7 + 2]};
          g.engaged = true;
        } else if (wrist) {
          const double turn = .125 * rotation(hands[a], g.last).norm();
          const double move =
              (hands[a].translation() - g.last.translation()).norm();
          if (turn + move > 1.e-6) {
            const double f = turn * turn / (turn * turn + move * move);
            // Shift the grip reference by exactly the change of control
            // point: a changing wrist blend must not introduce a jump.
            g.origin.translation() += (f - g.fraction) * lever;
            g.fraction = f;
          }
        }
        g.last = hands[a];
        g.goal.linear() =
            hands[a].linear() * g.hand.linear().transpose() * g.origin.linear();
      }
      if (wrist)
        blend(current[a], jac[a], lever, g.fraction);
      auto rate = g.resample.value(age);
      if (wrist)
        g.trend.advance(rate, age);
      const Eigen::Vector3d displacement =
          g.last.translation() - g.hand.translation();
      if (fresh) {
        const bool edge = near_limit(a, limits, q);
        const Eigen::Vector3d reached =
            current[a].translation() - g.origin.translation();
        // Only compress a substantial outward component. Small orthogonal
        // corrections and wrist offsets at the edge must stay responsive.
        const double major = displacement.cwiseAbs().maxCoeff();
        for (int i = 0; i < 3; ++i) {
          const bool pushing = edge && std::abs(displacement[i]) >= .5 * major;
          g.goal.translation()[i] =
              g.origin.translation()[i] +
              g.range[i].map(displacement[i], pushing, reached[i]);
        }
      }
      for (int i = 0; i < 3; ++i)
        rate.vel[i] *= g.range[i].slope;
      // A local target around the grip-relative pose. Keep only the latest
      // sample and taper its prediction together with the input lease.
      const double fade = std::clamp((.035 - age) / .015, 0., 1.);
      coarm7_dik::Twist offset(
          preview(g.goal.translation() - current[a].translation(), rate.vel,
                  .0006, fade, wrist),
          preview(rotation(g.goal, current[a]), rate.rot, .0036, fade, wrist));
      if (bounds) {
        ServoEnvelope::project_stop(stopped[a].translation() -
                                        feedback[a].translation(),
                                    rotation(stopped[a], feedback[a]),
                                    g.fraction * lever, offset);
      }
      targets[a] = current[a];
      targets[a].translation() += offset.vel;
      const double angle = offset.rot.norm();
      if (angle > 1.e-12)
        targets[a].linear() =
            Eigen::AngleAxisd(angle, offset.rot / angle) * current[a].linear();
    }
    Flags active = tracking;
    // One bad numerical result cannot extend the lease or replay an old
    // command. Brake only that side. Retry from the last committed q on
    // new input, never by counting repeats of the same buffered sample.
    for (int a = 0; a < 2; ++a)
      if (grips_[a].misses && !fresh)
        active[a] = false;
    const Flags attempted = active;
    if (!solve(tracker, wrist, q, current, jac, active, targets))
      return false;
    auto project_arm = [&](int a) {
      return project(a, q, dq, limits, jac[a], active[a], wrist,
                     bounds ? &(*bounds)[a] : nullptr, next, speed);
    };
    for (int a = 0; a < 2; ++a)
      if (!project_arm(a))
        return false;
    // Invalid feedback, infeasible bounds, FK failure or an unsafe brake
    // remain hard errors. Recheck the complete pair before committing.
    Tracker::Geometry end;
    auto safe = [&](int a) {
      return (end.tcp[a].translation() - start.tcp[a].translation()).norm() <=
                 limits.linear * kTick + 1e-9 &&
             (end.flange[a] - start.flange[a]).norm() <=
                 limits.linear * kTick + 1e-9 &&
             rotation(end.tcp[a], start.tcp[a]).norm() <=
                 limits.angular * kTick + 1e-9;
    };
    if (!tracker.geometry(next, end))
      return false;
    bool recheck = false;
    for (int a = 0; a < 2; ++a) {
      if (!safe(a)) {
        if (!active[a])
          return false;
        active[a] = false;
        if (!project_arm(a))
          return false;
        recheck = true;
      }
      if (attempted[a]) {
        if (active[a])
          grips_[a].misses = 0;
        else if (++grips_[a].misses >= 3)
          return false;
      }
    }
    return !recheck || (tracker.geometry(next, end) && safe(0) && safe(1));
  }

private:
  static constexpr double kHorizon = .030;
  static constexpr double kDamping = .035;
  static constexpr double kMargin = .05235987755982989; // 3 degrees
  static constexpr double kElbow = .03490658503988659;  // 2 degrees
#ifdef COARM7_TEST_URDF
  Flags inject_{};
#endif

  static bool near_limit(int arm, const coarm7_dik::Limits &limits,
                         const Joints &q) {
    if (std::abs(q[arm * 7 + 3]) < .14)
      return true;
    for (int i = 7 * arm; i < 7 * arm + 7; ++i) {
      const auto &p = limits.position[i];
      if (std::min(q[i] - p.first, p.second - q[i]) < kMargin + .015)
        return true;
    }
    return false;
  }

  // Solve over free axes. Fix the worst violated joint to its usable
  // interval and redistribute its task residual, at most seven times.
  static bool bounded_step(Matrix7 h, Vector7 rhs, const Vector7 &lo,
                           const Vector7 &hi, Vector7 &delta) {
    for (int pass = 0; pass <= 7; ++pass) {
      Eigen::LDLT<Matrix7> factor(h);
      if (factor.info() != Eigen::Success || !factor.isPositive())
        return false;
      delta = factor.solve(rhs);
      if (!delta.allFinite())
        return false;
      int index = -1;
      double worst = 1.e-12, pinned = 0.;
      for (int j = 0; j < 7; ++j) {
        const double value = std::clamp(delta[j], lo[j], hi[j]);
        const double excess = std::abs(delta[j] - value);
        if (excess > worst) {
          worst = excess;
          pinned = value;
          index = j;
        }
      }
      if (index < 0)
        return true;
      rhs -= h.col(index) * pinned;
      h.row(index).setZero();
      h.col(index).setZero();
      h(index, index) = 1.;
      rhs[index] = pinned;
    }
    return false;
  }
  static Eigen::Vector3d rotation(const Pose &to, const Pose &from) {
    Eigen::AngleAxisd r(to.linear() * from.linear().transpose());
    return r.angle() * r.axis();
  }
  // Keep the anchor. Soften large residuals and suppress the old direction
  // on reversal without accumulating missed motion in a command queue.
  static Eigen::Vector3d preview(Eigen::Vector3d residual,
                                 const Eigen::Vector3d &rate, double resolution,
                                 double fade, bool wrist) {
    const Eigen::Vector3d delta = kHorizon * rate;
    // While the hand is moving, avoid building a large correction in the
    // previous direction. Keep the same final alignment at rest.
    const double radius2 = resolution * resolution +
                           (wrist ? .025 : .12) * delta.squaredNorm();
    residual /= std::sqrt(1. + residual.squaredNorm() / radius2);
    const double back = residual.dot(delta);
    if (back < 0.)
      residual -=
          delta * (back / (delta.squaredNorm() + resolution * resolution));
    return delta + fade * residual;
  }

  // The wrist follows the J6 origin, independent of J7.
  static void blend(Pose &tcp, Jacobians::value_type &jac,
                    const Eigen::Vector3d &lever, double fraction) {
    const Eigen::Vector3d shift = fraction * lever;
    tcp.translation() += shift;
    for (int j = 0; j < 6; ++j)
      jac.col(j).head<3>() += jac.col(j).tail<3>().cross(shift);
    jac.col(6).head<3>() *= 1. - fraction;
  }
  // Warm-start absolute joint angles at the last command. The iteration
  // budget is fixed even for unreachable poses and singularities.
  bool solve(Tracker &tracker, bool wrist, const Joints &q, Poses pose,
             Jacobians jac, Flags &active, const Poses &targets) {
    const auto &limits = tracker.effective_limits();
    // Near shoulder alignment, J1 and J3 can counter-rotate a long way
    // for almost no tool displacement. Bias those redundant solutions toward
    // this grip's posture, with no return-to-posture command at rest.
    std::array<double, 2> posture{};
    for (int a = 0; a < 2; ++a) {
      if (!active[a] || !wrist)
        continue;
      const double travel =
          (targets[a].translation() - pose[a].translation()).norm();
      const double turn = rotation(targets[a], pose[a]).norm();
      posture[a] = .0003 * std::min(1., travel / .004 + turn / .02);
    }
    goal_ = q;
    for (int it = 0; it < 4; ++it) {
      bool done = true;
      for (int a = 0; a < 2; ++a) {
        if (!active[a])
          continue;
        const auto &goal = targets[a];
        Vector6 error;
        error.head<3>() = goal.translation() - pose[a].translation();
        error.tail<3>() = kRadius * rotation(goal, pose[a]);
        if (error.squaredNorm() < 1.e-14)
          continue;
        jac[a].bottomRows<3>() *= kRadius;
        Matrix7 h = jac[a].transpose() * jac[a];
        Vector7 grad = jac[a].transpose() * error;
        for (int j = 0; j < 7; ++j) {
          const int i = 7 * a + j;
          const double weight =
              wrist && j < 4 ? 1. + 4. * grips_[a].fraction : 1.;
          if (j == 0 || j == 2) {
            h(j, j) += posture[a];
            grad[j] -= posture[a] * (goal_[i] - grips_[a].shoulder[j / 2]);
          }
          h(j, j) += .00045 * weight;
          grad[j] -= .00010 * weight * (goal_[i] - q[i]);
        }
        Vector7 delta, lo, hi;
        for (int j = 0; j < 7; ++j) {
          const int i = 7 * a + j;
          const auto &p = limits.position[i];
          double low = p.first + kMargin, high = p.second - kMargin;
          if (j == 3 && q[i] > 0.)
            low = std::max(low, kElbow);
          if (j == 3 && q[i] < 0.)
            high = std::min(high, -kElbow);
          lo[j] = std::min(low, q[i]) - goal_[i];
          hi[j] = std::max(high, q[i]) - goal_[i];
        }
        bool solved = bounded_step(h, grad, lo, hi, delta);
#ifdef COARM7_TEST_URDF
        if (inject_[a]) {
          inject_[a] = false;
          solved = false;
        }
#endif
        if (!solved) {
          active[a] = false;
          std::copy_n(q.begin() + 7 * a, 7, goal_.begin() + 7 * a);
          continue;
        }
        // Trust region for the local Jacobian, independent of motor speeds.
        const double scale = .15 / std::max(.15, delta.cwiseAbs().maxCoeff());
        for (int j = 0; j < 7; ++j) {
          const int i = 7 * a + j;
          const auto &p = limits.position[i];
          const double angle =
              std::clamp(goal_[i] + scale * delta[j], p.first, p.second);
          if (std::abs(angle - goal_[i]) > 1e-5)
            done = false;
          goal_[i] = angle;
        }
      }
      if (done || it == 3)
        break;
      Tracker::Geometry actual;
      if (!tracker.geometry(goal_, actual, &jac))
        return false;
      pose = actual.tcp;
      if (wrist)
        for (int a = 0; a < 2; ++a)
          blend(pose[a], jac[a], actual.wrist[a] - actual.tcp[a].translation(),
                grips_[a].fraction);
    }
    return true;
  }

  // Single projection of the joint target into the feasible position
  // interval for this tick. Coupling through the task metric lets other
  // joints share the motion if an axis cannot reach its target yet.
  bool project(int arm, const Joints &q, const Joints &dq,
               const coarm7_dik::Limits &limits, Jacobians::value_type jac,
               bool active, bool wrist, const coarm7_dik::ServoBounds *bounds,
               Joints &next,
               Joints &speed) const {
    Vector7 lo, hi, ref, u;
    for (int j = 0; j < 7; ++j) {
      const int i = 7 * arm + j;
      const double accel = limits.accel[i], dv = accel * kTick;
      const auto &p = limits.position[i];
      if (!std::isfinite(q[i]) || !std::isfinite(dq[i]) || q[i] < p.first ||
          q[i] > p.second)
        return false;
      double lower = std::max(-limits.speed[i],
                              -stop_speed(q[i] - p.first - kMargin, accel));
      double upper = std::min(limits.speed[i],
                              stop_speed(p.second - kMargin - q[i], accel));
      if (j == 3 && q[i] > 0.)
        lower = std::max(lower, -stop_speed(q[i] - kElbow, accel));
      if (j == 3 && q[i] < 0.)
        upper = std::min(upper, stop_speed(-q[i] - kElbow, accel));
      if (bounds) {
        const auto [l, h] = bounds->interval[j];
        if (!std::isfinite(l) || !std::isfinite(h) || l > 0. || h < 0.)
          return false;
        lower = std::max(lower, std::min(l, dq[i] + dv));
        upper = std::min(upper, std::max(h, dq[i] - dv));
      }
      lower = std::max(lower, dq[i] - dv);
      upper = std::min(upper, dq[i] + dv);
      if (lower > upper + 1e-8)
        return false;
      lo[j] = kTick * std::min(lower, upper);
      hi[j] = kTick * upper;
      ref[j] = active ? (goal_[i] - q[i]) * (kTick / kHorizon)
                      : (bounds ? kTick * bounds->brake[j] : 0.);
      if (!std::isfinite(ref[j]))
        return false;
      u[j] = std::clamp(ref[j], lo[j], hi[j]);
    }
    if (active) {
      jac.bottomRows<3>() *= kRadius;
      Matrix7 h = jac.transpose() * jac;
      h.diagonal().array() += .0007;
      Vector7 rhs = h * ref;
      for (int j = 0; j < 7; ++j) {
        const double last = kTick * dq[7 * arm + j];
        // Do not pull a decelerating or reversing joint back towards
        // the previous step. The acceleration box above stays unchanged.
        const bool slowing = last * (ref[j] - last) < 0.;
        const double damping = wrist && slowing ? .2 * kDamping : kDamping;
        rhs[j] += damping * last;
        h(j, j) += damping;
      }
      for (int iter = 0; iter < 5; ++iter)
        for (int j = 0; j < 7; ++j) {
          const double shift = (h.row(j).dot(u) - rhs[j]) / h(j, j);
          u[j] = std::clamp(u[j] - shift, lo[j], hi[j]);
        }
    }
    for (int j = 0; j < 7; ++j) {
      const int i = 7 * arm + j;
      next[i] = q[i] + u[j];
      speed[i] = u[j] / kTick;
      if (!std::isfinite(next[i]) || next[i] < limits.position[i].first ||
          next[i] > limits.position[i].second)
        return false;
    }
    return true;
  }

  static constexpr double kRadius = .235;
  std::array<Grip, 2> grips_{};
  Joints goal_ = Joints(14);
};
} // namespace coarm7_vr_controller
