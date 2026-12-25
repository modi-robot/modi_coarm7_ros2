#pragma once

#include <coarm7_kinematics/tracker.hpp>

#include "real_motion.hpp"

namespace coarm7_vr_controller {

// Experimental direct-flange profile. Ordinary teleoperation, MoveJoint and
// MoveIt never opt into it implicitly. Use metres, radians and seconds.
class ServoEnvelope {
 public:
  using V = coarm7_kinematics::Joints;
  using Active = std::array<bool, 2>;
  static constexpr double max_lead =
      .085;  // Maximum per joint after response confirmation.
  static constexpr int window = 4;
  static constexpr double response = .145;
  static constexpr double retreat_rate = 1.8;
  static constexpr double reserve = .022;
  static constexpr int brake_ticks =
      22;  // At most 110 ms plus bounded deceleration.
  static constexpr int startup_ticks =
      16;  // 80 ms to see motion after engagement.

  // Predict the flange lead at a bounded joint stop. These scales describe
  // outstanding motion, not speed limits or guaranteed stopping distances.
  // Do not let a saturated twist slow down unrelated translation (or vice
  // versa). Rotation about a displaced wrist can itself advance the flange.
  static void project_stop(const Eigen::Vector3d& dx, const Eigen::Vector3d& dr,
                           const Eigen::Vector3d& lever,
                           coarm7_dik::Twist& offset) {
    constexpr double travel = .078;  // metres
    constexpr double turn = .46;     // radians
    const auto gain = [](const Eigen::Vector3d& pending,
                         const Eigen::Vector3d& step, double scale) {
      const double along = pending.dot(step) / std::max(1.e-8, step.norm());
      return std::clamp((1. - along / scale) / .18, 0., 1.);
    };
    const Eigen::Vector3d sweep = -offset.rot.cross(lever);
    offset.vel *= gain(dx, offset.vel, travel);
    offset.rot *= std::min(gain(dx, sweep, travel), gain(dr, offset.rot, turn));
  }

  // q already contains the last issued step. Sum only the remaining
  // semi-implicit position steps under the configured per-axis deceleration.
  static double remaining_travel(double rate, double accel) {
    const double dv = accel * kTick;
    const double n = std::max(0., std::ceil(std::abs(rate) / dv) - 1.);
    return std::copysign(kTick * n * (std::abs(rate) - .5 * (n + 1.) * dv), rate);
  }

  void reset() { *this = ServoEnvelope{}; }

  // Demand corroboration from encoder travel over 20 ms as well as the
  // reported joint speed. A single fast report cannot free a stationary axis.
  void observe(const V& position, const V& velocity) {
    for (int i = 0; i < 14; ++i) {
      double& old = history_[cursor_][i];
      const double observed =
          ready_ ? (position[i] - old) / (kTick * window) : 0.;
      old = position[i];
      const double v = velocity[i];
      speed_[i] =
          observed * v > 0.
              ? std::copysign(std::min(std::abs(v), std::abs(observed)), v)
              : 0.;
    }
    cursor_ = (cursor_ + 1) % window;
    if (!cursor_) ready_ = true;
  }

  double hard(int i) const { return draining_[i] ? max_lead : kFollowError; }
  const std::array<double, 14>& guard() const { return guard_; }

  void finish(const V& command, const V& velocity, const V& accel,
              const PendingFeedback& pending) {
    // Preserve previously committed stopping room even on loss of the
    // scene lease. Include the unacknowledged extrema and the remaining
    // acceleration-limited steps, excluding the step just issued.
    for (int i = 0; i < 14; ++i) {
      if (!trusted_[i] && !draining_[i]) continue;
      const double stopped = command[i] + remaining_travel(velocity[i], accel[i]);
      const double used = std::max(pending.error(i, stopped, 1.),
                                   -pending.error(i, stopped, -1.));
      if (used > kPlanLead - .001)
        draining_[i] = PendingFeedback::extended + 1;
      else if (draining_[i])
        --draining_[i];
    }
  }

  void cancel() {
    following_ = {};
    left_ = {};
    sign_ = {};
    recent_ = {};
    trusted_ = {};
  }
  bool engaged() const {
    return following_[0] || following_[1] || left_[0] || left_[1];
  }

  // Keep every outstanding reversal in the hard stopping budget. The QP
  // receives tighter, asymmetric intervals based on measured progress.
  const coarm7_kinematics::ServoBounds& bounds(
      const Active& active, const V& q, const V& dq, const V& position,
      const V& velocity, const V& accel, const PendingFeedback& pending,
      const Active& released, const V* drive_room = nullptr) {
    for (int a = 0; a < 2; ++a) {
      const bool engage = active[a] && !following_[a];
      const bool release = following_[a] && !active[a] && released[a];
      if (active[a])
        left_[a] = 0;
      else if (release)
        left_[a] = brake_ticks;
      following_[a] = active[a];
      for (int j = 0; j < 7; ++j) {
        const int i = 7 * a + j;
        const double gap = q[i] - position[i];
        if (engage) {
          trusted_[i] = false;
          start_[i] = position[i];
          wait_[i] =
              (std::abs(gap) < .001 && std::abs(velocity[i]) < .015) ? 0 : -1;
        }
        // New proof each grip. A transport delay can look like a slow servo.
        // Require encoder response close to the onset of a new command.
        if (active[a] && !trusted_[i] && wait_[i] >= 0 &&
            (wait_[i] || std::abs(q[i] - start_[i]) > .00015)) {
          const double dir = std::copysign(1., q[i] - start_[i]);
          if (dir * (position[i] - start_[i]) > .00008 &&
              dir * speed_[i] > .004)
            trusted_[i] = true;
          else if (++wait_[i] >= startup_ticks)
            wait_[i] = -1;
        }
        // A joint may first respond after the 80 ms startup window.
        // A separate proof is usable ONLY for shortening an existing lead
        // on an explicit release. It never grants more tracking authority.
        if (active[a] && drive_room) {
          if (engage) recent_[i] = 0;
          const int dir = gap > 0. ? 1 : -1;
          if (dir * speed_[i] > .05 && dir * gap > .003 && dir * dq[i] >= 0.)
            recent_[i] = dir * std::min(window, 1 + std::max(0, dir * recent_[i]));
          else
            recent_[i] = 0;
        }
        if (!active[a] && !left_[a]) trusted_[i] = false;
        guard_[i] = trusted_[i] ? max_lead : hard(i);
        auto rate = [&](double sign) {
          if (drive_room) {
            // Always reserve stopping room against the most adverse
            // outstanding command as well as the measured joint.
            const double lead = sign * pending.error(i, q[i], sign);
            const double room = (*drive_room)[i] - lead;
            const double base = kPlanLead - lead;
            const double response_speed = sign * speed_[i] - .004;
            if (!active[a])  // Keep the original brake and expiry behavior.
              return stop_speed(response_speed > 0. ? room : base, accel[i]);

            // Gradually spend extra lead only after both encoder displacement
            // and reported velocity confirm motion in this direction.
            constexpr double response_span = .10;  // rad/s above the noise floor
            const double progress =
                std::clamp(response_speed / response_span, 0., 1.);
            const double confirmed = base + progress * (room - base);
            // On reversal allow the command to return through its existing
            // lead. Without corroboration it can go at most kPlanLead past
            // the encoder. Pending extrema still bind at the drive boundary.
            const double unwind = std::min(room, kPlanLead - sign * gap);
            return stop_speed(std::max(confirmed, unwind), accel[i]);
          }
          const double extra =
              !trusted_[i] ? 0.
              : !active[a] ? max_lead - kFollowError
                           : std::clamp(response * (sign * speed_[i] - .005),
                                        0., max_lead - kFollowError);
          const double room =
              kPlanLead + extra - sign * pending.error(i, q[i], sign);
          return stop_speed(room, accel[i]);
        };
        limits_[a].interval[j] = {-rate(-1.), rate(1.)};
        if (release) {
          const double dir = std::copysign(1., gap);
          // With a fast position loop a backward command could become
          // measurable reverse travel. Require substantial residual lead.
          const double minimum = std::max(.002, .070 * std::abs(velocity[i]));
          const bool confirmed =
              trusted_[i] || (drive_room && dir * recent_[i] >= window);
          sign_[i] =
              confirmed && dir * speed_[i] > .012 && std::abs(gap) > minimum
                  ? dir
                  : 0.;
        }
        limits_[a].brake[j] = 0.;
        if (!left_[a] || sign_[i] == 0.) continue;
        // On an explicit release, shorten the still unexecuted CSP lead.
        // Use a bounded command ramp toward a point ahead of the encoder.
        // Never retarget the opposite side or re-open a finished ramp.
        const double dir = sign_[i], v = dir * velocity[i];
        const double amax = accel[i];
        const double close = std::max(0., -dir * dq[i]);
        const double time_left = reserve + kTick + close / amax;
        const double room = dir * gap - .0008 - std::max(0., v) * time_left;
        if (!(room > 0.) || v <= 0.) {
          sign_[i] = 0.;
          continue;
        }
        // Only wind back unexecuted lead. Soften the last few samples
        // instead of spending the entire remaining gap in one correction.
        const double approach = std::min({retreat_rate, stop_speed(room, amax),
                                          room / (window * kTick)});
        limits_[a].brake[j] = -dir * approach;
      }
      if (left_[a]) --left_[a];
    }
    return limits_;
  }

 private:
  std::array<std::array<double, 14>, window> history_{};
  std::array<double, 14> speed_{}, sign_{};
  std::array<bool, 14> trusted_{};
  std::array<int, 14> draining_{}, wait_{}, recent_{};
  std::array<double, 14> start_{}, guard_{};
  std::array<int, 2> left_{};
  Active following_{};
  int cursor_ = 0;
  bool ready_ = false;
  coarm7_kinematics::ServoBounds limits_{};
};
}  // namespace coarm7_vr_controller
