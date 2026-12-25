#pragma once
#include <chrono>
#include <coarm7_kinematics/tracker.hpp>
#include <stdexcept>
#include <utility>

#include "real_home.hpp"
#include "relative_pose.hpp"
#include "servo_envelope.hpp"

namespace coarm7_vr_controller {
using coarm7_kinematics::Joints;
using coarm7_kinematics::Poses;
using coarm7_kinematics::Tracker;
using Pose = Eigen::Isometry3d;
using Flags = std::array<bool, 2>;
using Clock = std::chrono::steady_clock;
constexpr int64_t kMaxAge = 50000000;

struct Frame {
  int64_t stamp = 0, source_stamp = 0;
  double client_ms = 0.;
  Clock::time_point deadline{};
  Poses tcp{Pose::Identity(), Pose::Identity()};
  Flags active{}, home{};
  uint64_t stop_generation = 0;
  int64_t home_id = 0;
  HomePath::Axis home_position{};
  std::array<uint64_t, 2> anchor{};
};

struct Feedback {
  Joints position = Joints(14), velocity = Joints(14);
  Poses tcp{Pose::Identity(), Pose::Identity()};
};

// One controller owns the position interfaces. No ROS, network, SDK, clock
// synchronization or MoveIt calls inside the 5 ms command calculation.
class Motion {
public:
  enum class Mode { hold, servo, braking, joint };
  struct Report {
    const char *reason = nullptr;
    int axis = -1;
    double command = 0., measured = 0., peak_error = 0.;
    uint64_t limited = 0;
    std::array<uint64_t, 2> ik_rejections{};
  };
  Motion(const std::string &model, const coarm7_dik::Limits &limits,
         const Joints &brake, const Joints &low, const Joints &high, bool real,
         bool os_profile, Flags allowed, bool dynamic_follow = false,
         const Joints &drive_limits = {}, bool wrist_control = false,
         bool tools = false, bool bare_fake = false,
         const HomePath::Axis &home_degrees = kHomeDegrees)
      : real_(real), dynamic_(real && dynamic_follow),
        drive_(!drive_limits.empty()), drive_limits_(drive_limits),
        drive_room_(drive_limits), home_enabled_(real || os_profile),
        wrist_control_(wrist_control),
        allowed_(real ? allowed : Flags{true, true}), accel_(limits.accel),
        tracker_(model, limits, brake,
                 ((real && !tools) || bare_fake) ? Tracker::Endpoint::Flange
                                                 : Tracker::Endpoint::Gripper) {
    if (wrist_control_ && !(drive_ || (!real_ && os_profile)))
      throw std::invalid_argument("Wrist control requires VR trial or OS Fake");
    if (drive_) {
      if (!real_ || dynamic_ || drive_limits.size() != 14)
        throw std::invalid_argument("Expected only the SDK drive profile");
      for (int i = 0; i < 14; ++i) {
        const double h = drive_limits[i];
        if (!(h >= kFollowError && h <= .3))
          throw std::invalid_argument("Invalid drive following threshold");
        // Budget two outstanding 5 ms samples for the TX/SYNC boundary.
        // Never increase a custom drive threshold.
        drive_room_[i] = std::max(kPlanLead, h - 2. * kTick * limits.speed[i] -
                                                 (kFollowError - kPlanLead));
      }
    }
    if (real_)
      real_home_.configure(low, high, limits.speed, accel_, home_degrees);
    else if (os_profile)
      home_.configure(low, high, limits.speed, accel_);
  }

#ifdef COARM7_TEST_URDF
  void fail_once(int arm) { relative_.fail_once(arm); }
#endif
  bool sample(Feedback &s) { return tracker_.fk(s.position, s.tcp); }
  const Joints &command() const { return q_; }
  const Flags &hand_phase() const { return hand_phase_; }
  const Flags &tracking() const { return tracking_; }
  Mode mode() const { return mode_; }
  int64_t expired_target() const { return expired_target_; }
  bool settled() const { return settled_ticks_ == 3 && measured_span_ok_; }
  bool fault() const { return report_.reason != nullptr; }
  const Report &report() const { return report_; }

  void reset(int64_t epoch, const Feedback &feedback,
             const Frame &before_activation) {
    q_ = rest_ = feedback.position;
    std::fill(dq_.begin(), dq_.end(), 0.);
    report_ = {};
    expired_target_ = 0;
    settled_ticks_ = 0;
    measured_span_ok_ = false;
    mode_ = Mode::hold;
    tracking_ = {};
    clear_input();
    hold_feedback_ = false;
    previous_ = activation_ = epoch;
    home_.reset(epoch);
    real_home_.reset(epoch);
    stall_ = {};
    pending_.reset();
    envelope_.reset();
    released_ = {};
    hand_phase_ = {};
    used_anchor_ = before_activation.anchor;
    last_stop_ = before_activation.stop_generation;
  }

  void update(const Frame &f, const Feedback &feedback, Clock::time_point tick,
              bool valid) {
    // The hand profile owns only an engaged arm and its bounded release.
    // Return and stationary hold keep their original tolerances.
    if (drive_) {
      for (int a = 0; a < 2; ++a) {
        if (!hand_phase_[a] || tracking_[a])
          continue;
        bool settled = true;
        for (int i = a * 7; i < a * 7 + 7; ++i)
          settled &= std::abs(dq_[i]) < 1.e-10 &&
                     std::abs(feedback.velocity[i]) < .002 &&
                     std::abs(q_[i] - feedback.position[i]) < .003;
        if (settled)
          hand_phase_[a] = false;
      }
    }
    for (int i = 0; i < 14; ++i) {
      const double e = std::abs(feedback.position[i] - q_[i]);
      report_.peak_error = std::max(report_.peak_error, e);
      const double guard = hand_phase_[i / 7] ? drive_limits_[i]
                           : dynamic_         ? envelope_.hard(i)
                                              : kFollowError;
      if (e > (real_ ? guard : .10))
        latch("following_error", i, feedback.position[i]);
      if (real_ && stall_.update(i, e, feedback.velocity[i]))
        latch("stalled_at_following_bound", i, feedback.position[i]);
    }
    if (real_)
      pending_.observe(q_, feedback.position, dynamic_ || drive_);
    if (dynamic_ || drive_)
      envelope_.observe(feedback.position, feedback.velocity);
    const bool stop_seen =
        last_stop_ != f.stop_generation && mode_ != Mode::hold;
    // Preserve only a lease expiry from an established servo. Repeated
    // unanchored frames after expiry do not grant motion or renew this event.
    if (!valid || fault() || stop_seen || f.stamp <= activation_ || f.home_id ||
        (!f.active[0] && !f.active[1]) || used_anchor_ != f.anchor)
      expired_target_ = 0;
    else if (mode_ == Mode::servo && tick >= f.deadline &&
             ((f.active[0] && tracking_[0]) || (f.active[1] && tracking_[1])))
      expired_target_ = f.stamp;
    const bool live = valid && !fault() && !stop_seen &&
                      f.stamp > activation_ && tick < f.deadline;
    for (int a = 0; a < 2; ++a) {
      released_[a] = valid && !fault() && !f.home_id && f.stamp > activation_ &&
                     tick < f.deadline && !f.active[a];
    }
    if ((dynamic_ || drive_) && (!valid || fault() || tick >= f.deadline))
      envelope_.cancel();
    // A one-slot realtime buffer may coalesce a release and a new grip.
    // The release must still be executed before another motion can start.
    if (!live || mode_ == Mode::braking ||
        (mode_ == Mode::joint && !f.home_id)) {
      StopMotion(f, feedback);
    } else if (f.home_id) {
      if (hand_phase_[0] || hand_phase_[1])
        StopMotion(f, feedback); // reject home during residual hand motion
      else
        MoveJoint(f, feedback);
    } else if (f.active[0] || f.active[1]) {
      ServoLine(f, feedback, tick);
    } else {
      StopMotion(f, feedback);
    }
    if (fault() || mode_ == Mode::servo) expired_target_ = 0;
    // Same-grip recovery only. A stationary reference alone is insufficient:
    // require three measured samples close to that reference on all axes.
    bool quiet = valid && !fault() && mode_ == Mode::hold && !moving() &&
                 !f.home_id && !f.active[0] && !f.active[1] &&
                 f.stamp > activation_;
    for (int i = 0; quiet && i < 14; ++i)
      quiet = std::abs(q_[i] - feedback.position[i]) <= .005 &&
              std::abs(feedback.velocity[i]) <= .10;
    // Back-to-back catch-up ticks after VM scheduling delays are not
    // evidence of ten milliseconds of settled physical feedback.
    if (!quiet || !settled_ticks_ || last_stop_ != f.stop_generation) {
      settled_ticks_ = 0;
      quiet_since_ = tick;
    }
    if (quiet) settled_ticks_ = std::min(3, settled_ticks_ + 1);
    measured_span_ok_ = tick - quiet_since_ >= std::chrono::milliseconds(10);
    last_stop_ = f.stop_generation;
    used_anchor_ = f.anchor;
    previous_ = std::max(previous_, f.stamp);
    if (hold_feedback_)
      q_ = feedback.position;
    if (dynamic_)
      envelope_.finish(q_, dq_, accel_, pending_);
  }

private:
  // Use the generic joint brake with both arms inactive. No hand rate or
  // position target enters this path, even during the fallback.
  bool brake_step(const Feedback &feedback, bool use_envelope = true) {
    const auto *bounds =
        use_envelope && (dynamic_ || drive_) && !fault()
            ? &envelope_.bounds(tracking_, q_, dq_, feedback.position,
                                feedback.velocity, accel_, pending_, released_,
                                drive_ ? &drive_room_ : nullptr)
            : nullptr;
    return tracker_.step_velocity(q_, dq_, rest_, {}, {}, candidate_, speed_,
                                  bounds);
  }

  void ServoLine(const Frame &f, const Feedback &feedback,
                 Clock::time_point tick) {
    const bool fresh = f.stamp > previous_;
    const auto ttl = std::chrono::duration<double>(f.deadline - tick).count();
    const double age = std::max(0., kMaxAge * 1.e-9 - ttl);
    const auto prior_tracking = tracking_;
    Flags gaps{};
    for (int a = 0; a < 2; ++a)
      tracking_[a] = relative_.observe(
          a, used_anchor_[a] != f.anchor[a], allowed_[a] && f.active[a], fresh,
          f.tcp[a], f.source_stamp, f.client_ms, age, &gaps[a]);
    if (!tracking_[0] && !tracking_[1]) {
      // The new target can arrive between the old deadline and this tick.
      // Report the old stamp only for an unchanged, wholly expired grip.
      if (mode_ == Mode::servo && fresh && used_anchor_ == f.anchor &&
          gaps == prior_tracking && gaps == f.active && (gaps[0] || gaps[1]))
        expired_target_ = previous_;
      return StopMotion(f, feedback);
    }
    const auto *bounds =
        (dynamic_ || drive_)
            ? &envelope_.bounds(tracking_, q_, dq_, feedback.position,
                                feedback.velocity, accel_, pending_, released_,
                                drive_ ? &drive_room_ : nullptr)
            : nullptr;
    const std::array<int, 2> prior{relative_.misses(0), relative_.misses(1)};
    const bool ok = relative_.step(tracker_, wrist_control_, f.tcp, fresh, age,
                                   feedback.tcp, q_, dq_, tracking_, bounds,
                                   candidate_, speed_);
    for (int a = 0; a < 2; ++a)
      if (relative_.misses(a) > prior[a])
        ++report_.ik_rejections[a];
    if (!ok) {
      latch("position_ik");
      return StopMotion(f, feedback);
    }
    return finish_servo(f, feedback);
  }

  void finish_servo(const Frame &f, const Feedback &feedback) {
    if (drive_) {
      for (int a = 0; a < 2; ++a)
        hand_phase_[a] |= tracking_[a] && allowed_[a];
    }
    if (real_ && !within_lead(feedback))
      return StopMotion(f, feedback);
    commit();
    mode_ = Mode::servo;
  }

  // Brake from the last issued command. A released arm in a continuing
  // two-arm stream uses the same solver's inactive mask in ServoLine.
  void StopMotion(const Frame &f, const Feedback &feedback) {
    if (mode_ == Mode::joint || f.home_id) {
      if (real_)
        real_home_.step(f, false, allowed_, feedback.position,
                        feedback.velocity, q_, dq_, tracking_);
      else
        home_.step(f, false, feedback.velocity, q_, dq_, tracking_);
    }
    clear_input();
    tracking_ = {};
    if (moving() || ((dynamic_ || drive_) && envelope_.engaged())) {
      const bool ok = brake_step(feedback);
      if (!ok) {
        latch("braking");
        hold_feedback_ = !real_ && home_enabled_;
        candidate_ = real_ ? q_ : feedback.position;
        std::fill(speed_.begin(), speed_.end(), 0.);
      } else if (real_ && !fault()) {
        // A rejected damping ramp must never be committed. Fall back
        // to the standard bounded brake, without shortening the lead.
        if (!within_lead(feedback) && (dynamic_ || drive_)) {
          envelope_.cancel();
          if (!brake_step(feedback, false)) {
            candidate_ = q_;
            std::fill(speed_.begin(), speed_.end(), 0.);
          }
        }
      }
      commit();
    }
    mode_ = moving() ? Mode::braking : Mode::hold;
    if ((dynamic_ || drive_) && mode_ == Mode::hold)
      envelope_.cancel();
  }

  // Accept a goal once. Later frames are permission to advance that same
  // trajectory, not new goals. Both backends reject an interrupted ID.
  void MoveJoint(const Frame &f, const Feedback &feedback) {
    clear_input();
    envelope_.cancel();
    bool advancing = false;
    if (real_) {
      const auto result =
          real_home_.step(f, true, allowed_, feedback.position,
                          feedback.velocity, q_, dq_, tracking_);
      if (result == RealHome::Result::waiting) {
        mode_ = Mode::joint;
        return;
      }
      if (result == RealHome::Result::failed)
        latch("home_budget");
      advancing = result == RealHome::Result::moving;
    } else if (home_enabled_) {
      advancing = home_.step(f, true, feedback.velocity, q_, dq_, tracking_);
    }
    if (!advancing)
      return StopMotion(f, feedback);
    mode_ = tracking_[0] || tracking_[1] ? Mode::joint : Mode::hold;
  }

  bool moving() const {
    return std::any_of(dq_.begin(), dq_.end(),
                       [](double v) { return std::abs(v) > 1.e-10; });
  }
  bool within_lead(const Feedback &feedback) {
    if (hand_phase_[0] || hand_phase_[1]) {
      // The QP has already bounded each joint. Check feasibility here
      // without scaling, integrating again or re-sending a previous target.
      for (int i = 0; i < 14; ++i) {
        const double v = speed_[i];
        const double dir = std::copysign(1., v);
        const double h = hand_phase_[i / 7] ? drive_limits_[i] : kFollowError;
        const double room = h - dir * pending_.error(i, q_[i], dir);
        if (!std::isfinite(v) || !std::isfinite(candidate_[i]) ||
            !std::isfinite(room) ||
            std::abs(v - dq_[i]) > accel_[i] * kTick + 1.e-8 ||
            std::abs(v) > stop_speed(room, accel_[i]) + 1.e-8) {
          latch("no_stopping_margin", i, feedback.position[i]);
          return false;
        }
      }
      return true;
    }
    const double scale =
        bound_lead(q_, dq_, feedback.position, accel_, candidate_, speed_,
                   &pending_, dynamic_ ? &envelope_.guard() : nullptr);
    if (scale < 0.) {
      latch("no_stopping_margin");
      return false;
    }
    if (scale < 1.)
      ++report_.limited;
    return true;
  }
  void commit() {
    for (int j = 0; j < 14; ++j) {
      if (!allowed_[j / 7]) {
        candidate_[j] = q_[j];
        speed_[j] = 0.;
      }
    }
    q_.swap(candidate_);
    dq_.swap(speed_);
  }
  void clear_input() { relative_.reset(); }
  void latch(const char *reason, int axis = -1, double measured = 0.) {
    if (fault())
      return;
    report_.reason = reason;
    report_.axis = axis;
    report_.measured = measured;
    if (axis >= 0)
      report_.command = q_[axis];
  }

  const bool real_, dynamic_, drive_;
  const Joints drive_limits_;
  Joints drive_room_;
  Flags hand_phase_{};
  const bool home_enabled_, wrist_control_;
  RelativePose relative_;
  ServoEnvelope envelope_;
  Flags released_{};
  const Flags allowed_;
  const Joints accel_;
  Tracker tracker_;
  HomePath home_;
  RealHome real_home_;
  StallWatch stall_;
  PendingFeedback pending_;
  Report report_;
  Mode mode_ = Mode::hold;
  Joints q_ = Joints(14), dq_ = Joints(14), rest_ = Joints(14);
  Joints candidate_ = Joints(14), speed_ = Joints(14);
  Flags tracking_{};
  bool hold_feedback_ = false;
  int64_t previous_ = 0, activation_ = 0;
  int64_t expired_target_ = 0;
  int settled_ticks_ = 0;
  Clock::time_point quiet_since_{};
  bool measured_span_ok_ = false;
  uint64_t last_stop_ = 0;
  std::array<uint64_t, 2> used_anchor_{};
};
} // namespace coarm7_vr_controller
