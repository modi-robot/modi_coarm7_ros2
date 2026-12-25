#pragma once

#include <Eigen/Geometry>
#include <coarm7_dik/differential_ik.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace coarm7_vr_controller {

// Each grip owns its own short velocity history. The adjustment vanishes
// at constant speed, on a direction flip, with zero input or on stale data.
// Its magnitude is bounded relative to the current sample, so the estimator
// cannot create a command on its own or invert the requested direction.
class CartesianTrend {
 public:
  void advance(coarm7_dik::Twist& rate, double age) {
    adjust(rate.vel, mean_.vel, .05, age);  // m/s
    adjust(rate.rot, mean_.rot, .25, age);  // rad/s
  }

 private:
  static void adjust(Eigen::Vector3d& v, Eigen::Vector3d& mean,
                     double noise, double age) {
    constexpr double period = .005;
    constexpr double memory = .020;
    const Eigen::Vector3d previous = mean;
    const Eigen::Vector3d change = v - previous;
    mean += period / (memory + period) * change;
    if (age > memory || previous.dot(v) <= 0.) return;
    const double speed = v.norm();
    const double confidence = std::min(1., previous.norm() / std::max(speed, noise)) *
                              v.squaredNorm() / (v.squaredNorm() + noise * noise);
    const double gain = .5 * std::min(confidence, speed / std::max(change.norm(), 1.e-8));
    v += gain * change;
  }

  coarm7_dik::Twist mean_;
};

// Resample grip-relative pose deltas between WebXR frames. These derivatives
// predict the local pose goal only while its original input lease is valid.
class PosePrediction {
 public:
  void reset() {
    stamp_ = 0;
    client_ms_ = 0.;
    rate_ = start_ = output_ = {};
    ramp_s_ = first_age_s_ = 0.;
    contiguous_ = false;
  }

  bool observe(const Eigen::Isometry3d& pose, int64_t stamp,
               double client_ms = 0., double first_age_s = 0.,
               bool* lease_gap = nullptr) {
    if (lease_gap) *lease_gap = false;
    if (stamp <= 0 || !pose.matrix().allFinite() ||
        !std::isfinite(client_ms) || client_ms < 0. ||
        !std::isfinite(first_age_s) || first_age_s < 0.) {
      reset();
      return false;
    }
    if (stamp_) {
      const double receipt_dt = (stamp - stamp_) * 1.e-9;
      // Only compare timestamps in the same clock domain. A network burst
      // must not turn two normal XR frames into one very fast movement.
      const bool source_clock = client_ms_ > 0. && client_ms > 0.;
      const double dt = source_clock ? (client_ms - client_ms_) * .001 : receipt_dt;
      const Eigen::Vector3d step = pose.translation() - last_.translation();
      const Eigen::AngleAxisd turn(pose.linear() * last_.linear().transpose());
      // A missed control tick may coalesce the last expired target with a
      // new, live frame. Never classify a jump or clock reversal as expiry.
      const bool jump = !(step.norm() <= .15 && turn.angle() <= .85);
      if (receipt_dt <= 0. || receipt_dt >= .050 || jump) {
        if (lease_gap && !jump && source_clock && dt > 0. && dt < .1 &&
            receipt_dt >= .050 && receipt_dt < .1)
          *lease_gap = true;
        reset();
        return false;
      }
      // Skip a clock discontinuity, a skipped XR interval or an implausibly
      // short period. Client time can never refresh the receiver watchdog.
      if (dt >= .005 && dt < .050) {
        // Only interpolate consecutive, timestamped XR samples. Snapshot
        // what was actually sent, so a burst replaces an unfinished ramp.
        // The new frame contributes on this tick, without a lookahead queue.
        const bool regular = source_clock && dt <= .025;
        ramp_s_ = regular && contiguous_ && receipt_dt < .035
                      ? std::min(dt, 2. * kPeriod)
                      : 0.;
        first_age_s_ = first_age_s;
        start_ = output_;
        contiguous_ = regular;
        rate_.vel = step / dt;
        rate_.rot = turn.axis() * (turn.angle() / dt);
      } else {
        rate_ = start_ = output_ = {};
        ramp_s_ = 0.;
        contiguous_ = false;
      }
    }
    last_ = pose;
    stamp_ = stamp;
    client_ms_ = client_ms;
    return true;
  }

  coarm7_dik::Twist value(double age) {
    // Taper according to the original receipt deadline, never the ramp.
    if (!stamp_ || !std::isfinite(age) || age < 0. || age >= .035) {
      output_ = {};
      return output_;
    }
    const double fade = std::clamp((.035 - age) / .015, 0., 1.);
    const double u = ramp_s_ > 0.
                         ? std::clamp((age - first_age_s_ + kPeriod) / ramp_s_,
                                      0., 1.)
                         : 1.;
    const auto sample = [u](const Eigen::Vector3d& next,
                            const Eigen::Vector3d& last) -> Eigen::Vector3d {
      if (u >= 1. || next.squaredNorm() < 1.e-14) return next;
      // On reversal, start in the requested direction immediately. Never
      // spend another tick advancing along a discarded direction.
      if (next.dot(last) <= 0.) return u * next;
      return next - (1. - u) * (next - last);
    };
    output_.vel = fade * sample(rate_.vel, start_.vel);
    output_.rot = fade * sample(rate_.rot, start_.rot);
    return output_;
  }

 private:
  static constexpr double kPeriod = .005;  // 200 Hz ServoLine
  int64_t stamp_ = 0;
  double client_ms_ = 0., ramp_s_ = 0., first_age_s_ = 0.;
  bool contiguous_ = false;
  Eigen::Isometry3d last_ = Eigen::Isometry3d::Identity();
  coarm7_dik::Twist rate_, start_, output_;
};

}  // namespace coarm7_vr_controller
