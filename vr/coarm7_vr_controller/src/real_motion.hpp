#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace coarm7_vr_controller {

constexpr double kTick = .005;
constexpr double kFollowError = .04;
// Plan slightly inside the hard bound: small changes in a stationary encoder
// must not require an infeasible increase in braking on the next tick.
constexpr double kPlanLead = kFollowError - .0002;
constexpr double kOsAccel = 51.8362787842;
constexpr std::array<double,14> kHomeDegrees{
    0., -46., 0., -60., 90., 0., 0., 0., 46., 0., 60., -90., 0., 0.};

// Limiting the command lead must not conceal a blocked joint. Count only
// contiguous stationary samples at the boundary, independently per axis.
struct StallWatch {
  std::array<unsigned,14> ticks{};
  bool update(int i, double error, double velocity) {
    if (error < kFollowError-.001 || std::abs(velocity)>=.002) ticks[i]=0;
    else if (ticks[i]<30) ++ticks[i];
    return ticks[i]>=30;
  }
};

// A discrete step and all remaining bounded stop steps must fit in room.
// For n=ceil(v/(a*dt)), d=dt*n*(v-(n-1)*a*dt/2). Invert that monotone
// piecewise-linear function, including the first commanded position.
inline double stop_speed(double room, double accel) {
  if (!(room > 0.) || !(accel > 0.)) return 0.;
  const double dv = accel * kTick;
  const double n = std::max(1., std::ceil((std::sqrt(1. + 8.*room/(dv*kTick))-1.)*.5));
  return room/(n*kTick) + .5*(n-1.)*dv;
}

// At a reversal the motor can still be travelling toward a previously sent
// peak. Keep the outstanding command extrema in the stopping budget. These
// samples are never sent again. Acknowledgement discards them per axis, so
// hardware with fast feedback is not subject to a fixed worst-case lag.
class PendingFeedback {
 public:
  static constexpr int capacity=24;  // 120 ms at 200 Hz
  // Dynamic mode also reserves an in-flight PDO and one sampling boundary.
  static constexpr int extended=capacity+2;
  void reset() { tick_=0; begin_={}; }
  void observe(const std::vector<double>& q, const std::vector<double>& measured, bool extra=false) {
    auto& newest=history_[tick_%extended];
    for (int i=0;i<14;++i) {
      newest[i]=q[i];
      const double now=measured[i];
      const double old=tick_ ? previous_[i] : now;
      previous_[i]=now;
      auto& first=begin_[i];
      first=std::max(first,tick_-(extra ? extended : capacity)+1);
      // Consume in order. A reversal must not acknowledge a later sample
      // just because it was passed on the outward leg.
      while (first<=tick_) {
        const double target=history_[first%extended][i];
        if (target<std::min(old,now)-1.e-7 || target>std::max(old,now)+1.e-7) break;
        ++first;
        if (std::abs(target-now)<1.e-7) {
          while (first<=tick_ && std::abs(history_[first%extended][i]-now)<1.e-7) ++first;
          break;
        }
      }
      low_[i]=high_[i]=now;
      for (auto n=first;n<=tick_;++n) {
        const double value=history_[n%extended][i];
        low_[i]=std::min(low_[i],value);
        high_[i]=std::max(high_[i],value);
      }
    }
    ++tick_;
  }
  double error(int i,double q,double direction) const {
    return q-(direction>0.?low_[i]:high_[i]);
  }
 private:
  std::array<std::array<double,14>,extended> history_{};
  std::array<double,14> previous_{},low_{},high_{};
  std::array<int64_t,14> begin_{};
  int64_t tick_=0;
};

// Feedback is only a constraint, never a setpoint. No catch-up queue.
// Leave the DIK result untouched whenever feasible. Scale each arm separately
// so a wrist near its following-error bound cannot rotate the other arm.
// Where preserving the exact ratio requires excessive braking, use the
// closest rate on the segment from full braking to the DIK candidate.
inline double bound_lead(const std::vector<double>& q, const std::vector<double>& dq,
                         const std::vector<double>& measured, const std::vector<double>& accel,
                         std::vector<double>& next, std::vector<double>& speed,
                         const PendingFeedback* pending=nullptr,
                         const std::array<double,14>* guards=nullptr) {
  std::array<double,14> out{};
  double minimum = 1.;
  for (int arm=0; arm<2; ++arm) {
    const int first=7*arm, end=first+7;
    double scale=1.;
    for (int i=first; i<end; ++i) {
      const double hard=guards ? (*guards)[i] : kFollowError;
      const double e=q[i]-measured[i], v=speed[i], a=accel[i];
      if (!std::isfinite(hard) || hard<kFollowError || !std::isfinite(e) || std::abs(e)>hard || !std::isfinite(v) ||
          !std::isfinite(dq[i]) || !std::isfinite(a) || !(a>0.) ||
          std::abs(v-dq[i]) > a*kTick+1.e-8) return -1.;
      if (v==0.) continue;
      const double lead = pending ? pending->error(i,q[i],v) : e;
      const double room = hard - (kFollowError-kPlanLead) - (v>0.?lead:-lead);
      scale=std::min(scale, stop_speed(room,a)/std::abs(v));
    }
    minimum=std::min(minimum,scale);
    for (int i=first; i<end; ++i) {
      const double dv=accel[i]*kTick;
      out[i]=std::clamp(scale*speed[i],dq[i]-dv,dq[i]+dv);
      // A measurement moving backwards can make the stopping budget
      // infeasible. Ask the caller for a latched bounded stop in this case.
      const double error=pending ? pending->error(i,q[i],out[i]) : q[i]-measured[i];
      const double hard=guards ? (*guards)[i] : kFollowError;
      const double room=hard-(out[i]>0.?error:-error);
      if (std::abs(out[i])>stop_speed(room,accel[i])+1.e-8) return -1.;
    }
  }
  if (minimum<1.) {
    for (int i=0;i<14;++i) {
      speed[i]=out[i];
      next[i]=q[i]+kTick*out[i];
    }
  }
  return minimum;
}
}  // namespace coarm7_vr_controller
