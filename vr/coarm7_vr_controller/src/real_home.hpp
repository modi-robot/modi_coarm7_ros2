#pragma once
#include "real_motion.hpp"
#include "home_path.hpp"

namespace coarm7_vr_controller {

// The SDK accepts only these flange-mode joint presets. An unselected arm
// never gets a command from the client. Fake's configurable poses are separate.
template<class Frame>
bool approved_home(const Frame& f, const HomePath::Arms& allowed,
                   const HomePath::Axis& degrees = kHomeDegrees) {
  for (int i=0;i<14;++i) {
    if (!f.home[i/7]) continue;
    const double goal=degrees[i]*std::acos(-1.)/180.;
    if (!allowed[i/7] || !std::isfinite(f.home_position[i]) ||
        std::abs(f.home_position[i]-goal)>1.e-7) return false;
  }
  return f.home[0] || f.home[1];
}

// One monotone joint-space segment. Time is governed by the slowest selected
// drive and the measured following budget. No queued path resumes on reconnect.
class RealHome {
 public:
  using Axis = HomePath::Axis;
  using Arms = HomePath::Arms;
  using V = std::vector<double>;
  enum class Result { idle, waiting, moving, failed };
  void configure(const V& lo,const V& hi,const V& speed,const V& accel,
                 const Axis& degrees = kHomeDegrees) {
    degrees_=degrees;
    for (int i=0;i<14;++i) {
      lo_[i]=lo.at(i); hi_[i]=hi.at(i);
      // Automatic positioning uses its own ramp, independent of hand speed.
      speed_[i]=std::min(1.2,speed.at(i));
      accel_[i]=std::min(2.4,accel.at(i));
    }
  }
  void reset(int64_t epoch) { last_=epoch; state_=Result::idle; }
  bool running() const { return state_==Result::moving; }
  template<class Frame>
  Result step(const Frame& f,bool fresh,const Arms& allowed,const V& measured,
              const V& velocity,V& q,V& dq,Arms& tracking) {
    if (!fresh || !f.home_id) {
      last_=std::max(last_,f.home_id);
      return cancel();
    }
    if (f.home_id>last_) {
      const bool busy=state_!=Result::idle || tracking[0] || tracking[1];
      last_=f.home_id;
      state_=Result::idle;
      if (busy || !approved_home(f,allowed,degrees_)) return Result::idle;
      vmax_=1.e6; amax_=1.e6;
      double farthest=0.;
      for (int i=0;i<14;++i) {
        start_[i]=q[i];
        delta_[i]=f.home[i/7]?f.home_position[i]-q[i]:0.;
        if (!f.home[i/7]) continue;
        const double d=std::abs(delta_[i]);
        if (f.home_position[i]<lo_[i] || f.home_position[i]>hi_[i] ||
            !(speed_[i]>0. && accel_[i]>0.)) return Result::idle;
        if (d>1.e-12) {
          vmax_=std::min(vmax_,speed_[i]/d);
          amax_=std::min(amax_,accel_[i]/d);
          farthest=std::max(farthest,d);
        }
      }
      if (farthest<1.e-7) return Result::idle;
      selected_=f.home; goal_=f.home_position;
      u_=rate_=0.; ticks_=quiet_ticks_=0;
      state_=Result::waiting;
    }
    if (state_==Result::idle || last_!=f.home_id || f.home!=selected_ ||
        f.home_position!=goal_ || !approved_home(f,allowed,degrees_))
      return cancel();

    if (state_==Result::waiting) {
      // The VM and the controller can see different samples around zero.
      // Consume the ID up front. Only this live lease can finish settling,
      // for at most 100 ms, even when renewals are delayed or coalesced.
      if (ticks_>=20 || f.stamp<f.home_id || f.stamp-f.home_id>=100000000 ||
          tracking[0] || tracking[1]) return cancel();
      bool quiet=true;
      for (int i=0;i<14;++i) {
        if (!std::isfinite(measured[i]) || !std::isfinite(q[i]) || q[i]!=start_[i] ||
            !(std::abs(dq[i])<=1.e-9) || !(std::abs(velocity[i])<.01))
          return cancel();
        quiet &= std::abs(velocity[i])<.002;
      }
      ++ticks_;
      if (!quiet) {
        last_unsettled_=f.stamp;
        quiet_ticks_=0;
        return Result::waiting;
      }
      // A quiet first sample starts as before. After a noisy sample require
      // three quiet control cycles AND a newer, validated lease renewal.
      if (ticks_>1 && (++quiet_ticks_<3 || f.stamp<=last_unsettled_))
        return Result::waiting;
      state_=Result::moving;
      ticks_=0;
    }
    if (++ticks_>9000) { state_=Result::idle; return Result::failed; }
    double room=1.-u_, hard_room=room;
    for (int i=0;i<14;++i) {
      const double d=std::abs(delta_[i]);
      if (d<=1.e-12) continue;
      const double lead=(q[i]-measured[i])*(delta_[i]>0.?1.:-1.);
      room=std::min(room,std::max(0.,kPlanLead-lead)/d);
      hard_room=std::min(hard_room,std::max(0.,kFollowError-lead)/d);
    }
    const double want=std::min(vmax_,stop_speed(room,amax_));
    const double step=amax_*kTick;
    if (stop_speed(hard_room,amax_)+1.e-9 < rate_-step) {
      // Backwards movement can invalidate the reserved stop. Latch a fault
      // and let the normal, bounded joint stop handle the interruption.
      state_=Result::idle;
      return Result::failed;
    }
    rate_=std::clamp(want,std::max(0.,rate_-step),rate_+step);
    u_=std::min(1.,u_+kTick*rate_);
    for (int i=0;i<14;++i) {
      if (!selected_[i/7]) continue;
      const double target=u_>=1.?goal_[i]:start_[i]+u_*delta_[i];
      dq[i]=(target-q[i])/kTick;
      q[i]=target;
    }
    tracking=selected_;
    if (u_>=1.-1.e-12 && rate_<1.e-9) {
      state_=Result::idle;
      tracking={};
    }
    return Result::moving;
  }
 private:
  Axis lo_{},hi_{},speed_{},accel_{},goal_{},start_{},delta_{};
  Axis degrees_ = kHomeDegrees;
  Arms selected_{};
  Result cancel() { state_=Result::idle; return Result::idle; }
  int64_t last_=0, last_unsettled_=0;
  int ticks_=0, quiet_ticks_=0;
  Result state_=Result::idle;
  double u_=0., rate_=0., vmax_=0., amax_=0.;
};
}  // namespace coarm7_vr_controller
