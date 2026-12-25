#pragma once
#include "motion.hpp"

namespace coarm7_vr_controller {

// Called from the serialized target subscription, never from update().
// Expand an ID-only renewal BEFORE handing off to the realtime buffer so
// coalesced messages cannot overwrite the start of the trajectory.
class JointRequest {
 public:
  void cancel() { selected_ = {}; }
  bool accept(Frame& f, Clock::time_point now, bool real,
              const Flags& allowed, const HomePath::Axis& degrees = kHomeDegrees) {
    const bool full = f.home[0] || f.home[1];
    if (f.home_id <= 0 || f.home_id > f.stamp || f.deadline <= now)
      return false;
    if (f.home_id > last_) {
      if (!full || f.home_id != f.stamp || (real && !approved_home(f, allowed, degrees)))
        return false;
      for (double v : f.home_position)
        if (!std::isfinite(v)) return false;
      last_ = f.home_id;
      selected_ = f.home;
      goal_ = f.home_position;
    } else {
      if (f.home_id != last_ || !(selected_[0] || selected_[1]) ||
          now >= deadline_ || f.source_stamp <= source_ ||
          f.source_stamp - source_ >= kMaxAge)
        return false;
      // Accept legacy clients only if every repeated goal is identical.
      if (full && (f.home != selected_ || f.home_position != goal_))
        return false;
      if (!full && f.home_position != HomePath::Axis{}) return false;
      f.home = selected_;
      f.home_position = goal_;
    }
    source_ = f.source_stamp;
    deadline_ = f.deadline;
    return true;
  }

 private:
  int64_t last_ = 0, source_ = 0;
  Flags selected_{};
  HomePath::Axis goal_{};
  Clock::time_point deadline_{};
};
}  // namespace coarm7_vr_controller
