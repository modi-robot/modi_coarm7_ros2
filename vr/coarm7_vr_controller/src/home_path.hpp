#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace coarm7_vr_controller {
// Fixed-size, synchronized offline return. Only the 200 Hz update thread mutates it.
// The driver renews the 50 ms lease on each actual frame, never on a timer.
class HomePath {
 public:
  using Axis = std::array<double, 14>;
  using Arms = std::array<bool, 2>;
  void configure(const std::vector<double>& lo, const std::vector<double>& hi,
                 const std::vector<double>& speed, const std::vector<double>& accel) {
    for (size_t i = 0; i < 14; ++i) {
      lo_[i] = lo.at(i);
      hi_[i] = hi.at(i);
      speed_[i] = std::min(1.2, speed.at(i));
      accel_[i] = std::min(2.4, accel.at(i));
    }
  }
  void reset(int64_t epoch) { last_ = epoch; running_ = false; }

  // A cancelled/expired ID cannot restart, even when its publisher recovers.
  template<class Frame>
  bool step(const Frame& f, bool fresh, const std::vector<double>& velocity,
            std::vector<double>& q, std::vector<double>& dq, Arms& tracking) {
    if (!fresh || !f.home_id) {
      last_ = std::max(last_, f.home_id);
      running_ = false;
      return false;
    }
    if (f.home_id > last_) {
      last_ = f.home_id;
      const bool occupied = running_ || tracking[0] || tracking[1];
      running_ = false;
      if (occupied || (!f.home[0] && !f.home[1])) return false;
      double seconds = .40;
      for (size_t i = 0; i < 14; ++i) {
        if (std::abs(dq[i]) > 1.e-9 || std::abs(velocity[i]) >= .002) return false;
        initial_[i] = q[i];
        if (!f.home[i / 7]) continue;
        const double goal = f.home_position[i];
        if (!std::isfinite(goal) || goal < lo_[i] || goal > hi_[i] ||
            !(speed_[i] > 0.) || !(accel_[i] > 0.)) return false;
        const double d = std::abs(goal - q[i]);
        // Peak normalized speed and acceleration of quintic smoothstep.
        seconds = std::max({seconds, 1.875*d / speed_[i], std::sqrt(5.78*d / accel_[i])});
      }
      if (seconds > 11.) return false;
      goal_ = f.home_position;
      selected_ = f.home;
      steps_ = static_cast<int>(std::ceil(seconds / .005));
      step_ = 0;
      running_ = true;
    }
    if (!running_ || last_ != f.home_id || selected_ != f.home ||
        goal_ != f.home_position) {
      running_ = false;
      return false;
    }
    const double u = static_cast<double>(std::min(++step_, steps_)) / steps_;
    const double h = u*u*u*(10. + u*(-15. + 6.*u));
    for (size_t i = 0; i < 14; ++i) {
      if (!selected_[i / 7]) continue;
      const double next = u == 1. ? goal_[i] : initial_[i]+(goal_[i]-initial_[i])*h;
      dq[i] = (next-q[i]) / .005;
      q[i] = next;
    }
    running_ = step_ <= steps_;
    tracking = running_ ? selected_ : Arms{};
    return true;
  }

 private:
  Axis lo_{}, hi_{}, speed_{}, accel_{}, initial_{}, goal_{};
  Arms selected_{};
  int64_t last_ = 0;
  bool running_ = false;
  int step_ = 0, steps_ = 0;
};
}  // namespace coarm7_vr_controller
