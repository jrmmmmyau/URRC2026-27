#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace driver_control {

// Decide whether each steering joint has stayed close to its target and within
// a small position band for a full measurement window. Raw JointState velocity
// can be absent or noisy even when the steering position is already stationary.
class SteeringSettler {
public:
  static constexpr double entry_tolerance = 0.075;  // how close the settling check starts, rad
  static constexpr double release_tolerance = 0.15;  // the tolerance for ready state to be lost, rad
  static constexpr double movement_tolerance = 0.02;  // rad, peak-to-peak of how much it varies
  static constexpr double settle_seconds = 0.2;

  void reset() {windows_ = {};}

  void observe(std::size_t wheel, double target, double position, double time) {
    auto & window = windows_.at(wheel);
    if (!std::isfinite(target) || !std::isfinite(position) || !std::isfinite(time)) {
      window = {};
      return;
    }
    const double error = std::abs(angle_difference(target, position));
    if (error > (window.active ? release_tolerance : entry_tolerance)) {
      window = {};
      return;
    }
    if (!window.active || time < window.last_time) {
      window = {true, false, time, time, position, 0.0, 0.0};
      return;
    }
    // Duplicate/paused timestamps cannot advance a measurement window.
    const double movement = angle_difference(position, window.reference);
    window.minimum = std::min(window.minimum, movement);
    window.maximum = std::max(window.maximum, movement);
    window.last_time = time;
    if (window.maximum - window.minimum > movement_tolerance) {
      window = {true, false, time, time, position, 0.0, 0.0};
      return;
    }
    window.ready = time - window.since >= settle_seconds - 1e-9;
  }

  bool ready() const {
    return std::all_of(windows_.begin(), windows_.end(),
      [](const Window & window) {return window.ready;});
  }

private:
  struct Window {
    bool active = false;
    bool ready = false;
    double since = 0.0;
    double last_time = 0.0;
    double reference = 0.0;
    double minimum = 0.0;
    double maximum = 0.0;
  };

  static double angle_difference(double a, double b) {
    return std::atan2(std::sin(a - b), std::cos(a - b));
  }

  std::array<Window, 4> windows_{};
};

}  // namespace driver_control
