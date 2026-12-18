#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

#include "driver/steering_settler.hpp"

namespace {
void require(bool condition, const char * message) {
  if (!condition) {
    std::cerr << message << '\n';
    std::exit(EXIT_FAILURE);
  }
}

using Settler = driver_control::SteeringSettler;
using Angles = std::array<double, 4>;

void sample(Settler & settler, const Angles & targets, const Angles & positions, double time) {
  for (std::size_t i = 0; i < targets.size(); ++i) {
    settler.observe(i, targets[i], positions[i], time);
  }
}
}  // namespace

int main() {
  const Angles straight{};
  const double spin = std::atan2(0.32, 0.24);
  const Angles turning{-spin, spin, spin, -spin};
  Settler settler;
  require(!settler.ready(), "No motion before feedback");

  // A position-only feedback stream can settle; steering velocities are not required.
  sample(settler, straight, straight, 0.0);
  sample(settler, straight, straight, 0.199);
  require(!settler.ready(), "Do not release before the full 0.2-second window");
  sample(settler, straight, straight, 0.2);
  require(settler.ready(), "Stationary steering releases at the end of the window");

  // Straight -> turn: old angles must not be mistaken for settled new steering.
  settler.reset();
  sample(settler, turning, straight, 1.0);
  sample(settler, turning, straight, 2.0);
  require(!settler.ready(), "Straight angles cannot release a turn request");
  sample(settler, turning, turning, 2.02);
  sample(settler, turning, turning, 2.22);
  require(settler.ready(), "Turn request releases when the new angles settle");

  // Turn -> straight with small position noise: do not demand four perfectly
  // quiet velocity samples at the same instant.
  settler.reset();
  sample(settler, straight, turning, 3.0);
  require(!settler.ready(), "Turning angles cannot release a straight request");
  for (int step = 0; step <= 12; ++step) {
    Angles noisy;
    for (std::size_t wheel = 0; wheel < noisy.size(); ++wheel) {
      noisy[wheel] = 0.005 * std::sin(step * 1.7 + wheel);
    }
    sample(settler, straight, noisy, 3.02 + step * 0.02);
  }
  require(settler.ready(), "Small positional jitter must not cause a permanent wait");

  // A steering joint still moving within the angle tolerance must not release.
  settler.reset();
  for (int step = 0; step <= 20; ++step) {
    const double moving = step % 2 == 0 ? -0.06 : 0.06;
    sample(settler, straight, {moving, 0.0, 0.0, 0.0}, 4.0 + step * 0.02);
    require(!settler.ready(), "Large steering oscillation must keep the wheels stopped");
  }
  sample(settler, straight, straight, 4.42);
  sample(settler, straight, straight, 4.62);
  require(settler.ready(), "A moving joint can recover once it settles");

  // Entry/release hysteresis avoids resetting on tiny errors around 0.075 rad.
  settler.reset();
  sample(settler, straight, {0.074, 0.074, 0.074, 0.074}, 5.0);
  sample(settler, straight, {0.080, 0.080, 0.080, 0.080}, 5.1);
  sample(settler, straight, {0.074, 0.074, 0.074, 0.074}, 5.2);
  require(settler.ready(), "Small threshold crossings use hysteresis");
  sample(settler, straight, {0.16, 0.0, 0.0, 0.0}, 5.22);
  require(!settler.ready(), "A joint outside the release tolerance blocks driving");
  sample(settler, straight, {0.08, 0.0, 0.0, 0.0}, 5.5);
  require(!settler.ready(), "A disturbed joint must re-enter the tighter tolerance");
  sample(settler, straight, straight, 5.52);
  sample(settler, straight, straight, 5.72);
  require(settler.ready(), "Disturbed steering recovers after a full new window");

  // Partial joint arrays cannot make an unseen fourth wheel look ready.
  settler.reset();
  for (std::size_t wheel = 0; wheel < 3; ++wheel) {
    settler.observe(wheel, 0.0, 0.0, 6.0);
    settler.observe(wheel, 0.0, 0.0, 6.2);
  }
  require(!settler.ready(), "Require feedback from every steering joint");
  settler.observe(3, 0.0, 0.0, 6.22);
  settler.observe(3, 0.0, 0.0, 6.42);
  require(settler.ready(), "Split feedback messages can complete the transition");

  // Stale-feedback/target-change resets cannot reuse an earlier ready window.
  settler.reset();
  sample(settler, straight, straight, 7.0);
  require(!settler.ready(), "Reset invalidates all prior readiness");
  sample(settler, straight, straight, 7.2);
  require(settler.ready(), "Fresh feedback can settle again after reset");

  // Pause, clock rewind, NaN feedback, and angle wrap.
  settler.reset();
  for (int step = 0; step < 30; ++step) {
    sample(settler, straight, straight, 8.0);
  }
  require(!settler.ready(), "Duplicate simulation time cannot satisfy the window");
  sample(settler, straight, straight, 8.2);
  require(settler.ready(), "Unpaused timestamps finish the window");
  sample(settler, straight, straight, 0.0);
  require(!settler.ready(), "Clock rewind resets readiness");
  sample(settler, straight, straight, 0.2);
  require(settler.ready(), "Clock rewind can recover");
  settler.observe(0, 0.0, std::numeric_limits<double>::quiet_NaN(), 0.22);
  require(!settler.ready(), "Nonfinite position must invalidate readiness");

  settler.reset();
  const double pi = std::acos(-1.0);
  const Angles near_pi{pi - 0.001, pi - 0.001, pi - 0.001, pi - 0.001};
  sample(settler, near_pi, near_pi, 1.0);
  sample(settler, near_pi, {-pi + 0.001, -pi + 0.001, -pi + 0.001, -pi + 0.001}, 1.2);
  require(settler.ready(), "Equivalent angles around pi must not look like large motion");

  std::cout << "Passed steering transition settling, jitter, oscillation, partial feedback, "
    "hysteresis, reset, time and angle-wrap regressions.\n";
}
