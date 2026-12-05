// Copyright 2026 URRC
// SPDX-License-Identifier: Apache-2.0
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "script/deposition_kinematics.hpp"

void require(bool condition, const char * description)
{
  if (!condition) {
    std::cerr << description << '\n';
    std::exit(EXIT_FAILURE);
  }
}

int main()
{
  double previous_angle = -1.0;
  double previous_base = 0.0;
  const double initial_pitch = std::atan2(-0.01, -0.22);
  for (int i = 0; i <= 1000; ++i) {
    const double extension = 0.18 * i / 1000.0;
    const auto pose = deposition::pose_for_extension(extension);
    require(pose.door >= previous_angle, "Door must open monotonically");
    require(pose.door >= 0.0 && pose.door <= 0.552, "Door joint limit");
    require(pose.base >= -0.6 && pose.base <= 0.3, "Base joint limit");
    require(pose.tip >= -1.57 && pose.tip <= 1.57, "Tip joint limit");
    require(std::abs(pose.base - previous_base) < 0.001, "Base pivot crosses pi continuously");
    const double length = deposition::closed_length() + pose.extension;
    const double pitch = initial_pitch + pose.base;
    // Independently compare both paths to the rod-end pin in the hopper frame.
    const double rod_x = -0.15 + length * std::sin(pitch);
    const double rod_z = 0.265 + length * std::cos(pitch);
    const double door_x = 0.18 - 0.34 * std::cos(pose.door);
    const double door_z = 0.045 - 0.34 * std::sin(pose.door);
    require(std::hypot(rod_x - door_x, rod_z - door_z) < 1e-12, "Pin positions coincide");
    require(std::abs(pose.base + pose.tip + pose.door) < 1e-12, "Tip orientation follows door");
    previous_angle = pose.door;
    previous_base = pose.base;
  }
  require(deposition::pose_for_extension(-1.0).extension == 0.0, "Lower command clamp");
  require(deposition::pose_for_extension(1.0).extension == 0.18, "Upper command clamp");
  for (double invalid : {std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()})
  {
    bool rejected = false;
    try {
      deposition::pose_for_extension(invalid);
    } catch (const std::invalid_argument &) {
      rejected = true;
    }
    require(rejected, "Nonfinite commands must be rejected");
  }
  require(deposition::advance_extension(0.1, 0.18, 0.0) == 0.1, "Pause freezes travel");
  require(deposition::advance_extension(0.1, 0.18, -1.0) == 0.1, "Negative elapsed time freezes travel");
  require(std::abs(deposition::advance_extension(0.1, 0.18, 100.0) - 0.101) < 1e-12,
    "Large time jumps cannot skip the travel ramp");
  double extension = 0.0;
  for (int i = 0; i < 450; ++i) {
    const double next = deposition::advance_extension(extension, 0.18, 0.02);
    require(next >= extension && next - extension <= 0.0004 + 1e-12, "Opening speed limit");
    extension = next;
  }
  require(std::abs(extension - 0.18) < 1e-12, "Full opening in nine simulated seconds");
  for (int i = 0; i < 450; ++i) {
    extension = deposition::advance_extension(extension, 0.0, 0.02);
  }
  require(extension < 1e-12, "Retraction closes the door");
  std::cout << "Passed linkage closure at 1001 positions, pivot limits/continuity, "
    "input handling and simulated travel checks.\n";
}
