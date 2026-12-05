// Copyright 2026 URRC
// SPDX-License-Identifier: Apache-2.0
#ifndef SCRIPT__DEPOSITION_KINEMATICS_HPP_
#define SCRIPT__DEPOSITION_KINEMATICS_HPP_

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace deposition
{
// Match the pin locations and limits documented in description/urdf/deposition.xacro.
constexpr double kHorizontalOffset = 0.33;
constexpr double kVerticalOffset = 0.22;
constexpr double kDoorPinRadius = 0.34;
constexpr double kMaximumExtension = 0.18;
constexpr double kMaximumDoorAngle = 0.552;
constexpr double kCommandSpeed = 0.02;  // m/s; below the URDF's 0.03 m/s limit.

struct Pose
{
  double door;
  double base;
  double extension;
  double tip;
};

inline double closed_length()
{
  return std::hypot(kHorizontalOffset - kDoorPinRadius, kVerticalOffset);
}

inline double extension_for_angle(double angle)
{
  return std::hypot(
    kHorizontalOffset - kDoorPinRadius * std::cos(angle),
    kVerticalOffset + kDoorPinRadius * std::sin(angle)) - closed_length();
}

inline Pose pose_for_extension(double extension)
{
  if (!std::isfinite(extension)) {
    throw std::invalid_argument("Deposition extension must be finite");
  }
  extension = std::clamp(extension, 0.0, kMaximumExtension);
  double lower = 0.0;
  double upper = kMaximumDoorAngle;
  // The length is strictly increasing over the allowed door range.
  for (int step = 0; step < 60; ++step) {
    const double midpoint = (lower + upper) / 2.0;
    if (extension_for_angle(midpoint) < extension) {
      lower = midpoint;
    } else {
      upper = midpoint;
    }
  }
  const double door = (lower + upper) / 2.0;
  const double dx = kHorizontalOffset - kDoorPinRadius * std::cos(door);
  const double dz = -kVerticalOffset - kDoorPinRadius * std::sin(door);
  const double pi = std::acos(-1.0);
  double pitch = std::atan2(dx, dz);
  if (pitch > 0.0) {
    pitch -= 2.0 * pi;  // Keep the pivot continuous as the pin passes below the base.
  }
  const double base = pitch - std::atan2(
    kHorizontalOffset - kDoorPinRadius, -kVerticalOffset);
  return {door, base, extension, -door - base};
}

inline double advance_extension(double current, double target, double dt)
{
  const double travel = kCommandSpeed * std::clamp(dt, 0.0, 0.05);
  return std::clamp(current + std::clamp(target - current, -travel, travel),
    0.0, kMaximumExtension);
}
}  // namespace deposition
#endif  // SCRIPT__DEPOSITION_KINEMATICS_HPP_
