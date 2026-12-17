// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cmath>

namespace ranger_nav_plugins
{
// The base dispatches on exact zero. A DWB sample intended as zero can be
// +/-3.47e-18 after repeated additions. This is not a steering deadband.
inline double cleanAxis(double value)
{
  return std::abs(value) <= 1e-12 ? 0.0 : value;
}

enum class DriveBranch {stopped, steer, parallel, reverse_parallel, pivot};

inline DriveBranch driveBranch(double x, double y, double yaw)
{
  if (cleanAxis(y) != 0.0) {
    // The physical parallel drive uses atan(y/x) and a signed wheel speed.
    // Crossing x=0 near lateral can require a near-pi steering change.
    return cleanAxis(x) < 0.0 ? DriveBranch::reverse_parallel : DriveBranch::parallel;
  }
  if (cleanAxis(x) != 0.0) {return DriveBranch::steer;}
  return cleanAxis(yaw) == 0.0 ? DriveBranch::stopped : DriveBranch::pivot;
}
}  // namespace ranger_nav_plugins
