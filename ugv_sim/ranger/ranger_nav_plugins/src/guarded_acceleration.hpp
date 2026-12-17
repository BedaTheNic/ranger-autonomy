// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include "geometry_msgs/msg/twist.hpp"

namespace ranger_nav_plugins
{
// The odometry can still report cruising speed for a cycle after a protective
// stop. Bound the next speed increase against the last guarded command too.
// This cannot generate motion, delay braking or change an arc's curvature.
class GuardedAcceleration
{
public:
  using Clock = std::chrono::steady_clock;
  using Command = geometry_msgs::msg::Twist;

  explicit GuardedAcceleration(double acceleration, double period)
  : acceleration_(acceleration), period_(period) {}

  void observe(const Command & output, Clock::time_point now)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double speed = std::hypot(output.linear.x, output.linear.y);
    observed_ = std::isfinite(speed) ? speed : 0.;
    received_ = now;
  }

  void limit(Command & request, Clock::time_point now)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double dt = sent_ == Clock::time_point{} ? period_ :
      std::clamp(std::chrono::duration<double>(now - sent_).count(), 0., period_);
    sent_ = now;
    const double speed = std::hypot(request.linear.x, request.linear.y);
    if (!(speed > 0.) || !std::isfinite(speed)) {return;}
    const bool fresh = received_ != Clock::time_point{} && now >= received_ &&
      now - received_ <= std::chrono::duration<double>(2.5 * period_);
    const double cap = (fresh ? observed_ : 0.) + acceleration_ * dt;
    if (speed <= cap) {return;}
    const double scale = cap / speed;
    request.linear.x *= scale;
    request.linear.y *= scale;
    request.angular.z *= scale;
  }

private:
  std::mutex mutex_;
  Clock::time_point received_{}, sent_{};
  const double acceleration_, period_;
  double observed_{0.};
};
}  // namespace ranger_nav_plugins
