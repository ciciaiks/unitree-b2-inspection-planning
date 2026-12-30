#pragma once

#include <algorithm>
#include <cmath>

namespace b2_gazebo
{
struct ShuttlePose
{
  double distance;
  double yaw;
  double swing;
};

// Endpoints are fixed in the world. Use simulation time, including after a reset.
inline ShuttlePose shuttlePose(double time, double length, double speed, double wait, bool reverse)
{
  constexpr double pi = 3.141592653589793;
  const double travel = length / speed;
  const double half = travel + wait;
  const double phase = std::fmod(time, 2 * half);
  const bool returning = phase >= half;
  const double t = returning ? phase - half : phase;
  const double d = std::min(t * speed, length);
  const double turn = std::clamp((t - travel) / wait, 0.0, 1.0);
  const double yaw = reverse ? 0.0 :
    pi * ((returning ? 1.0 : 0.0) + turn * turn * (3 - 2 * turn));
  // Pendulum approximation for visible limbs only. The sensor envelope stays constant.
  const double blend = std::min({1.0, t * 5, std::max(0.0, (travel - t) * 5)});
  const double swing = reverse ? 0.0 : .235 * blend * std::sin(2 * pi * d / .78);
  return {returning ? length - d : d, yaw, swing};
}
}  // namespace b2_gazebo
