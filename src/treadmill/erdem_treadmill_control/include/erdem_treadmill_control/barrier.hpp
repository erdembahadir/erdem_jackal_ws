// Braking-distance velocity barrier of the safety supervisor (decided 9 Nov, after the runaway test): near the hood and the
// rear belt end the commanded wheel speed is capped so that the robot's lab-frame speed toward that edge can still be
// braked to zero before the footprint reaches the edge (minus d_min):
//     d - d_min >= v T_d + v^2 / (2 a_brake)   ->   v_allow(d) = a_brake (sqrt(T_d^2 + 2 (d - d_min) / a_brake) - T_d)
// d: footprint-to-edge distance of the yaw-rotated footprint (footprint.hpp); lab-frame speed xdot = v cos(yaw) - v_b
// (estimate x_hat, yaw_hat, v_b_hat only). Front: xdot <= v_allow(d_front); rear: xdot >= -v_allow(d_rear).
#pragma once

#include <algorithm>
#include <cmath>

#include "erdem_treadmill_control/footprint.hpp"

namespace erdem_treadmill_control
{

struct BarrierParams
{
  bool enabled = true;
  double t_d = 0.25;       // [s] actuator + estimation delay (sysid upper corner: dead time 0.10 incl. the 0.08 MCU delay,
                           //     lag 0.125 -> 0.225 s command to estimate, + one 20 ms cycle, rounded up)
  double a_brake = 1.5;    // [m/s^2] braking deceleration assumed (below the platform's 2.0)
  double d_min = 0.05;     // [m] the curve ends this far from the edge (Gazebo runaway: up to 1.5 cm overshoot at 0.7 m/s; pass 2 cm)
};

// largest lab-frame speed toward an edge at footprint distance d that can still be braked before d_min
inline double barrier_speed(double d, const BarrierParams & p)
{
  const double de = d - p.d_min;
  if (de <= 0.0) return 0.0;
  return p.a_brake * (std::sqrt(p.t_d * p.t_d + 2.0 * de / p.a_brake) - p.t_d);
}

struct BarrierResult
{
  double v = 0.0;          // wheel speed after the barrier
  int side = 0;            // 0 inactive, +1 capped by the front (hood), -1 by the rear end
};

// cap the wheel speed command v (robot at x, y, yaw on a belt of estimated speed vb)
inline BarrierResult barrier_clamp(double v, double x, double y, double yaw, double vb, const BeltGeometry & g,
  const BarrierParams & p)
{
  BarrierResult r;
  r.v = v;
  if (!p.enabled) return r;
  const auto m = footprint_margins(x, y, yaw, g);
  const double c = std::max(std::cos(yaw), 0.5);
  const double hi = (vb + barrier_speed(m.front, p)) / c;     // xdot = v c - vb <= v_allow(front)
  const double lo = (vb - barrier_speed(m.rear, p)) / c;      // xdot >= -v_allow(rear)
  if (lo > hi) {                                              // both edges close (cannot happen on this belt): stand still
    r.v = 0.5 * (lo + hi);
    r.side = r.v < v ? 1 : -1;
  } else if (v > hi) {
    r.v = hi;
    r.side = 1;
  } else if (v < lo) {
    r.v = lo;
    r.side = -1;
  }
  return r;
}

}  // namespace erdem_treadmill_control
