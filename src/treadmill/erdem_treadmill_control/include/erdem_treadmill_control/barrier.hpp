// Braking-distance velocity barrier of the safety supervisor (decided 9 Nov, after the runaway test): near the hood and the
// rear belt end the commanded wheel speed is capped so that the robot's lab-frame speed toward that edge can still be
// braked to zero before the footprint reaches the edge (minus d_min):
//     d - d_min >= v T_d + v^2 / (2 a_brake)   ->   v_allow(d) = a_brake (sqrt(T_d^2 + 2 (d - d_min) / a_brake) - T_d)
// d: footprint-to-edge distance of the yaw-rotated footprint (footprint.hpp); lab-frame speed xdot = v cos(yaw) - v_b
// (estimate x_hat, yaw_hat, v_b_hat only). Front: xdot <= v_allow(d_front); rear: xdot >= -v_allow(d_rear).
#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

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

// ---------------------------------------------------------------------------------------------------------------------
// Lateral barrier (decided 10 Nov, after the forced-w runaway: footprint 2.35 cm past the side edge at ~15 deg yaw).
// The yaw-rotated footprint must stay >= d_min from both side edges.  Two effects move it: drift y_dot = v sin(psi)
// (v = wheel speed; the belt moves along x only) and the corner swing of rotation (half width hl |sin psi| + hw cos psi:
// at y 0 the corners reach the edge at ~7.6 deg).  Only w is changed (never v).
// Model of the yaw response (sysid 26 Oct, w_cmd -> IMU: dead time T 0.08-0.10 s incl. the MCU delay, lag tau 0.11-0.125 s;
// both taken ~20 % beyond): an output w acts after t_dead, the yaw rate follows it through a first-order lag tau_w, at most
// a_w (the platform's angular acceleration), times an unknown yaw gain (gain_min .. gain_max, worst case in each phase).
// The estimate's yaw comes from the IMU, so the MCU delay is inside t_dead.  The supervisor keeps its own outputs of the
// last t_dead (the pipeline, exact) and the modelled rate.  Each candidate w is checked by a prediction from the estimate:
//   the pipeline (outputs already sent), then the candidate for `hold`, then a recovery turn toward heading 0 at w_rec
//   (braked at a_w to stop at heading 0), until the heading is back at 0 and the rate at 0 (at most `horizon`).
// Admissible: the side margin stays >= d_min along the whole prediction.  The admissible candidate closest to the command
// is used (the command itself when admissible: no change); if none is admissible, the one keeping the largest margin.
struct LateralBarrierParams
{
  bool enabled = true;
  double t_dead = 0.12;    // [s] dead time of the yaw response (sysid 0.08-0.10 s, w_cmd -> IMU)
  double tau_w = 0.15;     // [s] first-order lag of the yaw rate (sysid 0.11-0.125 s)
  double a_w = 4.0;        // [rad/s^2] platform angular acceleration limit (diff_4wd.yaml angular.z.max_acceleration)
  double d_min = 0.008;    // [m] footprint to side edge in the prediction (Gazebo forced-w runaway overshoots it by up to
                           //     ~3 mm; the requirement is >= 5 mm actual)
  double hold = 0.10;      // [s] the candidate is assumed held this long before the recovery (conservative: a faulty
                           //     command cannot sneak through in single-cycle bursts)
  double gain_max = 1.25;  // actual / commanded yaw rate, worst case toward the edge (sim 1.22, robot 0.89-0.93: sysid README)
  double gain_min = 0.85;  // the same, worst case for the turn back
  double horizon = 3.0;    // [s] prediction length
  double dt = 0.02;        // [s] supervisor period = prediction step
  int n_cand = 41;         // w candidates over [-w_max, w_max]
};

// one step of the yaw-rate model (commanded units): first-order lag tau_w, at most a_w
inline double lag_step(double rate, double target, const LateralBarrierParams & p)
{
  const double d = (target - rate) * p.dt / (p.tau_w + p.dt);
  return rate + std::clamp(d, -p.a_w * p.dt, p.a_w * p.dt);
}

// outputs of the last t_dead (oldest first, one entry per dt of time) and the modelled yaw rate they produce
// (in commanded units; the prediction applies the yaw gain)
struct LateralState
{
  std::vector<double> pipe;
  double rate = 0.0;
  double t_last = -1.0;
  // the output w at time t: one pipeline entry per elapsed dt (the supervisor cycles on commands and on its timer)
  void push(double w_out, const LateralBarrierParams & p, double t = -1.0)
  {
    int n = 1;
    if (t >= 0.0) {
      if (t_last < 0.0) t_last = t - p.dt;
      n = static_cast<int>(std::floor((t - t_last) / p.dt + 1e-6));
      if (n <= 0) {                                   // a second cycle inside the same dt: replace the newest entry
        if (!pipe.empty()) pipe.back() = w_out;
        return;
      }
      n = std::min(n, 50);
      t_last += n * p.dt;
    }
    const size_t len = static_cast<size_t>(std::max(1.0, std::round(p.t_dead / p.dt)));
    for (int k = 0; k < n; ++k) {
      pipe.push_back(w_out);
      while (pipe.size() > len) {
        const double acting = pipe.front();
        pipe.erase(pipe.begin());
        rate = lag_step(rate, acting, p);
      }
    }
  }
  void reset() {pipe.clear(); rate = 0.0; t_last = -1.0;}
};

struct LateralResult
{
  double w = 0.0;
  bool active = false;     // the command was changed
  double margin = 0.0;     // predicted minimum side margin of the chosen w [m]
};

inline double lateral_min_margin(double wc, const LateralState & st, double y, double yaw, double v, double w_rec,
  const BeltGeometry & g, const LateralBarrierParams & p)
{
  const double hl = 0.5 * g.robot_length, hw = 0.5 * g.robot_width;
  auto margin = [&](double yy, double ps) {
    return g.side_edge_y - (std::abs(yy) + hl * std::abs(std::sin(ps)) + hw * std::abs(std::cos(ps)));
  };
  // the pipeline acts first; with fewer stored outputs than T_d (start-up) the missing ones are the current rate
  const size_t n_d = static_cast<size_t>(std::max(1.0, std::round(p.t_dead / p.dt)));
  std::vector<double> seq(n_d > st.pipe.size() ? n_d - st.pipe.size() : 0, st.rate);
  seq.insert(seq.end(), st.pipe.begin(), st.pipe.end());
  const int n_hold = static_cast<int>(std::max(1.0, std::round(p.hold / p.dt)));
  for (int k = 0; k < n_hold; ++k) seq.push_back(wc);
  // r: commanded-unit yaw rate (follows the commands at a_w); the actual rate is gain x r, with the gain chosen worst case:
  // gain_max while the rate turns the robot toward the nearer edge (or keeps it off the centre line), gain_min while it
  // turns it back
  double yy = y, ps = yaw, r = st.rate, mn = margin(yy, ps);
  const int n = static_cast<int>(std::ceil(p.horizon / p.dt));
  for (int k = 0; k < n; ++k) {
    double target;
    const bool recovering = k >= static_cast<int>(seq.size());
    if (!recovering) {
      target = seq[k];
    } else {
      const double brake = std::sqrt(2.0 * p.a_w * p.gain_min * std::abs(ps));
      target = -std::copysign(std::min(w_rec, brake / p.gain_min), ps);
      if (std::abs(ps) < 1e-4 && std::abs(r) < 1e-3) break;
    }
    r = lag_step(r, target, p);
    const bool outward = r * ps > 0.0 || (ps == 0.0 && r * yy >= 0.0);
    const double gain = outward ? p.gain_max : p.gain_min;
    yy += v * std::sin(ps) * p.dt;
    ps += gain * r * p.dt;
    mn = std::min(mn, margin(yy, ps));
  }
  return mn;
}

inline LateralResult lateral_barrier(double w_cmd, const LateralState & st, double y, double yaw, double v, double w_max,
  const BeltGeometry & g, const LateralBarrierParams & p)
{
  LateralResult r;
  r.w = w_cmd;
  if (!p.enabled) return r;
  r.margin = lateral_min_margin(w_cmd, st, y, yaw, v, w_max, g, p);
  if (r.margin >= p.d_min) return r;
  double best_w = w_cmd, best_dist = 1e9, safest_w = w_cmd, safest_m = r.margin;
  for (int i = 0; i < p.n_cand; ++i) {
    const double wc = -w_max + 2.0 * w_max * i / (p.n_cand - 1);
    const double m = lateral_min_margin(wc, st, y, yaw, v, w_max, g, p);
    if (m >= p.d_min && std::abs(wc - w_cmd) < best_dist) {
      best_dist = std::abs(wc - w_cmd);
      best_w = wc;
    }
    if (m > safest_m) {
      safest_m = m;
      safest_w = wc;
    }
  }
  r.active = true;
  if (best_dist < 1e9) {
    r.w = best_w;
    r.margin = lateral_min_margin(best_w, st, y, yaw, v, w_max, g, p);
  } else {
    r.w = safest_w;
    r.margin = safest_m;
  }
  return r;
}

}  // namespace erdem_treadmill_control
