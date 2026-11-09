// PID station-keeping law, ROS-free (one 50 Hz cycle).  Port of treadmill_matlab simulink/blocks/sk_pid_controller.m; the
// plugin (controllers.cpp, PidController) reads the parameters and calls step(); test_pid_law replays MATLAB vectors
// (treadmill_matlab design/pid_tuning_amax/pid_vectors.m) to 1e-9.
//
// Longitudinal: x' = v cos(yaw) - v_b  ->  v = (vb_ff + u_x) / max(cos yaw, 0.5),  u_x = -kp_x ex - I_x - kd_x xdot
//   D term, d_mode 0 (until 9 Nov): xdot = filtered finite difference of ex (time constant d_filter_tau; setpoint kick);
//   d_mode 1 (treadmill_matlab design/pid_tuning_amax): on the measurement, xdot_hat = v_wheel cos(yaw) - v_b (the EKF's
//   wheel-speed input and belt-speed estimate; no lidar differentiation, no setpoint kick), first-order low-pass with
//   tau_d = (kd_x / kp_x) / d_N, initialised to the measurement after a reset / hold.
//   Back-calculation anti-windup and conditional integration, integrator freeze: unchanged.
// Lateral / heading: w = -2 zeta wn eyaw - wn^2 / v_s ey - I_y (run mode), heading only in low-speed mode.
#pragma once

#include <algorithm>
#include <cmath>

namespace erdem_treadmill_control
{

struct PidParams
{
  double kp_x = 1.5, ki_x = 0.5, kd_x = 0.0, kt_x = 5.0;
  double wn = 1.5, zeta = 0.8, v_min_sched = 0.25, v_sched_hyst = 0.0;
  double ki_y = 0.0, kt_y = 5.0;
  double d_filter_tau = 0.2;              // d_mode 0
  double d_mode = 0.0, d_N = 3.0;         // d_mode 1: D on the measurement, tau_d = (kd_x / kp_x) / d_N
  double reentry_rate_x = 0.1, reentry_rate_w = 0.3;
  double ff_filter_tau = 0.0;
  double v_min = -0.2, v_max = 1.2, w_max = 1.0;   // limits.* of the node
};

struct PidInput
{
  double ex = 0, ey = 0, eyaw = 0, yaw = 0, v_b = 0;
  double v_wheel = 0;                     // TreadmillEstimate.v_wheel (d_mode 1)
  bool freeze = false, reentry = false, conditional = true;
};

struct PidOutput
{
  double v = 0, w = 0;
  double ff = 0, p_x = 0, i_x = 0, d_x = 0, p_yaw = 0, p_y = 0, i_y = 0;
  bool sat_v = false, sat_w = false;
  bool low_speed = false;
};

class PidLaw
{
public:
  void reset()
  {
    ix_ = 0.0;
    iy_ = 0.0;
    have_prev_ = false;
    xdot_ = 0.0;
    ux_applied_ = 0.0;
    wfb_applied_ = 0.0;
    have_ff_ = false;                     // the feed-forward filter restarts at the current estimate (bumpless)
  }

  void notify_hold()
  {
    ux_applied_ = 0.0;                    // during a hold the wheels follow v_b only: no feedback applied
    wfb_applied_ = 0.0;
    have_prev_ = false;                   // x history is stale after an outage (derivative term)
  }

  PidOutput step(const PidInput & in, const PidParams & p, double dt)
  {
    PidOutput o;
    // belt-speed feed-forward through a first-order low-pass
    if (!have_ff_ || p.ff_filter_tau <= 0.0) vb_ff_ = in.v_b;
    else if (dt > 0.0) vb_ff_ += dt / (p.ff_filter_tau + dt) * (in.v_b - vb_ff_);
    have_ff_ = true;
    const double vb = vb_ff_;
    o.ff = vb;

    // --- longitudinal
    if (p.d_mode == 1.0) {                // D on the measurement (EKF velocity estimate)
      const double meas = in.v_wheel * std::cos(in.yaw) - in.v_b;
      if (!have_prev_) {
        xdot_ = meas;
      } else if (dt > 1e-4) {
        const double tau_d = std::abs(p.kd_x) / std::max(p.kp_x, 1e-6) / p.d_N;
        const double a = dt / (tau_d + dt);
        xdot_ += a * (meas - xdot_);
      }
    } else if (have_prev_ && dt > 1e-4) { // filtered finite difference of x (only used when kd_x != 0)
      const double a = dt / (p.d_filter_tau + dt);
      xdot_ += a * ((in.ex - prev_ex_) / dt - xdot_);
    }
    prev_ex_ = in.ex;
    have_prev_ = true;
    const double c = std::max(std::cos(in.yaw), 0.5);
    o.p_x = -p.kp_x * in.ex;
    o.d_x = -p.kd_x * xdot_;
    double u_x = o.p_x + o.d_x - ix_;
    if (in.reentry) {                     // bumpless re-entry: feedback term moves at a limited rate
      const double st = p.reentry_rate_x * dt;
      u_x = ux_applied_ + clamp(u_x - ux_applied_, -st, st);
    }
    ux_applied_ = u_x;
    const double v_unsat = (vb + u_x) / c;
    o.v = clamp(v_unsat, p.v_min, p.v_max);
    o.sat_v = o.v != v_unsat;
    // back-calculation anti-windup: I' = ki x + kt (u_x - u_x_sat); conditional integration: no error term while saturated
    const double u_x_sat = o.v * c - vb;
    if (!in.freeze) ix_ += dt * ((o.sat_v && in.conditional ? 0.0 : p.ki_x * in.ex) + p.kt_x * (u_x - u_x_sat));
    o.i_x = ix_;

    // --- lateral
    const double vs = std::abs(vb);
    const bool run = vs >= p.v_min_sched || (!last_low_ && vs >= p.v_min_sched - p.v_sched_hyst);
    double w_unsat;
    if (run) {
      o.low_speed = false;
      o.p_yaw = -2.0 * p.zeta * p.wn * in.eyaw;
      o.p_y = -(p.wn * p.wn / vs) * in.ey;
      w_unsat = o.p_y + o.p_yaw - iy_;
    } else {
      o.low_speed = true;
      iy_ = 0.0;
      o.p_yaw = -2.0 * p.zeta * p.wn * in.eyaw;
      w_unsat = o.p_yaw;
    }
    if (in.reentry) {
      const double st = p.reentry_rate_w * dt;
      w_unsat = wfb_applied_ + clamp(w_unsat - wfb_applied_, -st, st);
    }
    wfb_applied_ = w_unsat;
    o.w = clamp(w_unsat, -p.w_max, p.w_max);
    o.sat_w = o.w != w_unsat;
    if (!o.low_speed && p.ki_y > 0.0 && !in.freeze) {
      iy_ += dt * ((o.sat_w && in.conditional ? 0.0 : p.ki_y * in.ey) + p.kt_y * (w_unsat - o.w));
    }
    o.i_y = iy_;
    if (o.low_speed != last_low_) {       // mode change: reset the lateral integrator
      iy_ = 0.0;
      last_low_ = o.low_speed;
    }
    return o;
  }

private:
  static double clamp(double x, double lo, double hi) {return std::min(std::max(x, lo), hi);}
  double ix_ = 0, iy_ = 0, prev_ex_ = 0, xdot_ = 0, ux_applied_ = 0, wfb_applied_ = 0, vb_ff_ = 0;
  bool have_prev_ = false, have_ff_ = false, last_low_ = false;
};

}  // namespace erdem_treadmill_control
