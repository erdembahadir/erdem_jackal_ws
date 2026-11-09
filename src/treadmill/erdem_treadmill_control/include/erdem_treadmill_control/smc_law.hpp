// Sliding-mode station-keeping law, ROS-free (one 50 Hz cycle).  Port of treadmill_matlab simulink/blocks/sk_smc_controller.m;
// design and parameter choice: treadmill_matlab design/smc/smc_design.md.  The plugin (smc_controller.cpp) reads the
// parameters and calls step(); the unit tests call it directly.
//
// Longitudinal (belt = matched disturbance, v_b_hat its known part, through the same low-pass as the PID):
//   s_x = ex + lam_x sig, sig' = ex                     integral sliding surface; sig = -ex / lam_x after a reset
//   u_x = -lam_x ex - q_x s_x - k_x sat(s_x / phi_x)    equivalent control + constant/proportional reaching law
//   v   = (vb_ff + u_x) / max(cos yaw, 0.5)
// Lateral / heading, run mode (|vb_ff| >= v_min_sched, left below v_min_sched - v_sched_hyst):
//   s_l = eyaw + (lam_y / v_s) ey,  v_s = max(|vb_ff|, v_min_sched)
//   w   = -(lam_y / v_s) vb_ff sin(yaw) - q_w s_l - k_w sat(s_l / phi_w)
// Low-speed mode: s_l = eyaw (heading only), as the PID.
#pragma once

#include <algorithm>
#include <cmath>
#include <string>

namespace erdem_treadmill_control
{

struct SmcParams
{
  // design values (treadmill_matlab design/ms_rule/ms_rule.md: worst-case Ms = the PID's)
  double lam_x = 0.5, q_x = 1.1805, k_x = 0.02, phi_x = 0.06777;   // [1/s], [1/s], [m/s], [m]
  double lam_y = 0.7, q_w = 0.9517, k_w = 0.01, phi_w = 0.04203;   // [1/s], [1/s], [rad/s], [rad]
  double ff_filter_tau = 0.3, v_min_sched = 0.15, v_sched_hyst = 0.05;
  double reentry_rate_x = 0.1, reentry_rate_w = 0.3;
  double v_min = -0.2, v_max = 0.7, w_max = 0.5;                 // limits.* of the node
};

struct SmcInput
{
  double ex = 0, ey = 0, eyaw = 0, yaw = 0, v_b = 0;
  bool freeze = false, reentry = false, conditional = true;
};

struct SmcOutput
{
  double v = 0, w = 0;
  double ff = 0, u_lin_x = 0, u_sw_x = 0, w_lin = 0, w_sw = 0, s_x = 0, s_l = 0;
  bool sat_v = false, sat_w = false;
  bool low_speed = false;
};

class SmcLaw
{
public:
  void reset()
  {
    have_sig_ = false;
    ux_applied_ = 0.0;
    wfb_applied_ = 0.0;
    have_ff_ = false;            // the feed-forward filter restarts at the current estimate (bumpless)
  }

  void notify_hold()
  {
    ux_applied_ = 0.0;           // during a hold the wheels follow v_b only: no feedback applied
    wfb_applied_ = 0.0;
  }

  SmcOutput step(const SmcInput & in, const SmcParams & p, double dt)
  {
    SmcOutput o;
    if (!have_ff_ || p.ff_filter_tau <= 0.0) vb_ff_ = in.v_b;
    else if (dt > 0.0) vb_ff_ += dt / (p.ff_filter_tau + dt) * (in.v_b - vb_ff_);
    have_ff_ = true;
    const double vb = vb_ff_;
    o.ff = vb;

    // --- longitudinal
    if (!have_sig_) {
      sig_ = -in.ex / p.lam_x;
      have_sig_ = true;
    }
    o.s_x = in.ex + p.lam_x * sig_;
    o.u_sw_x = -p.k_x * sat1(o.s_x / p.phi_x);
    o.u_lin_x = -p.lam_x * in.ex - p.q_x * o.s_x;
    double u_x = o.u_lin_x + o.u_sw_x;
    if (in.reentry) {
      const double st = p.reentry_rate_x * dt;
      u_x = ux_applied_ + std::clamp(u_x - ux_applied_, -st, st);
    }
    ux_applied_ = u_x;
    const double cy = std::max(std::cos(in.yaw), 0.5);
    const double v_unsat = (vb + u_x) / cy;
    o.v = std::clamp(v_unsat, p.v_min, p.v_max);
    o.sat_v = o.v != v_unsat;
    if (!in.freeze && !(o.sat_v && in.conditional)) sig_ += dt * in.ex;

    // --- lateral / heading
    const double vs = std::abs(vb);
    const bool run = vs >= p.v_min_sched || (!low_speed_ && vs >= p.v_min_sched - p.v_sched_hyst);
    double w_eq = 0.0;
    if (run) {
      const double vsch = std::max(vs, p.v_min_sched);
      o.s_l = in.eyaw + (p.lam_y / vsch) * in.ey;
      w_eq = -(p.lam_y / vsch) * vb * std::sin(in.yaw);
    } else {
      o.s_l = in.eyaw;
    }
    o.w_sw = -p.k_w * sat1(o.s_l / p.phi_w);
    o.w_lin = w_eq - p.q_w * o.s_l;
    double w_unsat = o.w_lin + o.w_sw;
    if (in.reentry) {
      const double st = p.reentry_rate_w * dt;
      w_unsat = wfb_applied_ + std::clamp(w_unsat - wfb_applied_, -st, st);
    }
    wfb_applied_ = w_unsat;
    o.w = std::clamp(w_unsat, -p.w_max, p.w_max);
    o.sat_w = o.w != w_unsat;
    low_speed_ = !run;
    o.low_speed = low_speed_;
    return o;
  }

  double sigma() const {return sig_;}

private:
  static double sat1(double x) {return std::clamp(x, -1.0, 1.0);}
  double sig_ = 0.0, ux_applied_ = 0.0, wfb_applied_ = 0.0, vb_ff_ = 0.0;
  bool have_sig_ = false, have_ff_ = false, low_speed_ = false;
};

}  // namespace erdem_treadmill_control
