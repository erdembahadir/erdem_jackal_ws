// Linear ADRC station-keeping law, ROS-free (one 50 Hz cycle).  Port of treadmill_matlab simulink/blocks/sk_adrc_controller.m;
// design and parameter choice: treadmill_matlab design/adrc/adrc_design.md and design/ms_rule/ms_rule.md.  The plugin
// (adrc_controller.cpp) reads the parameters and calls step(); the unit tests call it directly.
//
// Longitudinal, plant x' = u_x + f, u_x = v cos(yaw) - ff (ff = v_b_hat through the PID's low-pass if use_ff, else 0):
//   ESO (2nd order, on the absolute x = ex + sp_x):  e = x - z1;  z1' = z2 + u_x + 2 wo_x e;  z2' = wo_x^2 e
//   control:  u_x = wc_x (sp_x - z1) - z2      (the setpoint enters only the control law: a setpoint step leaves the ESO alone)
//   the ESO input is the applied u_x (after the re-entry rate limit and the wheel-speed limits): no windup
// Lateral / heading, run mode (|vb_ff| >= v_min_sched, left below v_min_sched - v_sched_hyst); plant y'' = b0 w + f_y,
//   b0 = max(|vb_ff|, v_min_sched); y' measured kinematically as yd = vb_ff sin(yaw):
//   reduced-order ESO on y':  e = yd - z1;  z1' = z2 + b0 w + 2 wo_y e;  z2' = wo_y^2 e
//   control:  w = (-wc_y^2 ey - 2 wc_y yd - z2) / b0      (z2 = 0: the PID's lateral law with zeta 1, wn wc_y)
// Low-speed mode: w = -2 wc_y eyaw (heading only); the lateral ESO is frozen and re-initialised when run mode returns.
// After reset() the ESOs start at the measurement with a zero disturbance estimate.  After a hold (notify_hold(), estimate
// invalid or supervisor holding) z1 is re-initialised at the measurement and the disturbance estimate z2 is kept.  With
// freeze (supervisor holding, hardening.freeze) the ESOs do not integrate: the wheels do not follow the controller then.
// After a detected estimate jump (jump) z1 is re-initialised at the new measurement and z2 kept, as after a hold: otherwise
// the ESO reads the jump as a disturbance and the slow loop carries the robot away (sim jump case, 7 Nov: 136 mm).
#pragma once

#include <algorithm>
#include <cmath>

namespace erdem_treadmill_control
{

struct AdrcParams
{
  // design values (treadmill_matlab design/ms_rule/ms_rule.md: worst-case Ms = the PID's)
  double wc_x = 0.18, wo_x = 1.44;        // [rad/s] longitudinal controller / observer bandwidth
  double wc_y = 0.2262, wo_y = 1.131;     // [rad/s] lateral
  double use_ff = 1.0;                    // 1 = EKF belt-speed feed-forward + ESO on the residual, 0 = pure ADRC
  double ff_filter_tau = 0.3, v_min_sched = 0.15, v_sched_hyst = 0.05;
  double reentry_rate_x = 0.1, reentry_rate_w = 0.3;
  double v_min = -0.2, v_max = 0.7, w_max = 0.5;   // limits.* of the node
};

struct AdrcInput
{
  double ex = 0, ey = 0, eyaw = 0, yaw = 0, v_b = 0;
  double sp_x = 0;                        // absolute x setpoint: the ESO runs on x = ex + sp_x (2-DOF setpoint path)
  bool freeze = false, reentry = false;
  bool jump = false;                      // the estimate jumped (MATLAB block: reentry == 2)
};

struct AdrcOutput
{
  double v = 0, w = 0;
  double ff = 0, u_x = 0, z1x = 0, z2x = 0, w_fb = 0, z1l = 0, z2l = 0;
  bool sat_v = false, sat_w = false;
  bool low_speed = false;
};

class AdrcLaw
{
public:
  // ESO status: RESET = start at the measurement with z2 = 0; HOLD = z1 at the measurement, z2 kept; RUN
  enum Status {RESET = 0, HOLD = 1, RUN = 2};

  void reset()
  {
    have_x_ = RESET;
    have_l_ = RESET;
    ux_applied_ = 0.0;
    wfb_applied_ = 0.0;
    have_ff_ = false;            // the feed-forward filter restarts at the current estimate (bumpless)
  }

  void notify_hold()
  {
    ux_applied_ = 0.0;           // during a hold the wheels follow v_b only: no feedback applied
    wfb_applied_ = 0.0;
    have_x_ = std::min(have_x_, static_cast<int>(HOLD));
    have_l_ = std::min(have_l_, static_cast<int>(HOLD));
  }

  AdrcOutput step(const AdrcInput & in, const AdrcParams & p, double dt)
  {
    AdrcOutput o;
    if (!have_ff_ || p.ff_filter_tau <= 0.0) vb_ff_ = in.v_b;
    else if (dt > 0.0) vb_ff_ += dt / (p.ff_filter_tau + dt) * (in.v_b - vb_ff_);
    have_ff_ = true;
    const double ff = p.use_ff * vb_ff_;
    o.ff = ff;

    // --- longitudinal
    const double x = in.ex + in.sp_x;
    if (have_x_ == RESET) {z1x_ = x; z2x_ = 0.0;}
    if (have_x_ == HOLD || (in.jump && have_x_ == RUN)) z1x_ = x;
    have_x_ = RUN;
    double u_x = p.wc_x * (in.sp_x - z1x_) - z2x_;
    if (in.reentry) {
      const double st = p.reentry_rate_x * dt;
      u_x = ux_applied_ + std::clamp(u_x - ux_applied_, -st, st);
    }
    ux_applied_ = u_x;
    o.u_x = u_x;
    const double cy = std::max(std::cos(in.yaw), 0.5);
    const double v_unsat = (ff + u_x) / cy;
    o.v = std::clamp(v_unsat, p.v_min, p.v_max);
    o.sat_v = o.v != v_unsat;
    if (!in.freeze) {
      const double u_app = o.v * cy - ff;           // what the wheels are asked to do (the ESO's input)
      const double e = x - z1x_;
      z1x_ = z1x_ + dt * (z2x_ + u_app + 2.0 * p.wo_x * e);
      z2x_ = z2x_ + dt * (p.wo_x * p.wo_x * e);
    }

    // --- lateral / heading
    const double vs = std::abs(vb_ff_);
    const bool run = vs >= p.v_min_sched || (!low_speed_ && vs >= p.v_min_sched - p.v_sched_hyst);
    const double yd = vb_ff_ * std::sin(in.yaw);
    double b0 = 1.0, w_unsat = 0.0;
    if (run) {
      b0 = std::max(vs, p.v_min_sched);
      if (have_l_ == RESET) {z1l_ = yd; z2l_ = 0.0;}
      if (have_l_ == HOLD || (in.jump && have_l_ == RUN)) z1l_ = yd;
      have_l_ = RUN;
      w_unsat = (-p.wc_y * p.wc_y * in.ey - 2.0 * p.wc_y * yd - z2l_) / b0;
    } else {
      have_l_ = RESET;           // re-initialised when run mode returns
      w_unsat = -2.0 * p.wc_y * in.eyaw;
    }
    if (in.reentry) {
      const double st = p.reentry_rate_w * dt;
      w_unsat = wfb_applied_ + std::clamp(w_unsat - wfb_applied_, -st, st);
    }
    wfb_applied_ = w_unsat;
    o.w_fb = w_unsat;
    o.w = std::clamp(w_unsat, -p.w_max, p.w_max);
    o.sat_w = o.w != w_unsat;
    if (run && !in.freeze) {
      const double e = yd - z1l_;
      z1l_ = z1l_ + dt * (z2l_ + b0 * o.w + 2.0 * p.wo_y * e);
      z2l_ = z2l_ + dt * (p.wo_y * p.wo_y * e);
    }
    low_speed_ = !run;
    o.low_speed = low_speed_;
    o.z1x = z1x_; o.z2x = z2x_; o.z1l = z1l_; o.z2l = z2l_;
    return o;
  }

  double z2x() const {return z2x_;}
  double z2l() const {return z2l_;}

private:
  double z1x_ = 0.0, z2x_ = 0.0, z1l_ = 0.0, z2l_ = 0.0;
  double ux_applied_ = 0.0, wfb_applied_ = 0.0, vb_ff_ = 0.0;
  int have_x_ = RESET, have_l_ = RESET;
  bool have_ff_ = false, low_speed_ = false;
};

}  // namespace erdem_treadmill_control
