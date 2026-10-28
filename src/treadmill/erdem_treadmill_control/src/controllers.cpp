// FF_ONLY and PID station-keeping controllers (derivation: README.md of this package).
#include <algorithm>
#include <cmath>

#include <pluginlib/class_list_macros.hpp>

#include "erdem_treadmill_control/controller_base.hpp"

namespace erdem_treadmill_control
{

namespace
{
double param(rclcpp::Node * n, const std::string & name) {return n->get_parameter(name).as_double();}
double clamp(double x, double lo, double hi) {return std::min(std::max(x, lo), hi);}
}  // namespace

// ---------------------------------------------------------------------------------------------
// Baseline: wheels follow the estimated belt speed, no feedback (Unhelkar-style conveyor tracking).
class FeedforwardController : public ControllerBase
{
public:
  void configure(rclcpp::Node * node, const std::string & name) override
  {
    node_ = node;
    (void)name;
  }
  ControlOutput compute(const ControlInput & in, double) override
  {
    ControlOutput o;
    o.mode = "ff";
    o.ff = in.v_b;
    const double lo = param(node_, "limits.v_min"), hi = param(node_, "limits.v_max");
    o.v = clamp(in.v_b, lo, hi);
    o.sat_v = o.v != in.v_b;
    o.w = 0.0;
    return o;
  }
  void reset() override {}

private:
  rclcpp::Node * node_ = nullptr;
};

// ---------------------------------------------------------------------------------------------
class PidController : public ControllerBase
{
public:
  void configure(rclcpp::Node * node, const std::string & name) override
  {
    node_ = node;
    p_ = name + ".";
    const std::vector<std::pair<std::string, double>> defaults = {
      {"kp_x", 1.5}, {"ki_x", 0.5}, {"kd_x", 0.0}, {"kt_x", 5.0},       // longitudinal
      {"wn", 1.5}, {"zeta", 0.8}, {"v_min_sched", 0.25},                 // lateral / heading
      {"ki_y", 0.0}, {"kt_y", 5.0}, {"d_filter_tau", 0.2},
      {"reentry_rate_x", 0.1}, {"reentry_rate_w", 0.3},                  // [m/s^2], [rad/s^2] while re-entering
      {"ff_filter_tau", 0.0},       // [s] first-order low-pass of the belt-speed feed-forward (0 = off)
      {"v_sched_hyst", 0.0}};       // [m/s] run mode is left only below v_min_sched - v_sched_hyst
    for (const auto & d : defaults) node->declare_parameter(p_ + d.first, d.second);
  }

  void reset() override
  {
    ix_ = 0.0;
    iy_ = 0.0;
    have_prev_ = false;
    xdot_ = 0.0;
    ux_applied_ = 0.0;
    wfb_applied_ = 0.0;
    have_ff_ = false;                     // the feed-forward filter restarts at the current estimate (bumpless)
  }

  void notify_hold() override
  {
    ux_applied_ = 0.0;                    // during a hold the wheels follow v_b only: no feedback applied
    wfb_applied_ = 0.0;
    have_prev_ = false;                   // x history is stale after an outage (derivative term)
  }

  ControlOutput compute(const ControlInput & in, double dt) override
  {
    const double kp_x = g("kp_x"), ki_x = g("ki_x"), kd_x = g("kd_x"), kt_x = g("kt_x");
    const double wn = g("wn"), zeta = g("zeta"), v_min_sched = g("v_min_sched");
    const double ki_y = g("ki_y"), kt_y = g("kt_y"), tau = g("d_filter_tau");
    const double v_lo = param(node_, "limits.v_min"), v_hi = param(node_, "limits.v_max");
    const double w_max = param(node_, "limits.w_max");
    ControlOutput o;
    // belt-speed feed-forward through a first-order low-pass: the estimate's fast fluctuations are not fed to the wheels
    const double tau_ff = g("ff_filter_tau");
    if (!have_ff_ || tau_ff <= 0.0) vb_ff_ = in.v_b;
    else if (dt > 0.0) vb_ff_ += dt / (tau_ff + dt) * (in.v_b - vb_ff_);
    have_ff_ = true;
    const double vb = vb_ff_;
    o.ff = vb;

    // --- longitudinal: x' = v cos(yaw) - v_b  ->  v = (v_b + u_x) / cos(yaw), u_x = -kp x - I - kd xdot
    if (have_prev_ && dt > 1e-4) {       // filtered finite difference of x (only used when kd_x != 0)
      const double a = dt / (tau + dt);
      xdot_ += a * ((in.ex - prev_ex_) / dt - xdot_);
    }
    prev_ex_ = in.ex;
    have_prev_ = true;
    const double c = std::max(std::cos(in.yaw), 0.5);
    o.p_x = -kp_x * in.ex;
    o.d_x = -kd_x * xdot_;
    double u_x = o.p_x + o.d_x - ix_;
    if (in.reentry) {                     // bumpless re-entry: feedback term moves at a limited rate
      const double step = g("reentry_rate_x") * dt;
      u_x = ux_applied_ + clamp(u_x - ux_applied_, -step, step);
    }
    ux_applied_ = u_x;
    const double v_unsat = (vb + u_x) / c;
    o.v = clamp(v_unsat, v_lo, v_hi);
    o.sat_v = o.v != v_unsat;
    // back-calculation anti-windup: I' = ki x + kt (u_x - u_x_sat). u_x carries I with a minus sign, so when
    // the wheels saturate (u_x beyond what is achieved) I is pushed in the direction that reduces u_x.
    const double u_x_sat = o.v * c - vb;
    // integrators are frozen while the supervisor holds / the estimate is lost; conditional integration:
    // while the command is saturated only the back-calculation term acts, the error term is dropped
    if (!in.freeze) ix_ += dt * ((o.sat_v && in.conditional ? 0.0 : ki_x * in.ex) + kt_x * (u_x - u_x_sat));
    o.i_x = ix_;

    // --- lateral: y' = v sin(yaw) ~ v yaw, yaw' = w  ->  w = -2 zeta wn yaw - wn^2/v y - I_y
    const double vs = std::abs(vb);
    double w_unsat;
    // run mode above v_min_sched; once in run mode it is left only below v_min_sched - v_sched_hyst (no flapping at the threshold)
    const bool run = vs >= v_min_sched || (last_mode_ == "run" && vs >= v_min_sched - g("v_sched_hyst"));
    if (run) {
      o.mode = "run";
      o.p_yaw = -2.0 * zeta * wn * in.eyaw;
      o.p_y = -(wn * wn / vs) * in.ey;
      w_unsat = o.p_y + o.p_yaw - iy_;
    } else {
      // low-speed mode: y' = v yaw is not controllable without motion relative to the ground-fixed
      // belt, so hold x and yaw only and accept the lateral error (known PID limitation)
      o.mode = "low_speed";
      iy_ = 0.0;
      o.p_yaw = -2.0 * zeta * wn * in.eyaw;
      w_unsat = o.p_yaw;
    }
    if (in.reentry) {
      const double step = g("reentry_rate_w") * dt;
      w_unsat = wfb_applied_ + clamp(w_unsat - wfb_applied_, -step, step);
    }
    wfb_applied_ = w_unsat;
    o.w = clamp(w_unsat, -w_max, w_max);
    o.sat_w = o.w != w_unsat;
    if (o.mode == "run" && ki_y > 0.0 && !in.freeze) iy_ += dt * ((o.sat_w && in.conditional ? 0.0 : ki_y * in.ey) + kt_y * (w_unsat - o.w));
    o.i_y = iy_;
    if (o.mode != last_mode_) {           // mode change: reset the lateral integrator
      iy_ = 0.0;
      last_mode_ = o.mode;
    }
    return o;
  }

private:
  double g(const std::string & n) {return param(node_, p_ + n);}
  rclcpp::Node * node_ = nullptr;
  std::string p_;
  double ix_ = 0, iy_ = 0, prev_ex_ = 0, xdot_ = 0, ux_applied_ = 0, wfb_applied_ = 0, vb_ff_ = 0;
  bool have_prev_ = false, have_ff_ = false;
  std::string last_mode_ = "run";
};

}  // namespace erdem_treadmill_control

PLUGINLIB_EXPORT_CLASS(erdem_treadmill_control::FeedforwardController, erdem_treadmill_control::ControllerBase)
PLUGINLIB_EXPORT_CLASS(erdem_treadmill_control::PidController, erdem_treadmill_control::ControllerBase)
