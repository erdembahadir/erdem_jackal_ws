// FF_ONLY and PID station-keeping controllers (derivation: README.md of this package).
#include <algorithm>
#include <cmath>

#include <pluginlib/class_list_macros.hpp>

#include "erdem_treadmill_control/controller_base.hpp"
#include "erdem_treadmill_control/pid_law.hpp"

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
      {"d_mode", 0.0},              // D term: 0 = on the error (finite difference, d_filter_tau); 1 = on the measurement
      {"d_N", 3.0},                 //   (v_wheel cos(yaw) - v_b, low-pass tau = (kd_x / kp_x) / d_N); pid_law.hpp
      {"reentry_rate_x", 0.1}, {"reentry_rate_w", 0.3},                  // [m/s^2], [rad/s^2] while re-entering
      {"ff_filter_tau", 0.0},       // [s] first-order low-pass of the belt-speed feed-forward (0 = off)
      {"v_sched_hyst", 0.0}};       // [m/s] run mode is left only below v_min_sched - v_sched_hyst
    for (const auto & d : defaults) node->declare_parameter(p_ + d.first, d.second);
  }

  void reset() override {law_.reset();}

  void notify_hold() override {law_.notify_hold();}

  ControlOutput compute(const ControlInput & in, double dt) override
  {
    PidParams p;
    p.kp_x = g("kp_x"); p.ki_x = g("ki_x"); p.kd_x = g("kd_x"); p.kt_x = g("kt_x");
    p.wn = g("wn"); p.zeta = g("zeta"); p.v_min_sched = g("v_min_sched"); p.v_sched_hyst = g("v_sched_hyst");
    p.ki_y = g("ki_y"); p.kt_y = g("kt_y"); p.d_filter_tau = g("d_filter_tau"); p.d_mode = g("d_mode"); p.d_N = g("d_N");
    p.reentry_rate_x = g("reentry_rate_x"); p.reentry_rate_w = g("reentry_rate_w"); p.ff_filter_tau = g("ff_filter_tau");
    p.v_min = param(node_, "limits.v_min"); p.v_max = param(node_, "limits.v_max"); p.w_max = param(node_, "limits.w_max");
    PidInput li;
    li.ex = in.ex; li.ey = in.ey; li.eyaw = in.eyaw; li.yaw = in.yaw; li.v_b = in.v_b; li.v_wheel = in.v_wheel;
    li.freeze = in.freeze; li.reentry = in.reentry; li.conditional = in.conditional;
    const PidOutput r = law_.step(li, p, dt);
    ControlOutput o;
    o.v = r.v; o.w = r.w; o.ff = r.ff; o.p_x = r.p_x; o.i_x = r.i_x; o.d_x = r.d_x;
    o.p_yaw = r.p_yaw; o.p_y = r.p_y; o.i_y = r.i_y; o.sat_v = r.sat_v; o.sat_w = r.sat_w;
    o.mode = r.low_speed ? "low_speed" : "run";
    return o;
  }

private:
  double g(const std::string & n) {return param(node_, p_ + n);}
  rclcpp::Node * node_ = nullptr;
  std::string p_;
  PidLaw law_;
};

}  // namespace erdem_treadmill_control

PLUGINLIB_EXPORT_CLASS(erdem_treadmill_control::FeedforwardController, erdem_treadmill_control::ControllerBase)
PLUGINLIB_EXPORT_CLASS(erdem_treadmill_control::PidController, erdem_treadmill_control::ControllerBase)
