// Sliding-mode station-keeping controller (pluginlib).  The law is in smc_law.hpp; this file maps parameters and
// ControlInput / ControlOutput.  Same limits (limits.*), feed-forward input, low-speed rule and hardening as the PID; the
// shared logic parameters are declared under smc.* and must equal pid.* (test/test_smc_config.py checks the configs).
#include <pluginlib/class_list_macros.hpp>

#include "erdem_treadmill_control/controller_base.hpp"
#include "erdem_treadmill_control/smc_law.hpp"

namespace erdem_treadmill_control
{

class SmcController : public ControllerBase
{
public:
  void configure(rclcpp::Node * node, const std::string & name) override
  {
    node_ = node;
    p_ = name + ".";
    const SmcParams d;
    const std::vector<std::pair<std::string, double>> defaults = {
      {"lam_x", d.lam_x}, {"q_x", d.q_x}, {"k_x", d.k_x}, {"phi_x", d.phi_x},
      {"lam_y", d.lam_y}, {"q_w", d.q_w}, {"k_w", d.k_w}, {"phi_w", d.phi_w},
      // shared with the PID (same values as pid.*): feed-forward low-pass, low-speed mode, re-entry rates
      {"ff_filter_tau", 0.0}, {"v_min_sched", 0.25}, {"v_sched_hyst", 0.0},
      {"reentry_rate_x", 0.1}, {"reentry_rate_w", 0.3}};
    for (const auto & kv : defaults) node->declare_parameter(p_ + kv.first, kv.second);
  }

  ControlOutput compute(const ControlInput & in, double dt) override
  {
    SmcParams p;
    p.lam_x = g("lam_x"); p.q_x = g("q_x"); p.k_x = g("k_x"); p.phi_x = g("phi_x");
    p.lam_y = g("lam_y"); p.q_w = g("q_w"); p.k_w = g("k_w"); p.phi_w = g("phi_w");
    p.ff_filter_tau = g("ff_filter_tau"); p.v_min_sched = g("v_min_sched"); p.v_sched_hyst = g("v_sched_hyst");
    p.reentry_rate_x = g("reentry_rate_x"); p.reentry_rate_w = g("reentry_rate_w");
    p.v_min = node_->get_parameter("limits.v_min").as_double();
    p.v_max = node_->get_parameter("limits.v_max").as_double();
    p.w_max = node_->get_parameter("limits.w_max").as_double();
    SmcInput si;
    si.ex = in.ex; si.ey = in.ey; si.eyaw = in.eyaw; si.yaw = in.yaw; si.v_b = in.v_b;
    si.freeze = in.freeze; si.reentry = in.reentry; si.conditional = in.conditional;
    const SmcOutput s = law_.step(si, p, dt);
    ControlOutput o;
    o.v = s.v; o.w = s.w; o.ff = s.ff;
    // ControlDebug slots (README "SMC"): p_x linear part, i_x switching part, p_yaw w_eq - q_w s_l, p_y switching part of w,
    // i_y lateral surface s_l, d_x longitudinal surface s_x
    o.p_x = s.u_lin_x; o.i_x = s.u_sw_x; o.d_x = s.s_x;
    o.p_yaw = s.w_lin; o.p_y = s.w_sw; o.i_y = s.s_l;
    o.sat_v = s.sat_v; o.sat_w = s.sat_w;
    o.mode = s.low_speed ? "low_speed" : "run";
    return o;
  }

  void reset() override {law_.reset();}
  void notify_hold() override {law_.notify_hold();}

private:
  double g(const std::string & n) {return node_->get_parameter(p_ + n).as_double();}
  rclcpp::Node * node_ = nullptr;
  std::string p_;
  SmcLaw law_;
};

}  // namespace erdem_treadmill_control

PLUGINLIB_EXPORT_CLASS(erdem_treadmill_control::SmcController, erdem_treadmill_control::ControllerBase)
