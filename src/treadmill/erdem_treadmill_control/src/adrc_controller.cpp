// Linear ADRC station-keeping controller (pluginlib).  The law is in adrc_law.hpp; this file maps parameters and
// ControlInput / ControlOutput.  Same limits (limits.*), feed-forward input, low-speed rule and hardening as the PID; the
// shared logic parameters are declared under adrc.* and must equal pid.* (test/test_smc_config.py checks the configs).
#include <pluginlib/class_list_macros.hpp>

#include "erdem_treadmill_control/adrc_law.hpp"
#include "erdem_treadmill_control/controller_base.hpp"

namespace erdem_treadmill_control
{

class AdrcController : public ControllerBase
{
public:
  void configure(rclcpp::Node * node, const std::string & name) override
  {
    node_ = node;
    p_ = name + ".";
    const AdrcParams d;
    const std::vector<std::pair<std::string, double>> defaults = {
      {"wc_x", d.wc_x}, {"wo_x", d.wo_x}, {"wc_y", d.wc_y}, {"wo_y", d.wo_y}, {"use_ff", d.use_ff},
      // shared with the PID (same values as pid.*): feed-forward low-pass, low-speed mode, re-entry rates
      {"ff_filter_tau", 0.0}, {"v_min_sched", 0.25}, {"v_sched_hyst", 0.0},
      {"reentry_rate_x", 0.1}, {"reentry_rate_w", 0.3}};
    for (const auto & kv : defaults) node->declare_parameter(p_ + kv.first, kv.second);
  }

  ControlOutput compute(const ControlInput & in, double dt) override
  {
    AdrcParams p;
    p.wc_x = g("wc_x"); p.wo_x = g("wo_x"); p.wc_y = g("wc_y"); p.wo_y = g("wo_y"); p.use_ff = g("use_ff");
    p.ff_filter_tau = g("ff_filter_tau"); p.v_min_sched = g("v_min_sched"); p.v_sched_hyst = g("v_sched_hyst");
    p.reentry_rate_x = g("reentry_rate_x"); p.reentry_rate_w = g("reentry_rate_w");
    p.v_min = node_->get_parameter("limits.v_min").as_double();
    p.v_max = node_->get_parameter("limits.v_max").as_double();
    p.w_max = node_->get_parameter("limits.w_max").as_double();
    AdrcInput ai;
    ai.ex = in.ex; ai.ey = in.ey; ai.eyaw = in.eyaw; ai.yaw = in.yaw; ai.v_b = in.v_b; ai.sp_x = in.sp_x;
    ai.freeze = in.freeze; ai.reentry = in.reentry; ai.jump = in.jump;
    const AdrcOutput s = law_.step(ai, p, dt);
    ControlOutput o;
    o.v = s.v; o.w = s.w; o.ff = s.ff;
    // ControlDebug slots (README "ADRC"): p_x u_x (feedback after re-entry), i_x longitudinal disturbance estimate z2x,
    // d_x z1x - sp_x (the ESO's estimate of ex), p_yaw lateral feedback w before the limit, i_y lateral disturbance
    // estimate z2l, p_y z1l (the ESO's estimate of y')
    o.p_x = s.u_x; o.i_x = s.z2x; o.d_x = s.z1x - in.sp_x;
    o.p_yaw = s.w_fb; o.i_y = s.z2l; o.p_y = s.z1l;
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
  AdrcLaw law_;
};

}  // namespace erdem_treadmill_control

PLUGINLIB_EXPORT_CLASS(erdem_treadmill_control::AdrcController, erdem_treadmill_control::ControllerBase)
