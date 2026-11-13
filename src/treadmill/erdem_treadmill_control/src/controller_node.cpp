// Station-keeping controller node: estimate -> (v, w) through a pluginlib controller, 50 Hz.
// Output goes to the safety supervisor (/treadmill/cmd_vel_raw), not to the robot.
#include <deque>
#include <chrono>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <cmath>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>

#include "erdem_treadmill_control/controller_base.hpp"
#include "erdem_treadmill_control/cycle_clock.hpp"
#include "erdem_treadmill_control/engage_logic.hpp"
#include "erdem_treadmill_control/footprint.hpp"
#include "erdem_treadmill_msgs/msg/control_debug.hpp"
#include "erdem_treadmill_msgs/msg/treadmill_estimate.hpp"
#include "erdem_treadmill_msgs/srv/set_controller.hpp"
#include "erdem_treadmill_msgs/srv/set_setpoint.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

using erdem_treadmill_control::ControlInput;
using erdem_treadmill_control::ControllerBase;
using erdem_treadmill_control::CycleClock;
using erdem_treadmill_control::EngageInput;
using erdem_treadmill_control::EngageLimits;
using erdem_treadmill_control::EstopAction;
using erdem_treadmill_control::EstopGate;
namespace msgs = erdem_treadmill_msgs;

class ControllerNode : public rclcpp::Node
{
public:
  ControllerNode()
  : Node("controller_node"),
    loader_("erdem_treadmill_control", "erdem_treadmill_control::ControllerBase")
  {
    declare_parameter("limits.v_min", -0.2);
    declare_parameter("limits.v_max", 1.2);
    declare_parameter("limits.w_max", 1.0);
    const auto estimate_topic = declare_parameter<std::string>("estimate_topic", "/treadmill/estimate");
    const auto initial = declare_parameter<std::string>("controller", "pid");
    // delay injection (test only): the controller gets the estimate this long after it arrived; 0 = no change
    delay_s_ = 1e-3 * declare_parameter("estimate_delay_ms", 0.0);
    sp_x_ = declare_parameter("setpoint.x", 0.0);
    sp_y_ = declare_parameter("setpoint.y", 0.0);
    sp_yaw_ = declare_parameter("setpoint.yaw", 0.0);
    // belt geometry and the supervisor's warning margins (same values as safety_supervisor, test/test_geometry_config.py):
    // a setpoint whose footprint would be inside them is refused (at start-up and by ~/set_setpoint)
    geom_.rear_edge_x = declare_parameter("geometry.rear_edge_x", -0.70);
    geom_.front_obstacle_x = declare_parameter("geometry.front_obstacle_x", 0.70);
    geom_.side_edge_y = declare_parameter("geometry.side_edge_y", 0.25);
    geom_.robot_length = declare_parameter("geometry.robot_length", 0.508);
    geom_.robot_width = declare_parameter("geometry.robot_width", 0.43);
    x_warn_ = declare_parameter("margins.x_warn", 0.10);
    y_warn_ = declare_parameter("margins.y_warn", 0.015);
    {
      const auto why = erdem_treadmill_control::setpoint_refusal(sp_x_, sp_y_, sp_yaw_, geom_, x_warn_, y_warn_);
      if (!why.empty()) throw std::invalid_argument("configured setpoint " + why);
    }
    const double rate = declare_parameter("rate", 50.0);
    max_age_ = declare_parameter("max_estimate_age", 0.2);
    jump_pos_ = declare_parameter("jump_position", 0.020);          // [m]  estimate jump that triggers re-entry
    jump_yaw_ = declare_parameter("jump_yaw", M_PI / 180.0);        // [rad]
    reentry_time_ = declare_parameter("reentry_time", 0.5);         // [s]
    // hardening features, each on its own switch (ablation, Stage 3c); all true = the Stage 3b controller,
    // all false = the Stage 3 controller
    declare_parameter("hardening.freeze", true);                    // integrators frozen while the supervisor holds
    declare_parameter("hardening.conditional", true);               // no error integration while saturated
    declare_parameter("hardening.bumpless", true);                  // rate-limited feedback after outage / jump

    // engage / disengage: the controller starts disengaged (publishes no command) unless engage_on_start
    engage_lim_.max_ex = declare_parameter("engage.max_ex", 0.15);
    engage_lim_.max_ey = declare_parameter("engage.max_ey", 0.08);
    engage_lim_.max_eyaw = declare_parameter("engage.max_eyaw", 0.35);
    const bool engage_on_start = declare_parameter("engage_on_start", false);
    const auto teleop_topics = declare_parameter<std::vector<std::string>>("teleop_topics", std::vector<std::string>{});
    // robot e-stop (twist_mux lock, motors off); "" = not monitored.  Engage is refused while it is true (or never heard); it
    // going true while engaged: integrators frozen, command zero, bumpless restart on the release
    const auto estop_topic = declare_parameter<std::string>("platform_estop_topic", "");

    // controllers to load: parameter `plugins` (names), each with its class in `<name>.plugin`.  The built-in names have a
    // default class, so a config that only lists names keeps working; any other name needs `<name>.plugin`.
    const std::map<std::string, std::string> builtin = {
      {"pid", "erdem_treadmill_control::PidController"},
      {"ff_only", "erdem_treadmill_control::FeedforwardController"},
      {"smc", "erdem_treadmill_control::SmcController"},
      {"adrc", "erdem_treadmill_control::AdrcController"}};
    const auto names = declare_parameter<std::vector<std::string>>(
      "plugins", std::vector<std::string>{"pid", "ff_only", "smc", "adrc"});
    for (const auto & name : names) {
      if (plugins_.count(name)) throw std::invalid_argument("controller plugin '" + name + "' listed twice");
      const auto it = builtin.find(name);
      const auto cls = declare_parameter<std::string>(name + ".plugin", it == builtin.end() ? "" : it->second);
      if (cls.empty()) {
        throw std::invalid_argument("controller plugin '" + name + "' has no class: set " + name + ".plugin");
      }
      plugins_[name] = cls;
      auto c = loader_.createSharedInstance(cls);
      c->configure(this, name);
      controllers_[name] = c;
      RCLCPP_INFO(get_logger(), "controller plugin '%s' = %s", name.c_str(), cls.c_str());
    }
    if (!controllers_.count(initial)) {
      throw std::invalid_argument("controller '" + initial + "' is not in the plugins list");
    }
    subscribe(estimate_topic);
    sub_status_ = create_subscription<std_msgs::msg::String>(
      "/treadmill/supervisor_status", 10, [this](std_msgs::msg::String::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l(mtx_);
        sup_state_ = m->data;
      });
    if (!estop_topic.empty()) {
      estop_monitored_ = true;
      // the platform publishes it best effort: a reliable subscription would never receive it
      sub_estop_ = create_subscription<std_msgs::msg::Bool>(
        estop_topic, rclcpp::SensorDataQoS(), [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          std::lock_guard<std::mutex> l(mtx_);
          if (m->data != estop_active_) RCLCPP_WARN(get_logger(), "robot e-stop %s", m->data ? "ACTIVE" : "released");
          estop_active_ = m->data;
          estop_heard_ = true;
        });
    }
    pub_cmd_ = create_publisher<geometry_msgs::msg::TwistStamped>("/treadmill/cmd_vel_raw", 10);
    pub_mode_ = create_publisher<std_msgs::msg::String>("/treadmill/controller/status", rclcpp::QoS(1).transient_local());
    srv_engage_ = create_service<std_srvs::srv::SetBool>(
      "/treadmill/controller/engage",
      [this](
        const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
        std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
        std::lock_guard<std::mutex> l(mtx_);
        if (!req->data) {
          set_engaged_locked(false, "user");
          res->success = true;
          res->message = "disengaged";
          return;
        }
        if (engaged_) {
          res->success = true;
          res->message = "already engaged";
          return;
        }
        const std::string why = refusal_locked();
        if (!why.empty()) {
          refusal_ = "engage refused: " + why;
          publish_mode_locked();
          RCLCPP_WARN(get_logger(), "engage refused: %s", why.c_str());
          res->success = false;
          res->message = "engage refused: " + why;
          return;
        }
        set_engaged_locked(true, "");
        res->success = true;
        res->message = "engaged";
      });
    // any teleop command disengages (the twist_mux already lets teleop win; without this the controller would take
    // over again as soon as the teleop input times out)
    for (const auto & tp : teleop_topics) {
      teleop_subs_.push_back(create_subscription<geometry_msgs::msg::TwistStamped>(
        tp, 10, [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr) {
          std::lock_guard<std::mutex> l(mtx_);
          if (engaged_) set_engaged_locked(false, "teleop");
        }));
    }
    mode_timer_ = create_timer(std::chrono::milliseconds(500), [this]() {
        std::lock_guard<std::mutex> l(mtx_);
        publish_mode_locked();
      });
    {
      std::lock_guard<std::mutex> l(mtx_);
      engaged_ = engage_on_start;
      refusal_ = engage_on_start ? "" : "startup";
      publish_mode_locked();
    }
    pub_dbg_ = create_publisher<msgs::msg::ControlDebug>("/treadmill/control_debug", 10);
    srv_set_ = create_service<msgs::srv::SetController>(
      "~/set_controller",
      [this](
        const std::shared_ptr<msgs::srv::SetController::Request> req,
        std::shared_ptr<msgs::srv::SetController::Response> res) {
        res->success = select(req->name);
        res->message = res->success ? "active controller: " + active_ : "unknown controller '" + req->name + "'";
      });
    srv_sp_ = create_service<msgs::srv::SetSetpoint>(
      "~/set_setpoint",
      [this](
        const std::shared_ptr<msgs::srv::SetSetpoint::Request> req,
        std::shared_ptr<msgs::srv::SetSetpoint::Response> res) {
        std::lock_guard<std::mutex> l(mtx_);
        const auto why = erdem_treadmill_control::setpoint_refusal(req->x, req->y, req->yaw, geom_, x_warn_, y_warn_);
        if (!why.empty()) {
          res->success = false;
          res->message = why;
          RCLCPP_WARN(get_logger(), "set_setpoint (%.3f, %.3f, %.3f) %s", req->x, req->y, req->yaw, why.c_str());
          return;
        }
        // a setpoint change is a reference step: the integrators keep their state (they hold the steady residual,
        // e.g. wheel scale and belt-speed bias); controllers are reset only on engage, ~/reset, a controller change
        // and a backward clock jump
        sp_x_ = req->x; sp_y_ = req->y; sp_yaw_ = req->yaw;
        res->success = true;
        res->message = "setpoint updated";
      });
    srv_reset_ = create_service<std_srvs::srv::Trigger>(
      "~/reset",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        std::lock_guard<std::mutex> l(mtx_);
        for (auto & kv : controllers_) kv.second->reset();
        res->success = true;
      });
    // the estimate source can be switched at runtime (test-only: the evaluation points it at an oracle)
    param_cb_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & ps) {
        for (const auto & p : ps) {
          if (p.get_name() == "estimate_topic") subscribe(p.as_string());
          if (p.get_name() == "estimate_delay_ms") {
            if (p.as_double() < 0.0 || p.as_double() > 500.0) {
              rcl_interfaces::msg::SetParametersResult r;
              r.successful = false;
              r.reason = "estimate_delay_ms must be 0..500";
              return r;
            }
            std::lock_guard<std::mutex> l3(mtx_);
            delay_s_ = 1e-3 * p.as_double();
            if (delay_s_ <= 0.0) {                // back to no delay: pass on the held estimates in order
              while (!delay_q_.empty()) {apply_estimate_locked(delay_q_.front().second); delay_q_.pop_front();}
            }
            RCLCPP_WARN(get_logger(), "estimate delay injection: %.0f ms (0 = off)", p.as_double());
          }
          if (p.get_name() == "controller" && !select(p.as_string())) {
            rcl_interfaces::msg::SetParametersResult r;
            r.successful = false;
            r.reason = "unknown controller";
            return r;
          }
        }
        rcl_interfaces::msg::SetParametersResult r;
        r.successful = true;
        return r;
      });
    select(initial);
    // node clock (sim time / bag replay / system time), not the wall clock
    timer_ = create_timer(std::chrono::duration<double>(1.0 / rate), [this]() {step();});
    rcl_jump_threshold_t th;
    th.on_clock_change = true;
    th.min_forward.nanoseconds = 500000000;       // +0.5 s
    th.min_backward.nanoseconds = -500000000;     // -0.5 s
    jump_handler_ = get_clock()->create_jump_callback(
      nullptr, [this](const rcl_time_jump_t & j) {on_clock_jump(j);}, th);
    RCLCPP_INFO(get_logger(), "controller_node: %s, input %s, setpoint (%.3f, %.3f, %.3f)", active_.c_str(),
      topic_.c_str(), sp_x_, sp_y_, sp_yaw_);
  }

private:
  void subscribe(const std::string & topic)
  {
    std::lock_guard<std::mutex> l(mtx_);
    topic_ = topic;
    have_est_ = false;
    sub_ = create_subscription<msgs::msg::TreadmillEstimate>(
      topic, 10, [this](msgs::msg::TreadmillEstimate::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l2(mtx_);
        if (delay_s_ <= 0.0) {
          apply_estimate_locked(*m);          // default: no delay, exactly as before
        } else {
          delay_q_.emplace_back(now(), *m);   // delay injection: released by release_delayed_locked() in step()
        }
      });
  }

  // mtx_ held.  An estimate that jumps between consecutive messages (lidar correction after an outage) is not
  // applied at once: the feedback is rate-limited for reentry_time
  void apply_estimate_locked(const msgs::msg::TreadmillEstimate & m)
  {
    if (have_est_ && m.valid && est_.valid) {
      const double dyaw = std::remainder(m.yaw - est_.yaw, 2 * M_PI);
      if (std::hypot(m.x - est_.x, m.y - est_.y) > jump_pos_ || std::abs(dyaw) > jump_yaw_) {
        jump_count_++;
        reentry_until_ = now() + rclcpp::Duration::from_seconds(reentry_time_);
        RCLCPP_INFO(get_logger(), "estimate jump %.1f mm / %.2f deg: rate-limiting feedback for %.1f s",
          1e3 * std::hypot(m.x - est_.x, m.y - est_.y), std::abs(dyaw) * 180.0 / M_PI, reentry_time_);
      }
    }
    est_ = m;
    est_time_ = now();      // freshness is judged at the time the controller gets it (the injected delay is not an age)
    have_est_ = true;
  }

  // mtx_ held.  Delay injection (test, estimate_delay_ms > 0): estimates reach the controller delay_s_ after they arrived
  // (resolution = the 20 ms control cycle).  The supervisor and the recorder see the undelayed estimate.
  void release_delayed_locked()
  {
    const rclcpp::Time t = now();
    while (!delay_q_.empty() && (t - delay_q_.front().first).seconds() >= delay_s_) {
      apply_estimate_locked(delay_q_.front().second);
      delay_q_.pop_front();
    }
  }

  // mtx_ held
  std::string refusal_locked()
  {
    const bool fresh = have_est_ && (now() - est_time_).seconds() < max_age_;
    EngageInput in;
    in.estimate_valid = fresh && est_.valid;
    in.ex = est_.x - sp_x_;
    in.ey = est_.y - sp_y_;
    in.eyaw = std::remainder(est_.yaw - sp_yaw_, 2 * M_PI);
    in.supervisor = sup_state_;
    in.estop_known = !estop_monitored_ || estop_heard_;
    in.estop_active = estop_active_;
    return erdem_treadmill_control::engage_refusal(in, engage_lim_);
  }

  // mtx_ held.  Engage: integrators reset and the first cycles go through the bumpless re-entry (rate-limited feedback).
  void set_engaged_locked(bool on, const std::string & reason)
  {
    if (on == engaged_) return;
    engaged_ = on;
    refusal_ = on ? "" : reason;
    if (on) {
      for (auto & kv : controllers_) kv.second->reset();
      was_hold_ = true;
      RCLCPP_INFO(get_logger(), "engaged");
    } else {
      RCLCPP_WARN(get_logger(), "disengaged (%s)", reason.c_str());
    }
    publish_mode_locked();
  }

  void publish_mode_locked()
  {
    std_msgs::msg::String s;
    s.data = engaged_ ? "engaged" : "disengaged," + refusal_;
    pub_mode_->publish(s);
  }

  bool select(const std::string & name)
  {
    auto it = controllers_.find(name);
    if (it == controllers_.end()) return false;
    std::lock_guard<std::mutex> l(mtx_);
    if (name != active_) it->second->reset();       // integrators reset on controller change
    active_ = name;
    return true;
  }

  // Clock jump (runs on the clock thread).  Backward: every stamp we hold is in the future, so drop the estimate, the
  // re-entry window and the integrators and start over.  Forward: the held estimate is stale by its age anyway; treat the
  // gap as an outage (integrators frozen, bumpless re-entry on the next valid estimate).
  void on_clock_jump(const rcl_time_jump_t & j)
  {
    const double delta = 1e-9 * static_cast<double>(j.delta.nanoseconds);
    if (j.clock_change != RCL_ROS_TIME_NO_CHANGE) {      // time source switched (sim time activated / deactivated)
      std::lock_guard<std::mutex> l(mtx_);
      cycle_.reset();
      return;
    }
    std::lock_guard<std::mutex> l(mtx_);
    cycle_.reset();
    if (delta < 0.0) {
      RCLCPP_WARN(get_logger(), "clock jumped back by %.3f s: controllers reset, waiting for a fresh estimate", -delta);
      for (auto & kv : controllers_) kv.second->reset();
      have_est_ = false;
      reentry_until_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    } else {
      RCLCPP_WARN(get_logger(), "clock jumped forward by %.3f s: treated as an estimate outage", delta);
      for (auto & kv : controllers_) kv.second->notify_hold();
    }
    was_hold_ = true;
  }

  void step()
  {
    msgs::msg::TreadmillEstimate e;
    std::string active, topic;
    double sx, sy, syaw;
    bool have;
    rclcpp::Time t_est, reentry_until;
    std::string sup;
    uint32_t jumps;
    {
      std::lock_guard<std::mutex> l(mtx_);
      if (delay_s_ > 0.0) release_delayed_locked();
      e = est_; have = have_est_; t_est = est_time_;
      active = active_; topic = topic_;
      sx = sp_x_; sy = sp_y_; syaw = sp_yaw_;
      reentry_until = reentry_until_; sup = sup_state_; jumps = jump_count_;
    }
    const rclcpp::Time t = now();
    msgs::msg::ControlDebug d;
    d.header.stamp = t;
    d.controller = active;
    d.input = topic;
    double dt;
    bool run;
    {
      std::lock_guard<std::mutex> l(mtx_);
      run = cycle_.tick(t.seconds(), dt);
    }
    // dt <= 0 (same clock instant, or the clock stepped back): skip the cycle; the last time is updated by tick()
    if (!run) return;
    bool engaged, estop;
    {
      std::lock_guard<std::mutex> l(mtx_);
      engaged = engaged_;
      estop = estop_active_;
    }
    if (!engaged) {
      d.mode = "disengaged";
      d.supervisor = sup;
      pub_dbg_->publish(d);
      return;                    // no command while disengaged
    }
    const bool fresh = have && (t - t_est).seconds() < max_age_;
    d.valid = fresh && e.valid;
    // fault_track: station keeping continues normally (integrators run); other fault phases: frozen
    const bool holding = sup == "hold" || sup == "estop" || (sup.rfind("fault", 0) == 0 && sup != "fault_track");
    const bool h_freeze = get_parameter("hardening.freeze").as_bool();
    const bool h_cond = get_parameter("hardening.conditional").as_bool();
    const bool h_bumpless = get_parameter("hardening.bumpless").as_bool();
    d.supervisor = sup;
    d.jump_count = jumps;
    const EstopAction gate = estop_gate_.update(estop);
    if (gate == EstopAction::HOLD_ZERO) {
      // mux locked: the wheels cannot follow, so nothing integrates.  A zero command, not silence: silence would trip the watchdog.
      for (auto & kv : controllers_) kv.second->notify_hold();
      was_hold_ = true;
      geometry_msgs::msg::TwistStamped cmd;
      cmd.header.stamp = t;
      cmd.header.frame_id = "base_link";
      pub_cmd_->publish(cmd);
      d.mode = "platform_estop";
      d.freeze = true;
      d.ex = e.x - sx; d.ey = e.y - sy; d.eyaw = std::remainder(e.yaw - syaw, 2 * M_PI);
      d.v_b_hat = e.belt_speed;
      d.i_x = i_x_; d.i_y = i_y_;      // the frozen values, as of the last control cycle
      pub_dbg_->publish(d);
      return;
    }
    if (gate == EstopAction::RESTART) {
      std::lock_guard<std::mutex> l(mtx_);
      for (auto & kv : controllers_) kv.second->reset();
      i_x_ = i_y_ = 0.0;
      was_hold_ = true;                // rate-limited feedback from zero; the supervisor restarts from the wheel speed
      RCLCPP_WARN(get_logger(), "robot e-stop released: integrators reset, bumpless restart");
    }
    if (!d.valid) {
      d.mode = "invalid";
      for (auto & kv : controllers_) kv.second->notify_hold();
      was_hold_ = true;
      pub_dbg_->publish(d);
      return;                    // no command: the supervisor's watchdog takes over; integrators stay frozen
    }
    if (was_hold_) {              // first valid estimate after an outage
      was_hold_ = false;
      reentry_until = std::max(reentry_until, t + rclcpp::Duration::from_seconds(reentry_time_));
      std::lock_guard<std::mutex> l(mtx_);
      reentry_until_ = reentry_until;
    }
    if (holding) {
      for (auto & kv : controllers_) kv.second->notify_hold();
      was_hold_ = true;
    }
    ControlInput in;
    in.ex = e.x - sx;
    in.ey = e.y - sy;
    double dy = e.yaw - syaw;
    while (dy > M_PI) dy -= 2 * M_PI;
    while (dy < -M_PI) dy += 2 * M_PI;
    in.eyaw = dy;
    in.yaw = e.yaw;
    in.sp_x = sx; in.sp_y = sy; in.sp_yaw = syaw;
    in.v_b = e.belt_speed;
    in.v_wheel = e.v_wheel;
    in.v_b_var = e.belt_speed_variance;
    in.valid = true;
    in.freeze = holding && h_freeze;
    in.reentry = h_bumpless && t < reentry_until;
    in.jump = jumps != last_jumps_;
    last_jumps_ = jumps;
    in.conditional = h_cond;
    d.freeze = in.freeze;
    d.reentry = in.reentry;
    const auto t_c0 = std::chrono::steady_clock::now();
    const auto o = controllers_[active]->compute(in, dt);
    d.compute_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t_c0).count();
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = t;
    cmd.header.frame_id = "base_link";
    cmd.twist.linear.x = o.v;
    cmd.twist.angular.z = o.w;
    pub_cmd_->publish(cmd);
    d.mode = o.mode;
    d.ex = in.ex; d.ey = in.ey; d.eyaw = in.eyaw;
    d.v_b_hat = in.v_b; d.v_cmd = o.v; d.w_cmd = o.w;
    d.ff = o.ff; d.p_x = o.p_x; d.i_x = o.i_x; d.d_x = o.d_x;
    d.p_yaw = o.p_yaw; d.p_y = o.p_y; d.i_y = o.i_y;
    d.sat_v = o.sat_v; d.sat_w = o.sat_w;
    i_x_ = o.i_x; i_y_ = o.i_y;
    pub_dbg_->publish(d);
  }

  pluginlib::ClassLoader<ControllerBase> loader_;
  std::map<std::string, std::string> plugins_;
  std::map<std::string, std::shared_ptr<ControllerBase>> controllers_;
  std::string active_, topic_;
  double sp_x_, sp_y_, sp_yaw_, max_age_;
  erdem_treadmill_control::BeltGeometry geom_;
  double x_warn_ = 0.10, y_warn_ = 0.015;
  std::mutex mtx_;
  msgs::msg::TreadmillEstimate est_;
  rclcpp::Time est_time_{0, 0, RCL_ROS_TIME};
  bool have_est_ = false, was_hold_ = false;
  double jump_pos_, jump_yaw_, reentry_time_;
  uint32_t jump_count_ = 0;
  uint32_t last_jumps_ = 0;          // jump_count_ as of the last compute (ControlInput.jump)
  std::string sup_state_;
  rclcpp::Time reentry_until_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_status_;
  EngageLimits engage_lim_;
  bool engaged_ = false;
  bool estop_monitored_ = false, estop_heard_ = false, estop_active_ = false;
  EstopGate estop_gate_;
  double i_x_ = 0.0, i_y_ = 0.0;     // integrator values of the last control cycle
  double delay_s_ = 0.0;             // estimate_delay_ms / 1000
  std::deque<std::pair<rclcpp::Time, msgs::msg::TreadmillEstimate>> delay_q_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_estop_;
  std::string refusal_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_mode_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr srv_engage_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr> teleop_subs_;
  rclcpp::TimerBase::SharedPtr mode_timer_;
  CycleClock cycle_;
  rclcpp::JumpHandler::SharedPtr jump_handler_;
  rclcpp::Subscription<msgs::msg::TreadmillEstimate>::SharedPtr sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_cmd_;
  rclcpp::Publisher<msgs::msg::ControlDebug>::SharedPtr pub_dbg_;
  rclcpp::Service<msgs::srv::SetController>::SharedPtr srv_set_;
  rclcpp::Service<msgs::srv::SetSetpoint>::SharedPtr srv_sp_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_reset_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ControllerNode>());
  rclcpp::shutdown();
  return 0;
}
