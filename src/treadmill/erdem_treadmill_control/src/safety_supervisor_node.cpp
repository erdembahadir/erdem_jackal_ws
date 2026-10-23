// Safety supervisor between the controller and the robot: limits, hold-then-estop on invalid estimate or
// silent controller, lateral / longitudinal position limits. Publishes /treadmill/estop_request.
// It reads the estimate (pose, validity, feed-forward belt speed estimate) and the controller output only.
#include <chrono>
#include <mutex>
#include <optional>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "erdem_treadmill_msgs/msg/treadmill_estimate.hpp"

namespace msgs = erdem_treadmill_msgs;

class Supervisor : public rclcpp::Node
{
public:
  Supervisor() : Node("safety_supervisor")
  {
    ns_ = declare_parameter<std::string>("robot_ns", "j100_0000");
    const auto topic = declare_parameter<std::string>("estimate_topic", "/treadmill/estimate");
    v_min_ = declare_parameter("limits.v_min", -0.2);
    v_max_ = declare_parameter("limits.v_max", 1.2);
    w_max_ = declare_parameter("limits.w_max", 1.0);
    a_max_ = declare_parameter("limits.a_max", 1.0);
    hold_time_ = declare_parameter("hold_time", 0.5);
    watchdog_ = declare_parameter("watchdog", 0.2);
    y_warn_ = declare_parameter("y_warn", 0.030);
    y_estop_ = declare_parameter("y_estop", 0.040);
    x_estop_ = declare_parameter("x_estop", 0.35);
    const double rate = declare_parameter("rate", 50.0);
    subscribe(topic);
    sub_cmd_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "/treadmill/cmd_vel_raw", 10, [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l(mtx_);
        raw_v_ = m->twist.linear.x;
        raw_w_ = m->twist.angular.z;
        cmd_time_ = now();
        have_cmd_ = true;
      });
    pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/" + ns_ + "/cmd_vel", 10);
    pub_estop_ = create_publisher<std_msgs::msg::Bool>("/treadmill/estop_request", rclcpp::QoS(1).transient_local());
    pub_status_ = create_publisher<std_msgs::msg::String>("/treadmill/supervisor_status", 10);
    pub_event_ = create_publisher<std_msgs::msg::String>("/treadmill/supervisor_event", 10);
    srv_reset_ = create_service<std_srvs::srv::Trigger>(
      "~/reset_estop",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        std::lock_guard<std::mutex> l(mtx_);
        reset_locked();
        res->success = true;
        res->message = "estop released; waiting for a valid estimate and a controller command";
      });
    param_cb_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & ps) {
        for (const auto & p : ps) {
          if (p.get_name() == "estimate_topic") subscribe(p.as_string());
          else if (p.get_name() == "hold_time") hold_time_ = p.as_double();
          else if (p.get_name() == "limits.v_max") v_max_ = p.as_double();
          else if (p.get_name() == "limits.v_min") v_min_ = p.as_double();
        }
        rcl_interfaces::msg::SetParametersResult r;
        r.successful = true;
        return r;
      });
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this]() {step();});
  }

private:
  enum class State {WAITING, NORMAL, HOLD, ESTOP};

  void subscribe(const std::string & topic)
  {
    std::lock_guard<std::mutex> l(mtx_);
    sub_est_ = create_subscription<msgs::msg::TreadmillEstimate>(
      topic, 10, [this](msgs::msg::TreadmillEstimate::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l2(mtx_);
        est_ = *m;
        est_time_ = now();
        have_est_ = true;
        if (m->valid) last_ff_ = m->belt_speed;
      });
  }

  void reset_locked()
  {
    state_ = State::WAITING;
    hold_start_.reset();
    have_cmd_ = false;
    out_v_ = out_w_ = 0.0;
    std_msgs::msg::Bool b;
    b.data = false;
    pub_estop_->publish(b);
  }

  // one line per hold / estop, machine readable on /treadmill/supervisor_event: "<hold|estop|resume>,<cause>"
  void event(const std::string & kind, const std::string & cause)
  {
    std_msgs::msg::String e;
    e.data = kind + "," + cause;
    pub_event_->publish(e);
  }

  // cause of a hold: lidar_outage (estimate invalid / stale) or watchdog (estimate fine, controller silent)
  std::string hold_cause(bool est_ok) const {return est_ok ? "watchdog" : "lidar_outage";}

  void estop_locked(const std::string & cause, const std::string & why)
  {
    if (state_ == State::ESTOP) return;
    state_ = State::ESTOP;
    event("estop", cause);
    RCLCPP_ERROR(get_logger(), "ESTOP requested [%s]: %s", cause.c_str(), why.c_str());
    std_msgs::msg::Bool b;
    b.data = true;
    pub_estop_->publish(b);
  }

  void step()
  {
    const rclcpp::Time t = now();
    const double dt = last_t_ ? std::min((t - *last_t_).seconds(), 0.2) : 0.02;
    last_t_ = t;
    std::lock_guard<std::mutex> l(mtx_);
    const bool est_ok = have_est_ && est_.valid && (t - est_time_).seconds() < 0.3;
    const bool cmd_ok = have_cmd_ && (t - cmd_time_).seconds() < watchdog_;
    double v = 0.0, w = 0.0;
    if (state_ == State::WAITING) {
      if (est_ok && cmd_ok) {
        state_ = State::NORMAL;
        std_msgs::msg::Bool b;
        b.data = false;
        pub_estop_->publish(b);
        RCLCPP_INFO(get_logger(), "supervisor active");
      } else {
        return;                           // nothing published before the loop is closed
      }
    }
    if (state_ != State::ESTOP && est_ok) {
      if (std::abs(est_.y) > y_estop_) estop_locked("lateral_limit", "|y| = " + std::to_string(est_.y) + " m > limit");
      else if (std::abs(est_.x) > x_estop_) estop_locked("longitudinal_limit", "|x| = " + std::to_string(est_.x) + " m > limit");
      else if (std::abs(est_.y) > y_warn_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "lateral error %.3f m above warning level", est_.y);
      }
    }
    if (state_ != State::ESTOP) {
      if (est_ok && cmd_ok) {
        state_ = State::NORMAL;
        if (hold_start_) {
          RCLCPP_INFO(get_logger(), "resumed after %.2f s hold [%s]", (t - *hold_start_).seconds(), hold_cause_.c_str());
          event("resume", hold_cause_);
          hold_start_.reset();
        }
        v = raw_v_;
        w = raw_w_;
      } else {
        // hold the last feed-forward belt speed: zero wheel speed on a moving belt carries the robot away
        if (!hold_start_) {
          hold_start_ = t;
          hold_cause_ = hold_cause(est_ok);
          event("hold", hold_cause_);
          RCLCPP_WARN(get_logger(), "HOLD [%s]: holding v = %.3f m/s, w = 0 for up to %.2f s", hold_cause_.c_str(),
            last_ff_, hold_time_);
        }
        if ((t - *hold_start_).seconds() <= hold_time_) {
          state_ = State::HOLD;
          v = last_ff_;
          w = 0.0;
        } else {
          estop_locked("hold_timeout_" + hold_cause_, "no valid estimate / command for more than hold_time");
        }
      }
    }
    if (state_ == State::ESTOP) {
      v = 0.0;
      w = 0.0;
    }
    v = std::min(std::max(v, v_min_), v_max_);
    w = std::min(std::max(w, -w_max_), w_max_);
    const double dv = std::min(std::max(v - out_v_, -a_max_ * dt), a_max_ * dt);   // acceleration limit
    out_v_ += dv;
    out_w_ = w;
    geometry_msgs::msg::TwistStamped o;
    o.header.stamp = t;
    o.header.frame_id = "base_link";
    o.twist.linear.x = out_v_;
    o.twist.angular.z = out_w_;
    pub_->publish(o);
    std_msgs::msg::String s;
    s.data = state_ == State::NORMAL ? "normal" : state_ == State::HOLD ? "hold" : "estop";
    pub_status_->publish(s);
  }

  std::string ns_;
  double v_min_, v_max_, w_max_, a_max_, hold_time_, watchdog_, y_warn_, y_estop_, x_estop_;
  std::mutex mtx_;
  State state_ = State::WAITING;
  msgs::msg::TreadmillEstimate est_;
  rclcpp::Time est_time_{0, 0, RCL_ROS_TIME}, cmd_time_{0, 0, RCL_ROS_TIME};
  bool have_est_ = false, have_cmd_ = false;
  double raw_v_ = 0, raw_w_ = 0, last_ff_ = 0, out_v_ = 0, out_w_ = 0;
  std::optional<rclcpp::Time> hold_start_, last_t_;
  std::string hold_cause_;
  rclcpp::Subscription<msgs::msg::TreadmillEstimate>::SharedPtr sub_est_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr sub_cmd_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_estop_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_, pub_event_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_reset_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Supervisor>());
  rclcpp::shutdown();
  return 0;
}
