// Safety supervisor between the controller and the robot: limits, hold-then-estop on invalid estimate or
// silent controller, lateral / longitudinal position limits. Publishes /treadmill/estop_request.
// It reads the estimate (pose, validity, feed-forward belt speed estimate), the controller output, and in fault_mode walk
// the platform gyro and the teleop inputs (never belt data).
//
// fault_mode stop (sim evaluation): a latched fault commands zero velocity (the simulated belt stops on the estop request).
// fault_mode walk (real robot, the belt cannot be stopped from the PC), a fault while engaged:
//   estimate valid (position limit, silent controller): fault_track, station keeping continues (the controller's command, or a
//     fallback law on the estimate when the controller is silent) with no time limit, until the belt is seen stopped (belt-speed
//     estimate and wheel speed below belt_stop_speed for belt_stop_time) -> fault_stopped;
//   estimate invalid: fault_walk, open loop at the last belt-speed estimate, heading held at the setpoint yaw (last valid estimate
//     yaw + gyro), fault_walk_time after the fault started, then fault_ramp to zero at fault_ramp_decel.  A valid estimate during
//     the walk / ramp returns to fault_track.
// Teleop gives way to the operator (fault_teleop, zero at the lowest priority) while it lasts; when the teleop input stops with the
// belt running, fault_track (estimate valid) or fault_walk (invalid) keeps the robot on the belt; the reset service ends any fault
// phase (docs/FAULT_BEHAVIOUR.md).
// Robot e-stop (platform_estop_topic, twist_mux locked): the output is zero in every state, and on the release it restarts from the
// current wheel speed.
#include <chrono>
#include <cmath>
#include <mutex>
#include <optional>
#include <vector>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "erdem_treadmill_control/barrier.hpp"
#include "erdem_treadmill_control/cycle_clock.hpp"
#include "erdem_treadmill_control/footprint.hpp"
#include "erdem_treadmill_msgs/msg/treadmill_estimate.hpp"

namespace msgs = erdem_treadmill_msgs;
using erdem_treadmill_control::CycleClock;
using erdem_treadmill_control::limit_accel;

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
    // fault phases (fault_track / fault_walk / fault_teleop / fault_stopped) have their own acceleration and speed limits, so
    // raising the normal-operation limits leaves the fault behaviour unchanged; < 0 = the normal limit (behaviour before 9 Nov)
    fault_a_max_ = declare_parameter("limits.fault_a_max", -1.0);
    fault_v_max_ = declare_parameter("limits.fault_v_max", -1.0);
    hold_time_ = declare_parameter("hold_time", 0.5);
    watchdog_ = declare_parameter("watchdog", 0.2);
    // geometry in the treadmill frame (origin under the belt centre, +x toward the console): the robot footprint must stay on the belt
    // and clear of the motor hood.  Limits are margins between the (yaw-rotated) footprint and these edges.
    geom_.rear_edge_x = declare_parameter("geometry.rear_edge_x", -0.70);          // [m] rear belt end
    geom_.front_obstacle_x = declare_parameter("geometry.front_obstacle_x", 0.70);  // [m] first obstacle in front: the motor hood
    geom_.side_edge_y = declare_parameter("geometry.side_edge_y", 0.25);            // [m] belt side edges at +-y
    geom_.robot_length = declare_parameter("geometry.robot_length", 0.508);         // [m] incl. fenders
    geom_.robot_width = declare_parameter("geometry.robot_width", 0.43);
    x_warn_ = declare_parameter("margins.x_warn", 0.10);                      // [m] footprint to belt end / hood
    x_estop_ = declare_parameter("margins.x_estop", 0.05);
    // speed-dependent (time-to-collision) part of the front / rear limits: the margins grow by ttc_time x the estimated ground
    // speed toward that edge (v_wheel cos(yaw) - v_b); 0 = static margins only (behaviour before 9 Nov)
    ttc_time_ = declare_parameter("margins.ttc_time", 0.0);
    // braking-distance velocity barrier (barrier.hpp), every phase while the estimate is valid
    barrier_.enabled = declare_parameter("barrier.enabled", true);
    barrier_.t_d = declare_parameter("barrier.t_d", 0.25);
    barrier_.a_brake = declare_parameter("barrier.a_brake", 1.5);
    barrier_.d_min = declare_parameter("barrier.d_min", 0.05);
    lat_.enabled = declare_parameter("barrier.lateral_enabled", true);
    lat_.d_min = declare_parameter("barrier.lateral_d_min", 0.008);
    lat_.a_w = declare_parameter("barrier.lateral_a_w", 4.0);
    lat_.t_dead = declare_parameter("barrier.lateral_t_dead", 0.12);
    lat_.tau_w = declare_parameter("barrier.lateral_tau_w", 0.15);
    // the acceleration limit uses at most this interval per step: a late command (jitter) must not allow a larger step than
    // a_max x the nominal period (the platform limits per 20 ms update: 2.0 m/s^2 x 0.02 s)
    rl_dt_max_ = declare_parameter("rate_limit_dt_max", 0.02);
    y_warn_ = declare_parameter("margins.y_warn", 0.015);                     // [m] footprint to belt side edge (3.5 cm nominal per side)
    y_estop_ = declare_parameter("margins.y_estop", 0.005);
    const double rate = declare_parameter("rate", 50.0);
    const auto mode = declare_parameter<std::string>("fault_mode", "stop");     // stop | walk
    if (mode != "stop" && mode != "walk") throw std::invalid_argument("fault_mode must be stop or walk, got '" + mode + "'");
    walk_mode_ = mode == "walk";
    fault_walk_time_ = declare_parameter("fault_walk_time", 3.0);             // [s] from the start of the fault (hold start)
    fault_ramp_decel_ = declare_parameter("fault_ramp_decel", 0.5);           // [m/s^2] ramp to zero after the walk
    heading_kp_ = declare_parameter("heading_kp", 1.0);                       // [1/s] walk: w = -kp * (yaw - setpoint yaw)
    belt_stop_speed_ = declare_parameter("belt_stop_speed", 0.05);            // [m/s] fault_track ends when |v_b_hat| and |v_wheel| stay below
    belt_stop_time_ = declare_parameter("belt_stop_time", 1.0);               // [s]   ... for this long
    sp_x_ = declare_parameter("setpoint.x", 0.03);                            // fallback law / walk heading (same as the controller's setpoint)
    sp_y_ = declare_parameter("setpoint.y", 0.0);
    sp_yaw_ = declare_parameter("setpoint.yaw", 0.0);
    fb_kp_x_ = declare_parameter("fallback.kp_x", 1.0);                       // [1/s]   fallback law (controller silent): no integrators
    fb_wn_ = declare_parameter("fallback.wn", 1.0);                           // [rad/s]
    fb_zeta_ = declare_parameter("fallback.zeta", 0.8);
    fb_v_sched_ = declare_parameter("fallback.v_min_sched", 0.15);            // [m/s]   below: heading only (y not controllable)
    const auto imu_topic = declare_parameter<std::string>("imu_topic", "");   // platform gyro (walk mode heading hold)
    const auto teleop_topics = declare_parameter<std::vector<std::string>>("teleop_topics", std::vector<std::string>{});
    const auto estop_topic = declare_parameter<std::string>("platform_estop_topic", "");   // "" = not monitored
    subscribe(topic);
    if (!estop_topic.empty()) {
      // the platform publishes it best effort: a reliable subscription would never receive it
      sub_platform_estop_ = create_subscription<std_msgs::msg::Bool>(
        estop_topic, rclcpp::SensorDataQoS(), [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          std::lock_guard<std::mutex> l(mtx_);
          if (platform_estop_ && !m->data) {   // released: the acceleration limit starts from what the wheels do now
            out_v_ = est_ok_locked(now()) ? std::min(std::max(est_.v_wheel, v_min_), v_max_) : 0.0;
            out_w_ = 0.0;
          }
          platform_estop_ = m->data;
        });
    }
    if (!imu_topic.empty()) {
      sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
          std::lock_guard<std::mutex> l(mtx_);
          gyro_z_ = m->angular_velocity.z;
          gyro_time_ = now();
          have_gyro_ = true;
        });
    }
    // teleop (the twist_mux already lets it win): while active, any fault phase gives way (fault_teleop, zero at the lowest
    // priority).  Release = no teleop message for teleop_release_timeout (the mux timeout).  At the release, in walk mode, with
    // the belt running: fault_track (estimate valid) or fault_walk (invalid) instead of zero; belt stopped: zero as before.
    teleop_release_timeout_ = declare_parameter("teleop_release_timeout", 0.5);   // [s]
    for (const auto & tp : teleop_topics) {
      teleop_subs_.push_back(create_subscription<geometry_msgs::msg::TwistStamped>(
        tp, 10, [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr) {
          std::lock_guard<std::mutex> l(mtx_);
          teleop_last_ = now();
          if (!teleop_active_) {
            teleop_active_ = true;
            RCLCPP_WARN(get_logger(), "teleop active");
          }
          if (faulted_ && !teleop_took_over_) {
            teleop_took_over_ = true;
            RCLCPP_WARN(get_logger(), "teleop during the fault phase: zero command at the lowest priority while it lasts");
          }
        }));
    }
    sub_cmd_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "/treadmill/cmd_vel_raw", 10, [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l(mtx_);
        raw_v_ = m->twist.linear.x;
        raw_w_ = m->twist.angular.z;
        cmd_time_ = now();
        have_cmd_ = true;
        last_cmd_cycle_ = cmd_time_;
        have_cmd_cycle_ = true;
        cycle_locked(cmd_time_);          // event-driven: filter and forward the command on arrival
      });
    // controller mode: while it is disengaged the supervisor only monitors the position limits (estop request) and
    // publishes no velocity; unknown (no message yet) is treated as engaged
    sub_mode_ = create_subscription<std_msgs::msg::String>(
      "/treadmill/controller/status", rclcpp::QoS(1).transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l(mtx_);
        const bool engaged = m->data == "engaged";
        if (engaged == engaged_) return;
        engaged_ = engaged;
        if (state_ != State::ESTOP) {
          state_ = State::WAITING;           // (re)start: nothing is published until estimate and command are there
          hold_start_.reset();
          have_cmd_ = false;
        }
        if (engaged) from_monitor_ = true;   // first output starts from the current wheel speed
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
    // node clock (sim time / bag replay / system time), not the wall clock.  No steady-time watchdog: a frozen clock stops
    // this loop, the robot's own command timeout (platform velocity controller) is the backstop.
    // The timer is only the watchdog: commands are handled on arrival, the timer runs the same cycle (hold / estop logic,
    // held output) when nothing was published for one period.
    period_ = 1.0 / rate;
    timer_ = create_timer(std::chrono::duration<double>(period_), [this]() {watchdog();});
    rcl_jump_threshold_t th;
    th.on_clock_change = true;
    th.min_forward.nanoseconds = 500000000;       // +0.5 s
    th.min_backward.nanoseconds = -500000000;     // -0.5 s
    jump_handler_ = get_clock()->create_jump_callback(
      nullptr, [this](const rcl_time_jump_t & j) {on_clock_jump(j);}, th);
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
        if (m->valid) {
          last_ff_ = m->belt_speed;
          gyro_bias_ = m->gyro_bias;
          yaw_dr_ = m->yaw;                 // heading for the walk: last valid estimate, then gyro dead reckoning
        }
      });
  }

  void reset_locked()
  {
    if (faulted_) event("fault_reset", fault_cause_);
    state_ = State::WAITING;
    hold_start_.reset();
    have_cmd_ = false;
    faulted_ = tracking_ = teleop_took_over_ = false;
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
    // walk mode, engaged: the fault walk starts at the hold start (estimate / controller fault) or now (limit)
    faulted_ = walk_mode_ && engaged_;
    if (faulted_) {
      const rclcpp::Time t = now();
      fault_start_ = hold_start_ ? *hold_start_ : t;
      tracking_ = est_ok_locked(t);          // control still possible: keep station keeping
      stopped_since_.reset();
      teleop_took_over_ = false;
      fault_cause_ = cause;
      fault_phase_.clear();
    }
    state_ = State::ESTOP;
    event("estop", cause);
    RCLCPP_ERROR(get_logger(), "ESTOP requested [%s]: %s%s", cause.c_str(), why.c_str(),
      !faulted_ ? "" : tracking_ ? " -> FAULT TRACK (station keeping continues until the belt stops): PULL THE SAFETY KEY"
                                 : " -> FAULT WALK at the belt-speed estimate, then ramp to zero: PULL THE SAFETY KEY");
    std_msgs::msg::Bool b;
    b.data = true;
    pub_estop_->publish(b);
  }

  // Clock jump (runs on the clock thread).  Backward: the stamps of the held estimate / command and of a running hold are
  // in the future; drop them, so the supervisor holds (last feed-forward) until fresh data on the new time line arrives and
  // restarts the hold timer.  Forward: the held data is stale by its age; the hold / estop logic takes over by itself.
  void on_clock_jump(const rcl_time_jump_t & j)
  {
    const double delta = 1e-9 * static_cast<double>(j.delta.nanoseconds);
    std::lock_guard<std::mutex> l(mtx_);
    cycle_.reset();
    if (j.clock_change != RCL_ROS_TIME_NO_CHANGE) return;      // time source switched
    if (delta < 0.0) {
      RCLCPP_WARN(get_logger(), "clock jumped back by %.3f s: estimate / command / hold timer dropped", -delta);
      have_est_ = false;
      have_cmd_ = false;
      if (hold_start_) hold_start_ = now();
    } else {
      RCLCPP_WARN(get_logger(), "clock jumped forward by %.3f s: held data is stale", delta);
    }
  }

  void watchdog()
  {
    const rclcpp::Time t = now();
    std::lock_guard<std::mutex> l(mtx_);
    // commands are flowing: the last command-driven cycle is less than 1.5 periods ago.  (Not 'published within one period': the timer
    // and the controller are phase-locked, a timer tick just before the command arrives would publish the previous command and
    // the command's own cycle at the same instant would be skipped for dt = 0.)
    if (have_cmd_cycle_ && t >= last_cmd_cycle_ && (t - last_cmd_cycle_).seconds() < 1.5 * period_) return;
    cycle_locked(t);
  }

  // position limits (mtx_ held): margins of the rotated footprint to the belt edges / hood -> warning or estop request
  void check_limits_locked()
  {
    {
      // margins of the rotated footprint to the belt edges / hood (footprint.hpp, shared with the controller's setpoint check)
      const auto fm = erdem_treadmill_control::footprint_margins(est_.x, est_.y, est_.yaw, geom_);
      const double m_side = fm.side, m_front = fm.front, m_rear = fm.rear;
      const double xdot = est_.v_wheel * std::cos(est_.yaw) - est_.belt_speed;      // ground speed along x (estimate)
      const double add_f = ttc_time_ * std::max(xdot, 0.0), add_r = ttc_time_ * std::max(-xdot, 0.0);
      const std::string why = " (x " + std::to_string(est_.x) + ", y " + std::to_string(est_.y) + ", yaw " + std::to_string(est_.yaw) + ")";
      if (m_side < y_estop_) estop_locked("lateral_limit", "margin to the belt side edge " + std::to_string(m_side) + " m" + why);
      else if (m_front < x_estop_ + add_f) {
        estop_locked("longitudinal_limit", "margin to the hood " + std::to_string(m_front) + " m (limit " +
          std::to_string(x_estop_ + add_f) + " m at " + std::to_string(xdot) + " m/s)" + why);
      } else if (m_rear < x_estop_ + add_r) {
        estop_locked("longitudinal_limit", "margin to the rear belt end " + std::to_string(m_rear) + " m (limit " +
          std::to_string(x_estop_ + add_r) + " m at " + std::to_string(xdot) + " m/s)" + why);
      }
      else if (m_side < y_warn_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "margin to the belt side edge %.3f m below warning level", m_side);
      } else if (m_front < x_warn_ + add_f) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "margin to the hood %.3f m below warning level", m_front);
      } else if (m_rear < x_warn_ + add_r) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "margin to the rear belt end %.3f m below warning level", m_rear);
      }
    }
  }

  // One supervisor cycle at time t (mtx_ held): limits, state machine, acceleration limit, publish.
  void cycle_locked(const rclcpp::Time & t)
  {
    double dt;
    if (!cycle_.tick(t.seconds(), dt)) return;     // dt <= 0: same instant or the clock stepped back; last time is updated
    const bool est_ok = have_est_ && est_.valid && (t - est_time_).seconds() < 0.3;
    const bool cmd_ok = have_cmd_ && (t - cmd_time_).seconds() < watchdog_;
    double v = 0.0, w = 0.0;
    if (teleop_active_ && (t - teleop_last_).seconds() > teleop_release_timeout_) {
      teleop_active_ = false;
      teleop_release_locked(t);
    }
    if (faulted_) {                         // fault phases run whatever the controller's mode (reset ends them)
      fault_cycle_locked(t, dt);
      return;
    }
    if (!engaged_) {                        // monitor only
      if (state_ != State::ESTOP && est_ok) check_limits_locked();
      std_msgs::msg::String s;
      s.data = state_ == State::ESTOP ? "estop" : "monitor";
      pub_status_->publish(s);
      if (state_ != State::ESTOP) return;
      geometry_msgs::msg::TwistStamped z;   // estop: zero command at the lowest twist_mux priority (teleop still wins)
      z.header.stamp = t;
      z.header.frame_id = "base_link";
      pub_->publish(z);
      return;
    }
    if (state_ == State::WAITING) {
      if (est_ok && cmd_ok) {
        if (from_monitor_) {
          from_monitor_ = false;
          out_v_ = std::min(std::max(est_.v_wheel, v_min_), v_max_);   // bumpless: start from the current speed
        }
        state_ = State::NORMAL;
        std_msgs::msg::Bool b;
        b.data = false;
        pub_estop_->publish(b);
        RCLCPP_INFO(get_logger(), "supervisor active");
      } else {
        return;                           // nothing published before the loop is closed
      }
    }
    if (state_ != State::ESTOP && est_ok) check_limits_locked();
    if (faulted_) {                         // a limit fault started in this cycle
      fault_cycle_locked(t, dt);
      return;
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
          w = walk_mode_ ? heading_hold_locked(t, dt) : 0.0;
        } else {
          estop_locked("hold_timeout_" + hold_cause_, "no valid estimate / command for more than hold_time");
          if (faulted_) {
            fault_cycle_locked(t, dt);
            return;
          }
        }
      }
    }
    if (state_ == State::ESTOP) {
      v = 0.0;
      w = 0.0;
    }
    v = std::min(std::max(v, v_min_), v_max_);
    w = std::min(std::max(w, -w_max_), w_max_);
    out_v_ = limit_accel(out_v_, v, a_max_, std::min(dt, rl_dt_max_));   // acceleration limit (no movement when dt <= 0)
    if (est_ok) out_v_ = barrier_locked(out_v_);
    lat_t_ = t.seconds();
    out_w_ = est_ok ? lateral_locked(w) : w;
    if (platform_estop_) out_v_ = out_w_ = 0.0;
    if (!est_ok) lat_state_.push(out_w_, lat_, t.seconds());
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

  // belt running, as far as the supervisor can tell (mtx_ held): the belt-speed estimate when the estimate is valid; otherwise
  // the wheel speed (a robot driven by the joystick on a stopped belt with a valid estimate is not "running")
  bool belt_running_locked(const rclcpp::Time & t) const
  {
    if (est_ok_locked(t)) return std::abs(est_.belt_speed) > belt_stop_speed_;
    if (have_est_ && (t - est_time_).seconds() < 0.3) return std::abs(est_.v_wheel) > belt_stop_speed_;
    return true;                            // nothing fresh at all: assume the belt may run
  }

  // the teleop input stopped (mtx_ held).  Belt running: keep the robot on it, fault_track (estimate valid, station keeping on
  // the controller's command or the fallback law) or fault_walk (invalid), alarm, latched until the belt is seen stopped or
  // reset.  Belt stopped: as before (in a fault: fault_teleop, zero; otherwise nothing).
  void teleop_release_locked(const rclcpp::Time & t)
  {
    if (!walk_mode_) return;
    const bool running = belt_running_locked(t);
    const bool est_ok = est_ok_locked(t);
    RCLCPP_WARN(get_logger(), "teleop released: belt %s, estimate %s", running ? "running" : "stopped", est_ok ? "valid" : "invalid");
    if (!running) return;
    if (!faulted_) {
      faulted_ = true;
      fault_cause_ = "teleop_release";
      fault_phase_.clear();
      if (state_ != State::ESTOP) {
        state_ = State::ESTOP;
        event("estop", fault_cause_);
        std_msgs::msg::Bool b;
        b.data = true;
        pub_estop_->publish(b);
      }
    }
    teleop_took_over_ = false;
    fault_start_ = t;
    tracking_ = est_ok;
    stopped_since_.reset();
    if (fault_phase_ == "fault_stopped" || fault_phase_ == "fault_teleop") fault_phase_.clear();
    out_v_ = std::min(std::max(est_.v_wheel, v_min_), v_max_);   // continue from the current wheel speed (joystick)
    RCLCPP_ERROR(get_logger(), "TELEOP RELEASED ON A RUNNING BELT -> %s: PULL THE SAFETY KEY",
      tracking_ ? "FAULT TRACK (station keeping continues until the belt stops)" : "FAULT WALK at the belt-speed estimate");
  }

  bool est_ok_locked(const rclcpp::Time & t) const
  {
    return have_est_ && est_.valid && (t - est_time_).seconds() < 0.3;
  }

  static double wrap(double a) {return std::remainder(a, 2.0 * M_PI);}

  double clamp_w(double w) const {return std::min(std::max(w, -w_max_), w_max_);}
  double fault_a() const {return fault_a_max_ >= 0.0 ? fault_a_max_ : a_max_;}
  // braking-distance barrier on the output (mtx_ held, estimate valid); an event when it starts / stops capping
  double barrier_locked(double v)
  {
    const auto b = erdem_treadmill_control::barrier_clamp(v, est_.x, est_.y, est_.yaw, est_.belt_speed, geom_, barrier_);
    if (b.side != barrier_side_) {
      if (b.side != 0) {
        event("barrier", b.side > 0 ? "hood" : "rear_end");
        RCLCPP_WARN(get_logger(), "barrier: speed toward the %s capped (%.3f -> %.3f m/s, x %.3f)", b.side > 0 ? "hood" : "rear end",
          v, b.v, est_.x);
      }
      barrier_side_ = b.side;
    }
    return b.v;
  }
  // lateral barrier on w (mtx_ held, estimate valid; out_v_ already final, never changed here)
  double lateral_locked(double w)
  {
    // lat_t_: the time of the current cycle (set by the caller)
    const auto b = erdem_treadmill_control::lateral_barrier(w, lat_state_, est_.y, est_.yaw, out_v_, w_max_, geom_, lat_);
    if (b.active != lat_active_) {
      if (b.active) {
        event("barrier", est_.y >= 0.0 ? "side_left" : "side_right");
        RCLCPP_WARN(get_logger(), "lateral barrier: w %.3f -> %.3f rad/s (y %.3f, yaw %.3f, predicted margin %.4f m)", w, b.w, est_.y,
          est_.yaw, b.margin);
      }
      lat_active_ = b.active;
    }
    const double out = std::clamp(b.w, -w_max_, w_max_);
    lat_state_.push(out, lat_, lat_t_);       // this output joins the pipeline (also when unchanged)
    return out;
  }
  double fault_v() const {return fault_v_max_ >= 0.0 ? std::min(fault_v_max_, v_max_) : v_max_;}

  // heading hold toward the setpoint yaw (mtx_ held): heading = last valid estimate yaw, propagated with the bias-corrected gyro
  // while the estimate is invalid.  No fresh gyro and no valid estimate: w = 0.
  double heading_hold_locked(const rclcpp::Time & t, double dt)
  {
    if (!est_ok_locked(t)) {
      if (!have_gyro_ || (t - gyro_time_).seconds() > 0.2) return 0.0;
      yaw_dr_ += (gyro_z_ - gyro_bias_) * dt;
    }
    return clamp_w(-heading_kp_ * wrap(yaw_dr_ - sp_yaw_));
  }

  // fallback station keeping on the estimate when the controller is silent (mtx_ held): feed-forward + P on x, heading / lateral
  // state feedback toward y = setpoint y, yaw = setpoint yaw; no integrators
  void fallback_locked(double & v, double & w) const
  {
    const double ex = est_.x - sp_x_, ey = est_.y - sp_y_, eyaw = wrap(est_.yaw - sp_yaw_);
    const double vb = est_.belt_speed;
    v = (vb - fb_kp_x_ * ex) / std::max(std::cos(est_.yaw), 0.5);
    w = -2.0 * fb_zeta_ * fb_wn_ * eyaw;
    if (std::abs(vb) >= fb_v_sched_) w -= fb_wn_ * fb_wn_ / std::abs(vb) * ey;
  }

  // one fault cycle (mtx_ held): fault_track while the estimate is valid, otherwise walk / ramp; teleop ends any phase
  void fault_cycle_locked(const rclcpp::Time & t, double dt)
  {
    const bool est_ok = est_ok_locked(t);
    if (!teleop_took_over_ && fault_phase_ != "fault_stopped") {
      if (tracking_ && !est_ok) {           // control lost: open-loop walk from now
        tracking_ = false;
        fault_start_ = t;
      } else if (!tracking_ && est_ok) {    // control possible again
        tracking_ = true;
        stopped_since_.reset();
      }
    }
    const double since = (t - fault_start_).seconds();
    double v = 0.0, w = 0.0, a = fault_ramp_decel_;
    std::string phase;
    if (teleop_took_over_) {
      phase = "fault_teleop";
      a = fault_a();
    } else if (fault_phase_ == "fault_stopped") {
      phase = "fault_stopped";
      a = fault_a();
    } else if (tracking_) {
      // belt seen stopped (the key / console stopped it): end of the fault
      const bool still = std::abs(est_.belt_speed) < belt_stop_speed_ && std::abs(est_.v_wheel) < belt_stop_speed_;
      if (!still) stopped_since_.reset();
      else if (!stopped_since_) stopped_since_ = t;
      if (stopped_since_ && (t - *stopped_since_).seconds() >= belt_stop_time_) {
        phase = "fault_stopped";
      } else {
        phase = "fault_track";
        const bool cmd_ok = have_cmd_ && (t - cmd_time_).seconds() < watchdog_;
        if (cmd_ok) {
          v = raw_v_;
          w = raw_w_;
        } else {
          fallback_locked(v, w);
        }
        v = std::min(std::max(v, v_min_), fault_v());
        w = clamp_w(w);
      }
      a = fault_a();
    } else if (since < fault_walk_time_) {
      phase = "fault_walk";
      v = std::min(std::max(last_ff_, v_min_), fault_v());
      w = heading_hold_locked(t, dt);
      a = fault_a();
    } else {
      phase = std::abs(out_v_) > 1e-3 ? "fault_ramp" : "fault_stopped";
    }
    out_v_ = limit_accel(out_v_, v, a, std::min(dt, rl_dt_max_));
    if (est_ok) out_v_ = barrier_locked(out_v_);       // fault_track / teleop / stopped / ramp with a valid estimate
    lat_t_ = t.seconds();
    out_w_ = est_ok ? lateral_locked(w) : w;
    if (platform_estop_) out_v_ = out_w_ = 0.0;
    if (!est_ok) lat_state_.push(out_w_, lat_, t.seconds());
    geometry_msgs::msg::TwistStamped o;
    o.header.stamp = t;
    o.header.frame_id = "base_link";
    o.twist.linear.x = out_v_;
    o.twist.angular.z = out_w_;
    pub_->publish(o);
    if (phase != fault_phase_) {
      fault_phase_ = phase;
      event(phase, fault_cause_);
      RCLCPP_ERROR(get_logger(), "%s [%s] %.2f s after the fault: v %.3f m/s", phase.c_str(), fault_cause_.c_str(), since, out_v_);
    }
    std_msgs::msg::String s;
    s.data = phase;
    pub_status_->publish(s);
  }

  std::string ns_;
  bool platform_estop_ = false;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_platform_estop_;
  bool walk_mode_ = false, faulted_ = false, tracking_ = false, teleop_took_over_ = false, have_gyro_ = false;
  bool teleop_active_ = false;
  rclcpp::Time teleop_last_{0, 0, RCL_ROS_TIME};
  double teleop_release_timeout_ = 0.5;
  double fault_walk_time_ = 3.0, fault_ramp_decel_ = 0.5, heading_kp_ = 1.0, belt_stop_speed_ = 0.05, belt_stop_time_ = 1.0;
  double sp_x_ = 0.03, sp_y_ = 0.0, sp_yaw_ = 0.0, fb_kp_x_ = 1.0, fb_wn_ = 1.0, fb_zeta_ = 0.8, fb_v_sched_ = 0.15;
  double gyro_z_ = 0.0, gyro_bias_ = 0.0, yaw_dr_ = 0.0;
  std::optional<rclcpp::Time> stopped_since_;
  rclcpp::Time fault_start_{0, 0, RCL_ROS_TIME}, gyro_time_{0, 0, RCL_ROS_TIME};
  std::string fault_cause_, fault_phase_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr> teleop_subs_;
  double fault_a_max_ = -1.0, fault_v_max_ = -1.0, ttc_time_ = 0.0, rl_dt_max_ = 0.02;
  erdem_treadmill_control::BarrierParams barrier_;
  erdem_treadmill_control::LateralBarrierParams lat_;
  bool lat_active_ = false;
  erdem_treadmill_control::LateralState lat_state_;
  double lat_t_ = 0.0;
  int barrier_side_ = 0;
  double v_min_, v_max_, w_max_, a_max_, hold_time_, watchdog_, y_warn_, y_estop_, x_warn_, x_estop_;
  erdem_treadmill_control::BeltGeometry geom_;
  std::mutex mtx_;
  State state_ = State::WAITING;
  msgs::msg::TreadmillEstimate est_;
  rclcpp::Time est_time_{0, 0, RCL_ROS_TIME}, cmd_time_{0, 0, RCL_ROS_TIME};
  bool have_est_ = false, have_cmd_ = false, engaged_ = true, from_monitor_ = false;
  double raw_v_ = 0, raw_w_ = 0, last_ff_ = 0, out_v_ = 0, out_w_ = 0;
  std::optional<rclcpp::Time> hold_start_;
  CycleClock cycle_;
  double period_ = 0.02;
  rclcpp::Time last_cmd_cycle_{0, 0, RCL_ROS_TIME};
  bool have_cmd_cycle_ = false;
  rclcpp::JumpHandler::SharedPtr jump_handler_;
  std::string hold_cause_;
  rclcpp::Subscription<msgs::msg::TreadmillEstimate>::SharedPtr sub_est_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr sub_cmd_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_mode_;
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
