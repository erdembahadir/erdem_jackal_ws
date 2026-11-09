// Interface of the station-keeping controllers (pluginlib). A controller maps the error state (estimate
// minus setpoint) and the estimated belt speed to a wheel speed v and a yaw rate w.
#pragma once

#include <string>

#include <rclcpp/rclcpp.hpp>

namespace erdem_treadmill_control
{

struct ControlInput
{
  double ex = 0, ey = 0, eyaw = 0;   // estimate - setpoint in the treadmill frame; eyaw wrapped to [-pi, pi]
  double yaw = 0;                    // absolute heading in the treadmill frame
  double sp_x = 0, sp_y = 0, sp_yaw = 0;   // the active setpoint (absolute); ex = x - sp_x
  double v_b = 0;                    // estimated belt speed, belt moves toward the rear [m/s]
  double v_wheel = 0;                // TreadmillEstimate.v_wheel, the EKF's wheel-speed input [m/s] (PID D term on the measurement)
  double v_b_var = 0;
  bool valid = true;
  bool freeze = false;               // supervisor holds / estimate was lost: integrators must not move
  bool reentry = false;              // estimate just returned or jumped: rate-limit the feedback terms
  bool jump = false;                 // the estimate jumped since the last compute (jump detection): observers re-initialise
  bool conditional = true;           // conditional integration: no error integration while the command is saturated
};

struct ControlOutput
{
  double v = 0, w = 0;
  double ff = 0, p_x = 0, i_x = 0, d_x = 0, p_yaw = 0, p_y = 0, i_y = 0;
  bool sat_v = false, sat_w = false;
  std::string mode = "run";
};

class ControllerBase
{
public:
  virtual ~ControllerBase() = default;
  // declare parameters under "<name>." on the node; they are read again every cycle, so they can be
  // changed at runtime with `ros2 param set`
  virtual void configure(rclcpp::Node * node, const std::string & name) = 0;
  virtual ControlOutput compute(const ControlInput & in, double dt) = 0;
  virtual void reset() = 0;
  // called every cycle in which no feedback command is applied (estimate invalid, supervisor holding):
  // the applied feedback term is zero (wheels follow the held feed-forward), so re-entry starts from zero
  virtual void notify_hold() {}
};

}  // namespace erdem_treadmill_control
