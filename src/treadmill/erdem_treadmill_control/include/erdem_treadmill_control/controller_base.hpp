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
  double v_b = 0;                    // estimated belt speed, belt moves toward the rear [m/s]
  double v_b_var = 0;
  bool valid = true;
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
};

}  // namespace erdem_treadmill_control
