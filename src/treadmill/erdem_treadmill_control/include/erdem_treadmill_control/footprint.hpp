// Robot footprint on the belt: margins of the yaw-rotated rectangle to the belt ends, the motor hood and the side edges.
// One implementation for the safety supervisor's position limits and for the controller's setpoint check.
#pragma once

#include <cmath>
#include <cstdio>
#include <string>

namespace erdem_treadmill_control
{

struct BeltGeometry
{
  double rear_edge_x = -0.70;     // [m] rear belt end
  double front_obstacle_x = 0.70; // [m] first obstacle in front (motor hood)
  double side_edge_y = 0.25;      // [m] belt side edges at +-y
  double robot_length = 0.508;    // [m] incl. fenders
  double robot_width = 0.43;
};

struct FootprintMargins
{
  double front = 0, rear = 0, side = 0;   // [m] footprint to the hood, to the rear end, to the nearer side edge
};

inline FootprintMargins footprint_margins(double x, double y, double yaw, const BeltGeometry & g)
{
  const double c = std::abs(std::cos(yaw)), s = std::abs(std::sin(yaw));
  const double hl = 0.5 * g.robot_length, hw = 0.5 * g.robot_width;
  const double ex = hl * c + hw * s, ey = hl * s + hw * c;     // extent of the rotated rectangle along x and y
  FootprintMargins m;
  m.side = g.side_edge_y - (std::abs(y) + ey);
  m.front = g.front_obstacle_x - (x + ex);
  m.rear = (x - ex) - g.rear_edge_x;
  return m;
}

// empty = the setpoint is acceptable; otherwise why it is refused: the robot standing on it would be inside the
// supervisor's warning margins (x_warn to the hood / rear end, y_warn to the side edges)
inline std::string setpoint_refusal(double x, double y, double yaw, const BeltGeometry & g, double x_warn, double y_warn)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) return "setpoint not finite";
  const FootprintMargins m = footprint_margins(x, y, yaw, g);
  char buf[200];
  if (m.front < x_warn) {
    std::snprintf(buf, sizeof buf, "refused: footprint %.3f m from the hood at x %.3f m (warning margin %.3f m)", m.front, x, x_warn);
    return buf;
  }
  if (m.rear < x_warn) {
    std::snprintf(buf, sizeof buf, "refused: footprint %.3f m from the rear belt end at x %.3f m (warning margin %.3f m)",
      m.rear, x, x_warn);
    return buf;
  }
  if (m.side < y_warn) {
    std::snprintf(buf, sizeof buf, "refused: footprint %.3f m from the belt side edge at y %.3f m, yaw %.1f deg (warning margin %.3f m)",
      m.side, y, yaw * 180.0 / M_PI, y_warn);
    return buf;
  }
  return "";
}

}  // namespace erdem_treadmill_control
