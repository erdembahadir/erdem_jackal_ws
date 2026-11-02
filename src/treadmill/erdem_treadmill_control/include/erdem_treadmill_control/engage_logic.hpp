// Engage gate of the controller: engage is refused unless the robot's e-stop is known to be off, the estimate is valid and the
// robot is inside the safe zone.  EstopGate: what the controller does each engaged cycle with the robot's e-stop.
#pragma once

#include <cmath>
#include <cstdio>
#include <string>

namespace erdem_treadmill_control
{

struct EngageInput
{
  bool estimate_valid = false;   // fresh (< max age) and flagged valid
  bool estop_known = true;       // false: the e-stop topic is monitored but no message has arrived yet
  bool estop_active = false;     // robot e-stop (platform/emergency_stop): twist_mux locked, motors off
  double ex = 0.0, ey = 0.0, eyaw = 0.0;   // pose minus setpoint [m, m, rad]
  std::string supervisor;        // "", "normal", "hold", "estop", "monitor", "fault_walk|ramp|stopped|teleop"
};

struct EngageLimits
{
  double max_ex = 0.15, max_ey = 0.08, max_eyaw = 0.35;
};

// empty string = engage allowed, otherwise the reason it is refused
inline std::string engage_refusal(const EngageInput & in, const EngageLimits & lim)
{
  char buf[160];
  if (!in.estop_known) return "robot e-stop state unknown (no message on platform/emergency_stop yet)";
  if (in.estop_active) return "robot e-stop is active (platform/emergency_stop is true): release it, then engage again";
  if (!in.estimate_valid) return "estimate not valid";
  if (in.supervisor == "estop") return "supervisor estop active (reset it first)";
  if (in.supervisor.rfind("fault", 0) == 0) return "supervisor fault (" + in.supervisor + ", reset it first)";
  if (in.supervisor == "hold") return "supervisor in hold";
  if (std::abs(in.ex) > lim.max_ex) {
    std::snprintf(buf, sizeof buf, "outside the safe zone: x error %+.3f m (limit %.2f m)", in.ex, lim.max_ex);
    return buf;
  }
  if (std::abs(in.ey) > lim.max_ey) {
    std::snprintf(buf, sizeof buf, "outside the safe zone: y error %+.3f m (limit %.2f m)", in.ey, lim.max_ey);
    return buf;
  }
  if (std::abs(in.eyaw) > lim.max_eyaw) {
    std::snprintf(buf, sizeof buf, "outside the safe zone: yaw error %+.1f deg (limit %.0f deg)",
      in.eyaw * 180.0 / M_PI, lim.max_eyaw * 180.0 / M_PI);
    return buf;
  }
  return "";
}

enum class EstopAction
{
  RUN,        // normal control cycle
  HOLD_ZERO,  // e-stop active: integrators frozen, command zero
  RESTART     // first cycle after the release: integrators reset, bumpless re-entry, then a normal cycle
};

class EstopGate
{
public:
  EstopAction update(bool estop_active)
  {
    if (estop_active) {
      held_ = true;
      return EstopAction::HOLD_ZERO;
    }
    if (held_) {
      held_ = false;
      return EstopAction::RESTART;
    }
    return EstopAction::RUN;
  }

private:
  bool held_ = false;
};

}  // namespace erdem_treadmill_control
