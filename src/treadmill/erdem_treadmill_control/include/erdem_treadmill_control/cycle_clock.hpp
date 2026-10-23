// dt bookkeeping for control loops that run on the node clock (sim time, bag replay or system time).
#pragma once

#include <algorithm>

namespace erdem_treadmill_control
{

// One tick per loop cycle with the current node-clock time in seconds.  Returns false when the cycle has to be skipped
// (dt <= 0: two callbacks at the same clock instant, or the clock stepped backwards).  The last-time value is ALWAYS
// updated, so after a backward step the very next cycle runs normally instead of waiting for the clock to catch up.
class CycleClock
{
public:
  bool tick(double now, double & dt, double nominal_dt = 0.02, double max_dt = 0.2)
  {
    const bool first = !have_;
    const double raw = now - last_;
    last_ = now;
    have_ = true;
    if (first) {
      dt = nominal_dt;
      return true;
    }
    if (raw <= 0.0) {
      dt = 0.0;
      return false;
    }
    dt = std::min(raw, max_dt);       // a long gap (outage, forward jump) counts as at most max_dt of integration
    return true;
  }
  void reset() {have_ = false;}       // forget the history (clock jump): the next tick returns the nominal dt

private:
  double last_ = 0.0;
  bool have_ = false;
};

// Acceleration limiter of the supervisor: move `out` toward `target` by at most a_max * dt; nothing moves when dt <= 0
// (the clamp bounds would otherwise swap for dt < 0 and drive the output the wrong way).
inline double limit_accel(double out, double target, double a_max, double dt)
{
  if (!(dt > 0.0)) return out;
  const double step = a_max * dt;
  return out + std::min(std::max(target - out, -step), step);
}

}  // namespace erdem_treadmill_control
