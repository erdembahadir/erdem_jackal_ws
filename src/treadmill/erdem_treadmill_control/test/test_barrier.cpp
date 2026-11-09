// Braking-distance velocity barrier (barrier.hpp): the curve, the clamp toward the hood and the rear end, no effect away
// from the edges.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <tuple>
#include <vector>

#include "erdem_treadmill_control/barrier.hpp"

using namespace erdem_treadmill_control;

TEST(Barrier, CurveBrakesBeforeDmin)
{
  BarrierParams p;
  for (double d : {0.05, 0.1, 0.2, 0.4}) {
    const double v = barrier_speed(d, p);
    EXPECT_NEAR(v * p.t_d + v * v / (2 * p.a_brake), d - p.d_min, 1e-12);
  }
  EXPECT_EQ(barrier_speed(p.d_min, p), 0.0);
  EXPECT_EQ(barrier_speed(0.0, p), 0.0);
}

TEST(Barrier, CapsSpeedTowardTheHood)
{
  BeltGeometry g;
  BarrierParams p;
  const double x = g.front_obstacle_x - 0.5 * g.robot_length - 0.10;   // footprint 10 cm from the hood
  const auto r = barrier_clamp(1.0, x, 0.0, 0.0, 0.278, g, p);
  EXPECT_EQ(r.side, 1);
  EXPECT_NEAR(r.v - 0.278, barrier_speed(0.10, p), 1e-12);             // lab-frame speed toward the hood = v_allow
}

TEST(Barrier, KeepsTheRobotOffTheRearEnd)
{
  BeltGeometry g;
  BarrierParams p;
  const double x = g.rear_edge_x + 0.5 * g.robot_length + 0.10;        // 10 cm from the rear end
  const auto r = barrier_clamp(0.0, x, 0.0, 0.0, 0.278, g, p);         // wheels stopped on a running belt
  EXPECT_EQ(r.side, -1);
  EXPECT_NEAR(0.278 - r.v, barrier_speed(0.10, p), 1e-12);             // lab-frame speed toward the rear = v_allow
}

TEST(Barrier, NoEffectNearTheSetpoint)
{
  BeltGeometry g;
  BarrierParams p;
  for (double v : {0.0, 0.278, 0.5, 0.7}) {                            // x0 0.03: 0.416 m to the hood, 0.476 m to the rear
    const auto r = barrier_clamp(v, 0.03, 0.0, 0.0, 0.278, g, p);
    EXPECT_EQ(r.side, 0) << v;
    EXPECT_EQ(r.v, v);
  }
}

TEST(Barrier, Disabled)
{
  BeltGeometry g;
  BarrierParams p;
  p.enabled = false;
  EXPECT_EQ(barrier_clamp(5.0, 0.4, 0.0, 0.0, 0.278, g, p).v, 5.0);
}

// ------------------------------------------------------------------------------------------------- lateral barrier
namespace
{
double side_margin(double y, double yaw, const BeltGeometry & g)
{
  return g.side_edge_y - (std::abs(y) + 0.5 * g.robot_length * std::abs(std::sin(yaw)) + 0.5 * g.robot_width * std::abs(std::cos(yaw)));
}
}  // namespace

TEST(LateralBarrier, SmallCommandNearTheCentreUnchanged)
{
  BeltGeometry g;
  LateralBarrierParams p;
  for (double w : {-0.05, 0.0, 0.05}) {
    LateralState st;
    const auto r = lateral_barrier(w, st, 0.0, 0.0, 0.278, 0.5, g, p);
    EXPECT_FALSE(r.active) << w;
    EXPECT_EQ(r.w, w);
  }
}

TEST(LateralBarrier, FullRateTurnBeyondRecoveryTurnsAwayAsFarAsPossible)
{
  // already 4.6 deg and turning at w_max with the pipeline full of w_max: no command keeps d_min any more (a running barrier
  // acts long before this, see the closed-loop tests); the barrier then takes the w with the largest predicted margin
  BeltGeometry g;
  LateralBarrierParams p;
  LateralState st;
  for (int k = 0; k < 40; ++k) st.push(0.5, p);
  const auto r = lateral_barrier(0.5, st, 0.0, 0.08, 0.278, 0.5, g, p);
  EXPECT_TRUE(r.active);
  EXPECT_LT(r.margin, p.d_min);
  EXPECT_DOUBLE_EQ(r.w, -0.5);
  EXPECT_GT(r.margin, lateral_min_margin(0.5, st, 0.0, 0.08, 0.278, 0.5, g, p));
}

TEST(LateralBarrier, CapsAFullRateTurnFromTheCentreInTime)
{
  // from the centre: the full-rate command is accepted at first and capped while there is still a way back
  BeltGeometry g;
  LateralBarrierParams p;
  LateralState st;
  double yaw = 0.0, first_cap_yaw = -1.0;
  for (int k = 0; k < 100 && first_cap_yaw < 0; ++k) {
    const auto r = lateral_barrier(0.5, st, 0.0, yaw, 0.278, 0.5, g, p);
    if (r.active) {
      first_cap_yaw = yaw;
      EXPECT_GE(r.margin, p.d_min);
    }
    st.push(r.w, p);
    yaw += st.rate * p.dt;
  }
  EXPECT_GE(first_cap_yaw, 0.0);                           // capped at all (from the first cycles on)
  EXPECT_LT(first_cap_yaw, 0.1);
}

TEST(LateralBarrier, TurnsAwayWhenHeadingTowardANearEdge)
{
  BeltGeometry g;
  LateralBarrierParams p;
  const double y = 0.02, yaw = 0.06;                       // toward +y, corners already near the edge
  LateralState st;
  for (int k = 0; k < 20; ++k) st.push(0.3, p);              // turning toward the edge for a while
  const auto r = lateral_barrier(0.3, st, y, yaw, 0.417, 0.5, g, p);
  EXPECT_TRUE(r.active);
  EXPECT_LT(r.w, 0.0);                                     // overrides: turn away
}

// closed loop: forced w command every 20 ms through the barrier; the robot follows the output w after T_d with the
// platform's angular acceleration (the predictor's own model), y_dot = v sin(yaw); the footprint must stay >= d_min
class LateralClosedLoop : public ::testing::TestWithParam<std::tuple<double, double, double, double>> {};

TEST_P(LateralClosedLoop, ForcedTurnStaysOffTheSideEdge)
{
  // plant: output w acts after 0.10 s (sysid upper), yaw rate through a first-order lag tau (sysid 0.08-0.125 s), at most
  // 4 rad/s^2, times a yaw gain (robot 0.9, sim 1.22); the supervisor's barrier runs with its own (more conservative) model
  BeltGeometry g;
  LateralBarrierParams p;
  const auto [w_forced, v, gain, tau] = GetParam();
  const double dt = 0.02;
  const int nd = 5;
  std::vector<double> pipe(nd, 0.0);
  LateralState st;
  double y = 0.0, yaw = 0.0, rate = 0.0, worst = 1.0;
  for (int k = 0; k < 500; ++k) {                          // 10 s
    const auto r = lateral_barrier(w_forced, st, y, yaw, v, 0.5, g, p);
    st.push(r.w, p);
    pipe.push_back(r.w);
    const double target = pipe.front();
    pipe.erase(pipe.begin());
    rate += std::clamp((target - rate) * dt / (tau + dt), -4.0 * dt, 4.0 * dt);
    y += v * std::sin(yaw) * dt;
    yaw += gain * rate * dt;
    worst = std::min(worst, side_margin(y, yaw, g));
  }
  EXPECT_GE(worst, p.d_min - 1e-3) << "w " << w_forced << " v " << v << " gain " << gain << " tau " << tau;
}

INSTANTIATE_TEST_SUITE_P(ForcedW, LateralClosedLoop, ::testing::Combine(::testing::Values(0.5, -0.5),
  ::testing::Values(1.0 / 3.6, 1.5 / 3.6), ::testing::Values(0.9, 1.22), ::testing::Values(0.08, 0.125)));
