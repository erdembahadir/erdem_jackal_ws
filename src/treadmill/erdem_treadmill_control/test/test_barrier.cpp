// Braking-distance velocity barrier (barrier.hpp): the curve, the clamp toward the hood and the rear end, no effect away
// from the edges.
#include <gtest/gtest.h>

#include <cmath>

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
