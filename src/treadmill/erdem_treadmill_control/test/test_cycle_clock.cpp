// dt bookkeeping of the controller / supervisor loops: dt = 0, backward jump, forward jump, acceleration clamp.
#include <gtest/gtest.h>

#include "erdem_treadmill_control/cycle_clock.hpp"

using erdem_treadmill_control::CycleClock;
using erdem_treadmill_control::limit_accel;

TEST(CycleClock, FirstTickGivesNominalDt)
{
  CycleClock c;
  double dt = -1;
  EXPECT_TRUE(c.tick(100.0, dt));
  EXPECT_DOUBLE_EQ(dt, 0.02);
}

TEST(CycleClock, NormalCycles)
{
  CycleClock c;
  double dt;
  c.tick(10.0, dt);
  EXPECT_TRUE(c.tick(10.02, dt));
  EXPECT_NEAR(dt, 0.02, 1e-12);
}

TEST(CycleClock, ZeroDtIsSkippedAndNextCycleRuns)
{
  CycleClock c;
  double dt;
  c.tick(10.0, dt);
  EXPECT_FALSE(c.tick(10.0, dt));
  EXPECT_EQ(dt, 0.0);
  EXPECT_FALSE(c.tick(10.0, dt));
  EXPECT_TRUE(c.tick(10.02, dt));
  EXPECT_NEAR(dt, 0.02, 1e-12);
}

TEST(CycleClock, BackwardJumpSkipsOneCycleThenRunsAtOnce)
{
  CycleClock c;
  double dt;
  c.tick(100.0, dt);
  c.tick(100.02, dt);
  EXPECT_FALSE(c.tick(50.0, dt));                 // the clock went back by 50 s: skip
  EXPECT_TRUE(c.tick(50.02, dt));                 // the last time was updated: the next cycle runs, it does not wait for 100 s
  EXPECT_NEAR(dt, 0.02, 1e-12);
}

TEST(CycleClock, BackwardJumpWithResetStartsAtNominalDt)
{
  CycleClock c;
  double dt;
  c.tick(100.0, dt);
  c.reset();                                      // what the clock-jump callback does
  EXPECT_TRUE(c.tick(50.0, dt));
  EXPECT_DOUBLE_EQ(dt, 0.02);
}

TEST(CycleClock, ForwardJumpCountsAtMostMaxDt)
{
  CycleClock c;
  double dt;
  c.tick(10.0, dt);
  EXPECT_TRUE(c.tick(110.0, dt));
  EXPECT_DOUBLE_EQ(dt, 0.2);
  EXPECT_TRUE(c.tick(110.02, dt));
  EXPECT_NEAR(dt, 0.02, 1e-12);
}

TEST(LimitAccel, MovesTowardTargetByAtMostAMaxDt)
{
  EXPECT_DOUBLE_EQ(limit_accel(0.0, 1.0, 1.0, 0.02), 0.02);
  EXPECT_DOUBLE_EQ(limit_accel(0.5, 0.0, 1.0, 0.02), 0.48);
  EXPECT_DOUBLE_EQ(limit_accel(0.0, 0.01, 1.0, 0.02), 0.01);
}

TEST(LimitAccel, NothingMovesForZeroOrNegativeDt)
{
  EXPECT_DOUBLE_EQ(limit_accel(0.3, 1.0, 1.0, 0.0), 0.3);
  EXPECT_DOUBLE_EQ(limit_accel(0.3, 1.0, 1.0, -0.5), 0.3);     // used to move the output away from the target
  EXPECT_DOUBLE_EQ(limit_accel(0.3, 0.0, 1.0, -0.5), 0.3);
}
