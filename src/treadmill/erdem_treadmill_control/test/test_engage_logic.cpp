// Engage gate: refusal reasons and limits.
#include <gtest/gtest.h>

#include "erdem_treadmill_control/engage_logic.hpp"

using erdem_treadmill_control::EngageInput;
using erdem_treadmill_control::EngageLimits;
using erdem_treadmill_control::engage_refusal;

static EngageInput good()
{
  EngageInput in;
  in.estimate_valid = true;
  in.supervisor = "monitor";
  return in;
}

TEST(Engage, AllowedAtSetpoint)
{
  EXPECT_EQ(engage_refusal(good(), EngageLimits()), "");
}

TEST(Engage, RefusedWithoutValidEstimate)
{
  auto in = good();
  in.estimate_valid = false;
  EXPECT_EQ(engage_refusal(in, EngageLimits()), "estimate not valid");
}

TEST(Engage, RefusedInEstopOrHold)
{
  auto in = good();
  in.supervisor = "estop";
  EXPECT_NE(engage_refusal(in, EngageLimits()).find("estop"), std::string::npos);
  in.supervisor = "hold";
  EXPECT_NE(engage_refusal(in, EngageLimits()).find("hold"), std::string::npos);
}

TEST(Engage, SafeZoneLimits)
{
  EngageLimits lim;
  auto in = good();
  in.ex = 0.14; in.ey = -0.07; in.eyaw = 0.3;
  EXPECT_EQ(engage_refusal(in, lim), "");
  in.ex = -0.16;
  EXPECT_NE(engage_refusal(in, lim).find("x error"), std::string::npos);
  in.ex = 0.0; in.ey = 0.09;
  EXPECT_NE(engage_refusal(in, lim).find("y error"), std::string::npos);
  in.ey = 0.0; in.eyaw = -0.4;
  EXPECT_NE(engage_refusal(in, lim).find("yaw error"), std::string::npos);
}

TEST(Engage, InvalidEstimateReportedBeforeZone)
{
  auto in = good();
  in.estimate_valid = false;
  in.ex = 5.0;
  EXPECT_EQ(engage_refusal(in, EngageLimits()), "estimate not valid");
}
