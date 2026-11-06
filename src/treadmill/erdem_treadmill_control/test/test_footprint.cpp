// footprint.hpp: margins of the rotated footprint (supervisor limits) and the setpoint check of ~/set_setpoint.
#include <gtest/gtest.h>

#include <cmath>

#include "erdem_treadmill_control/footprint.hpp"

using erdem_treadmill_control::BeltGeometry;
using erdem_treadmill_control::footprint_margins;
using erdem_treadmill_control::setpoint_refusal;

namespace
{
const BeltGeometry G;              // control.yaml values: belt 1.40 x 0.50 m, robot 0.508 x 0.43 m
const double XW = 0.10, YW = 0.015;
}

TEST(Footprint, MarginsAtTheNominalSetpoint)
{
  const auto m = footprint_margins(0.03, 0.0, 0.0, G);
  EXPECT_NEAR(m.front, 0.70 - 0.03 - 0.254, 1e-12);
  EXPECT_NEAR(m.rear, 0.03 - 0.254 + 0.70, 1e-12);
  EXPECT_NEAR(m.side, 0.25 - 0.215, 1e-12);
}

TEST(Footprint, YawWidensTheFootprint)
{
  const auto m0 = footprint_margins(0.0, 0.0, 0.0, G);
  const auto m = footprint_margins(0.0, 0.0, 10.0 * M_PI / 180.0, G);
  EXPECT_LT(m.side, m0.side);
  EXPECT_LT(m.front, m0.front);
  const auto mn = footprint_margins(0.0, 0.0, -10.0 * M_PI / 180.0, G);   // symmetric in yaw
  EXPECT_NEAR(mn.side, m.side, 1e-12);
}

TEST(SetpointCheck, ProtocolSetpointsAccepted)
{
  EXPECT_EQ(setpoint_refusal(0.03, 0.0, 0.0, G, XW, YW), "");      // nominal
  EXPECT_EQ(setpoint_refusal(0.08, 0.0, 0.0, G, XW, YW), "");      // x step +0.05
  EXPECT_EQ(setpoint_refusal(0.03, 0.01, 0.0, G, XW, YW), "");     // y step +0.01
}

TEST(SetpointCheck, UnsafeSetpointsRefusedWithTheReason)
{
  const auto hood = setpoint_refusal(0.45, 0.0, 0.0, G, XW, YW);   // the old limit-validation setpoint
  EXPECT_NE(hood.find("from the hood"), std::string::npos) << hood;
  EXPECT_NE(setpoint_refusal(-0.40, 0.0, 0.0, G, XW, YW).find("rear belt end"), std::string::npos);
  EXPECT_NE(setpoint_refusal(0.03, 0.025, 0.0, G, XW, YW).find("side edge"), std::string::npos);
  EXPECT_NE(setpoint_refusal(0.03, -0.025, 0.0, G, XW, YW).find("side edge"), std::string::npos);
  EXPECT_NE(setpoint_refusal(0.03, 0.0, 0.2, G, XW, YW).find("side edge"), std::string::npos);   // 11.5 deg yaw
  EXPECT_EQ(setpoint_refusal(NAN, 0.0, 0.0, G, XW, YW), "setpoint not finite");
}

TEST(SetpointCheck, BoundaryIsTheWarningMargin)
{
  const double x_max = 0.70 - 0.254 - XW, y_max = 0.25 - 0.215 - YW;   // 0.346 m, 0.020 m
  EXPECT_EQ(setpoint_refusal(x_max - 1e-6, 0.0, 0.0, G, XW, YW), "");
  EXPECT_NE(setpoint_refusal(x_max + 1e-6, 0.0, 0.0, G, XW, YW), "");
  EXPECT_EQ(setpoint_refusal(-x_max + 1e-6, 0.0, 0.0, G, XW, YW), "");
  EXPECT_NE(setpoint_refusal(-x_max - 1e-6, 0.0, 0.0, G, XW, YW), "");
  EXPECT_EQ(setpoint_refusal(0.0, y_max - 1e-6, 0.0, G, XW, YW), "");
  EXPECT_NE(setpoint_refusal(0.0, y_max + 1e-6, 0.0, G, XW, YW), "");
}
