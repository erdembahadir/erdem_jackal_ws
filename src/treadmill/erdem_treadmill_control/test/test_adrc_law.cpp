// AdrcLaw (adrc_law.hpp): port equivalence with the MATLAB block (treadmill_matlab simulink/blocks/sk_adrc_controller.m,
// vectors from design/adrc/adrc_vectors.m, with and without the feed-forward) and the properties the design relies on
// (design/adrc/adrc_design.md).
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "erdem_treadmill_control/adrc_law.hpp"

using erdem_treadmill_control::AdrcInput;
using erdem_treadmill_control::AdrcLaw;
using erdem_treadmill_control::AdrcOutput;
using erdem_treadmill_control::AdrcParams;

namespace
{
const double DT = 0.02;

std::vector<std::map<std::string, double>> read_csv(const std::string & path)
{
  std::ifstream f(path);
  EXPECT_TRUE(f.good()) << "cannot open " << path;
  std::string line;
  std::getline(f, line);
  std::vector<std::string> head;
  {
    std::stringstream ss(line);
    std::string c;
    while (std::getline(ss, c, ',')) head.push_back(c);
  }
  std::vector<std::map<std::string, double>> rows;
  while (std::getline(f, line)) {
    if (line.empty()) continue;
    std::stringstream ss(line);
    std::string c;
    std::map<std::string, double> r;
    for (const auto & h : head) {
      std::getline(ss, c, ',');
      r[h] = std::stod(c);
    }
    rows.push_back(r);
  }
  return rows;
}

AdrcParams vector_params()
{
  const std::string path = ADRC_VECTORS;
  std::map<std::string, double> pm;
  std::ifstream f(path.substr(0, path.size() - 4) + "_params.csv");
  std::string line;
  std::getline(f, line);
  while (std::getline(f, line)) {
    const auto k = line.find(',');
    pm[line.substr(0, k)] = std::stod(line.substr(k + 1));
  }
  AdrcParams p;
  p.wc_x = pm.at("wc_x"); p.wo_x = pm.at("wo_x"); p.wc_y = pm.at("wc_y"); p.wo_y = pm.at("wo_y");
  p.ff_filter_tau = pm.at("ff_filter_tau"); p.v_min_sched = pm.at("v_min_sched"); p.v_sched_hyst = pm.at("v_sched_hyst");
  p.reentry_rate_x = pm.at("reentry_rate_x"); p.reentry_rate_w = pm.at("reentry_rate_w");
  p.v_min = pm.at("v_min"); p.v_max = pm.at("v_max"); p.w_max = pm.at("w_max");
  EXPECT_DOUBLE_EQ(pm.at("dt"), DT);
  return p;
}

void check_vectors(const std::string & path, double use_ff)
{
  AdrcParams p = vector_params();
  p.use_ff = use_ff;
  const auto rows = read_csv(path);
  ASSERT_GT(rows.size(), 1000u);
  AdrcLaw law;
  int n_sat_v = 0, n_sat_w = 0, n_low = 0, n_hold = 0, n_reentry = 0, n_jump = 0;
  for (const auto & r : rows) {
    const int k = static_cast<int>(r.at("k"));
    if (r.at("reset") > 0) law.reset();
    if (r.at("valid") <= 0) {             // the node does not call compute(): notify_hold(), no command
      law.notify_hold();
      ASSERT_EQ(r.at("v"), 0.0) << "row " << k;
      ASSERT_EQ(r.at("w"), 0.0) << "row " << k;
      ++n_hold;
      continue;
    }
    AdrcInput in;
    in.ex = r.at("ex"); in.sp_x = r.at("sp_x"); in.ey = r.at("ey"); in.eyaw = r.at("eyaw"); in.yaw = r.at("yaw");
    in.v_b = r.at("vb");
    in.reentry = r.at("reentry") > 0;
    in.jump = r.at("jump") > 0;
    n_jump += in.jump;
    const AdrcOutput o = law.step(in, p, DT);
    ASSERT_NEAR(o.v, r.at("v"), 1e-9) << "row " << k;
    ASSERT_NEAR(o.w, r.at("w"), 1e-9) << "row " << k;
    ASSERT_NEAR(o.u_x, r.at("u_x"), 1e-9) << "row " << k;
    ASSERT_NEAR(o.ff, r.at("ff"), 1e-9) << "row " << k;
    ASSERT_NEAR(o.z1x, r.at("z1x"), 1e-9) << "row " << k;
    ASSERT_NEAR(o.z2x, r.at("z2x"), 1e-9) << "row " << k;
    if (!o.low_speed) {                   // in low-speed mode the MATLAB state keeps the frozen lateral ESO values
      ASSERT_NEAR(o.z1l, r.at("z1l"), 1e-9) << "row " << k;
      ASSERT_NEAR(o.z2l, r.at("z2l"), 1e-9) << "row " << k;
    }
    ASSERT_EQ(o.sat_v, r.at("sat_v") > 0) << "row " << k;
    ASSERT_EQ(o.sat_w, r.at("sat_w") > 0) << "row " << k;
    ASSERT_EQ(o.low_speed, r.at("mode") == 1) << "row " << k;
    n_sat_v += o.sat_v; n_sat_w += o.sat_w; n_low += o.low_speed; n_reentry += in.reentry;
  }
  // the sequence must actually exercise the branches
  EXPECT_GT(n_sat_v, 0);
  EXPECT_GT(n_sat_w, 0);
  EXPECT_GT(n_low, 0);
  EXPECT_GT(n_hold, 0);
  EXPECT_GT(n_reentry, 0);
  EXPECT_EQ(n_jump, 2);
}

AdrcParams robot_params()
{
  AdrcParams p;                        // defaults = design values
  p.ff_filter_tau = 0.3; p.v_min_sched = 0.15; p.v_sched_hyst = 0.05;
  return p;
}

AdrcInput at(double ex, double ey = 0, double eyaw = 0, double vb = 0.278, double sp_x = 0.03)
{
  AdrcInput in;
  in.ex = ex; in.ey = ey; in.eyaw = eyaw; in.yaw = eyaw; in.v_b = vb; in.sp_x = sp_x;
  return in;
}
}  // namespace

TEST(AdrcLaw, MatchesMatlabBlock) {check_vectors(ADRC_VECTORS, 1.0);}

TEST(AdrcLaw, MatchesMatlabBlockPureAdrc)
{
  const std::string path = ADRC_VECTORS;
  check_vectors(path.substr(0, path.size() - 4) + "_pure.csv", 0.0);
}

TEST(AdrcLaw, StartsAtTheMeasurementAfterReset)
{
  // first cycle: z1 = x, z2 = 0, so u_x = -wc_x ex
  AdrcLaw law;
  const AdrcParams p = robot_params();
  AdrcInput in = at(-0.05);
  const AdrcOutput o = law.step(in, p, DT);
  EXPECT_NEAR(o.u_x, p.wc_x * 0.05, 1e-15);
  EXPECT_NEAR(o.v, o.ff + o.u_x, 1e-15);
}

TEST(AdrcLaw, SetpointStepLeavesTheObserverAlone)
{
  // 2-DOF: with x unchanged, a setpoint step changes u_x by wc_x * step at once and does not move the ESO's state
  const AdrcParams p = robot_params();
  AdrcLaw a, b;
  AdrcOutput oa, ob;
  for (int i = 0; i < 200; ++i) {
    oa = a.step(at(0.002), p, DT);
    ob = b.step(at(0.002), p, DT);
  }
  const double sp1 = 0.03 + 0.05;
  oa = a.step(at(0.002), p, DT);                          // same x, old setpoint
  ob = b.step(at(0.002 + 0.03 - sp1, 0, 0, 0.278, sp1), p, DT);   // same x, setpoint +50 mm
  EXPECT_NEAR(ob.u_x - oa.u_x, p.wc_x * 0.05, 1e-12);
  EXPECT_NEAR(ob.z2x - oa.z2x, 0.0, 1e-12);               // the observer update sees the applied u, not the setpoint:
                                                          // z2 identical in the cycle of the step
}

TEST(AdrcLaw, DisturbanceEstimateConvergesToAConstantResidual)
{
  // closed loop with the ideal plant x' = v cos(yaw) - v_b + d: z2 -> d, x -> setpoint
  const AdrcParams p = robot_params();
  AdrcLaw law;
  const double vb = 0.278, d = 0.01, sp = 0.03;
  double x = sp;
  AdrcOutput o;
  for (int i = 0; i < 1500; ++i) {
    o = law.step(at(x - sp, 0, 0, vb, sp), p, DT);
    x += DT * (o.v - vb + d);
  }
  EXPECT_NEAR(o.z2x, d, 1e-4);
  EXPECT_NEAR(x, sp, 1e-4);
}

TEST(AdrcLaw, FreezeHoldsTheObservers)
{
  const AdrcParams p = robot_params();
  AdrcLaw law;
  for (int i = 0; i < 50; ++i) law.step(at(0.01, 0.003), p, DT);
  const double z2x = law.z2x(), z2l = law.z2l();
  AdrcInput in = at(0.01, 0.003);
  in.freeze = true;
  for (int i = 0; i < 50; ++i) law.step(in, p, DT);
  EXPECT_DOUBLE_EQ(law.z2x(), z2x);
  EXPECT_DOUBLE_EQ(law.z2l(), z2l);
}

TEST(AdrcLaw, NoWindupUnderSaturation)
{
  // belt faster than v_max: the robot drifts back at v_max - v_b.  The ESO sees the applied (saturated) u, so its
  // disturbance estimate stays near zero, and the recovery once the belt slows has no windup overshoot.
  AdrcParams p = robot_params();
  p.ff_filter_tau = 0.0;
  AdrcLaw law;
  const double sp = 0.03;
  double x = sp, vb = 0.8, xmax = -1.0;
  AdrcOutput o;
  for (int i = 0; i < 500; ++i) {
    o = law.step(at(x - sp, 0, 0, vb, sp), p, DT);
    x += DT * (o.v - vb);
  }
  ASSERT_TRUE(o.sat_v);
  EXPECT_DOUBLE_EQ(o.v, p.v_max);
  EXPECT_LT(x, sp - 0.5);                       // drifted back by v_max - v_b over 10 s
  EXPECT_LT(std::abs(law.z2x()), 0.01);
  vb = 0.5;
  for (int i = 0; i < 2000; ++i) {
    o = law.step(at(x - sp, 0, 0, vb, sp), p, DT);
    x += DT * (o.v - vb);
    xmax = std::max(xmax, x);
  }
  EXPECT_NEAR(x, sp, 1e-3);
  EXPECT_LT(xmax - sp, 0.005);                  // no windup overshoot past the setpoint
}

TEST(AdrcLaw, LowSpeedModeWithHysteresis)
{
  AdrcParams p = robot_params();
  p.ff_filter_tau = 0.0;
  AdrcLaw law;
  auto mode = [&](double vb) {return law.step(at(0, 0.005, 0, vb), p, DT).low_speed;};
  EXPECT_FALSE(mode(0.20));
  EXPECT_FALSE(mode(0.12));
  EXPECT_TRUE(mode(0.09));
  EXPECT_TRUE(mode(0.12));
  EXPECT_FALSE(mode(0.16));
  law.step(at(0, 0.0, 0, 0.0), p, DT);
  const AdrcOutput o = law.step(at(0, 0.02, 0, 0.0), p, DT);
  EXPECT_TRUE(o.low_speed);
  EXPECT_DOUBLE_EQ(o.w, 0.0);                             // heading only: y does not enter
}

TEST(AdrcLaw, LateralLawIsThePidLawWithoutDisturbance)
{
  // first run cycle (z2l = 0): w = (-wc^2 ey - 2 wc vb sin(yaw)) / vb
  AdrcParams p = robot_params();
  p.ff_filter_tau = 0.0;
  AdrcLaw law;
  const double vb = 0.278, ey = 0.004, eyaw = 0.002;
  const AdrcOutput o = law.step(at(0, ey, eyaw, vb), p, DT);
  EXPECT_NEAR(o.w, (-p.wc_y * p.wc_y * ey - 2 * p.wc_y * vb * std::sin(eyaw)) / vb, 1e-12);
}

TEST(AdrcLaw, CommandsStayWithinTheLimits)
{
  const AdrcParams p = robot_params();
  AdrcLaw law;
  for (double e : {-1.0, -0.2, 0.2, 1.0}) {
    const AdrcOutput o = law.step(at(e, e, e, 0.417), p, DT);
    EXPECT_LE(o.v, p.v_max);
    EXPECT_GE(o.v, p.v_min);
    EXPECT_LE(std::abs(o.w), p.w_max);
  }
}

TEST(AdrcLaw, HoldThenResumeKeepsTheDisturbanceEstimate)
{
  // a hold: notify_hold() each cycle without compute, then the first cycles with re-entry
  const AdrcParams p = robot_params();
  AdrcLaw law;
  AdrcOutput o;
  for (int i = 0; i < 250; ++i) o = law.step(at(-0.03), p, DT);
  ASSERT_GT(std::abs(o.u_x), 0.004);
  const double z2 = law.z2x();
  for (int i = 0; i < 15; ++i) law.notify_hold();
  EXPECT_DOUBLE_EQ(law.z2x(), z2);
  AdrcLaw ref = law;                                                     // the law's value without re-entry
  const double target = ref.step(at(-0.03), p, DT).u_x;
  AdrcInput in = at(-0.03);
  in.reentry = true;
  double u_prev = 0.0;
  for (int i = 0; i < 10; ++i) {
    o = law.step(in, p, DT);
    EXPECT_LE(std::abs(o.u_x - u_prev), p.reentry_rate_x * DT + 1e-12) << "cycle " << i;
    if (i == 0) {EXPECT_NEAR(o.u_x, p.reentry_rate_x * DT, 1e-12);}   // from zero applied feedback
    u_prev = o.u_x;
  }
  EXPECT_GT(u_prev, std::min(0.9 * target, 5 * p.reentry_rate_x * DT));  // ramped up toward the law's value
  // first cycle after the hold: z1 at the measurement, so e = 0 and z2 unchanged
  AdrcLaw l2;
  for (int i = 0; i < 100; ++i) l2.step(at(-0.01), p, DT);
  const double z2b = l2.z2x();
  l2.notify_hold();
  l2.step(at(-0.01), p, DT);
  EXPECT_DOUBLE_EQ(l2.z2x(), z2b);
}

TEST(AdrcLaw, EstimateJumpReinitialisesTheObserver)
{
  // a detected jump: z1 at the new measurement, z2 kept, so the disturbance estimate does not read the jump
  const AdrcParams p = robot_params();
  AdrcLaw a, b;
  for (int i = 0; i < 300; ++i) {a.step(at(0.0), p, DT); b.step(at(0.0), p, DT);}
  const double z2 = a.z2x();
  AdrcInput in = at(0.03);
  in.reentry = true;
  in.jump = true;
  a.step(in, p, DT);
  b.step(in, p, DT);                    // b without the flag below
  in.jump = false;
  AdrcLaw c = b;
  for (int i = 0; i < 25; ++i) {a.step(in, p, DT); c.step(in, p, DT);}
  AdrcInput nj = at(0.03);
  nj.reentry = true;
  AdrcLaw d;
  for (int i = 0; i < 300; ++i) d.step(at(0.0), p, DT);
  for (int i = 0; i < 26; ++i) d.step(nj, p, DT);
  EXPECT_LT(std::abs(a.z2x() - z2), 1e-3);                 // with the flag: z2 hardly moves in 0.5 s
  EXPECT_GT(std::abs(d.z2x() - z2), 10 * std::abs(a.z2x() - z2));   // without: the ESO reads the jump as a disturbance
}

TEST(AdrcLaw, EstimateJumpIsRateLimited)
{
  const AdrcParams p = robot_params();
  AdrcLaw law;
  AdrcOutput o;
  for (int i = 0; i < 100; ++i) o = law.step(at(0.0), p, DT);
  double u_prev = o.u_x;
  AdrcInput in = at(0.03);
  in.reentry = true;
  for (int i = 0; i < 10; ++i) {
    o = law.step(in, p, DT);
    EXPECT_LE(std::abs(o.u_x - u_prev), p.reentry_rate_x * DT + 1e-12) << "cycle " << i;
    u_prev = o.u_x;
  }
}
