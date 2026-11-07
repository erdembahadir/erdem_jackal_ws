// SmcLaw (smc_law.hpp): port equivalence with the MATLAB block (treadmill_matlab simulink/blocks/sk_smc_controller.m,
// vectors from design/smc/smc_vectors.m) and the properties the design relies on (design/smc/smc_design.md).
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "erdem_treadmill_control/smc_law.hpp"

using erdem_treadmill_control::SmcInput;
using erdem_treadmill_control::SmcLaw;
using erdem_treadmill_control::SmcOutput;
using erdem_treadmill_control::SmcParams;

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

SmcParams robot_params()
{
  SmcParams p;                         // defaults = design values
  p.ff_filter_tau = 0.3; p.v_min_sched = 0.15; p.v_sched_hyst = 0.05;
  return p;
}

SmcInput at(double ex, double ey = 0, double eyaw = 0, double vb = 0.278)
{
  SmcInput in;
  in.ex = ex; in.ey = ey; in.eyaw = eyaw; in.yaw = eyaw; in.v_b = vb;
  return in;
}
}  // namespace

TEST(SmcLaw, MatchesMatlabBlock)
{
  const std::string path = SMC_VECTORS;
  const std::string ppath = path.substr(0, path.size() - 4) + "_params.csv";
  std::map<std::string, double> pm;
  {
    std::ifstream f(ppath);
    std::string line;
    std::getline(f, line);
    while (std::getline(f, line)) {
      const auto k = line.find(',');
      pm[line.substr(0, k)] = std::stod(line.substr(k + 1));
    }
  }
  SmcParams p;
  p.lam_x = pm.at("lam_x"); p.q_x = pm.at("q_x"); p.k_x = pm.at("k_x"); p.phi_x = pm.at("phi_x");
  p.lam_y = pm.at("lam_y"); p.q_w = pm.at("q_w"); p.k_w = pm.at("k_w"); p.phi_w = pm.at("phi_w");
  p.ff_filter_tau = pm.at("ff_filter_tau"); p.v_min_sched = pm.at("v_min_sched"); p.v_sched_hyst = pm.at("v_sched_hyst");
  p.reentry_rate_x = pm.at("reentry_rate_x"); p.reentry_rate_w = pm.at("reentry_rate_w");
  p.v_min = pm.at("v_min"); p.v_max = pm.at("v_max"); p.w_max = pm.at("w_max");
  const double dt = pm.at("dt");
  const auto rows = read_csv(path);
  ASSERT_GT(rows.size(), 1000u);
  SmcLaw law;
  int n_sat_v = 0, n_sat_w = 0, n_low = 0;
  for (const auto & r : rows) {
    if (r.at("reset") > 0) law.reset();
    SmcInput in;
    in.ex = r.at("ex"); in.ey = r.at("ey"); in.eyaw = r.at("eyaw"); in.yaw = r.at("yaw"); in.v_b = r.at("vb");
    in.reentry = r.at("reentry") > 0;
    const SmcOutput o = law.step(in, p, dt);
    const int k = static_cast<int>(r.at("k"));
    ASSERT_NEAR(o.v, r.at("v"), 1e-9) << "row " << k;
    ASSERT_NEAR(o.w, r.at("w"), 1e-9) << "row " << k;
    ASSERT_NEAR(o.s_x, r.at("s_x"), 1e-9) << "row " << k;
    ASSERT_NEAR(o.s_l, r.at("s_l"), 1e-9) << "row " << k;
    ASSERT_EQ(o.sat_v, r.at("sat_v") > 0) << "row " << k;
    ASSERT_EQ(o.sat_w, r.at("sat_w") > 0) << "row " << k;
    ASSERT_EQ(o.low_speed, r.at("mode") == 1) << "row " << k;
    n_sat_v += o.sat_v; n_sat_w += o.sat_w; n_low += o.low_speed;
  }
  // the sequence must actually exercise the branches
  EXPECT_GT(n_sat_v, 0);
  EXPECT_GT(n_sat_w, 0);
  EXPECT_GT(n_low, 0);
}

TEST(SmcLaw, StartsOnTheSurfaceAfterReset)
{
  SmcLaw law;
  const SmcParams p = robot_params();
  const SmcOutput o = law.step(at(-0.05), p, DT);
  EXPECT_NEAR(o.s_x, 0.0, 1e-15);
  EXPECT_NEAR(o.u_sw_x, 0.0, 1e-15);
  EXPECT_NEAR(o.u_lin_x, p.lam_x * 0.05, 1e-15);      // u_x = -lam_x ex
  EXPECT_NEAR(law.sigma(), 0.05 / p.lam_x - DT * 0.05, 1e-15);
}

TEST(SmcLaw, FreezeHoldsTheIntegral)
{
  SmcLaw law;
  const SmcParams p = robot_params();
  law.step(at(0.01), p, DT);
  const double s0 = law.sigma();
  SmcInput in = at(0.01);
  in.freeze = true;
  for (int i = 0; i < 50; ++i) law.step(in, p, DT);
  EXPECT_DOUBLE_EQ(law.sigma(), s0);
}

TEST(SmcLaw, SaturationStopsTheIntegralOnlyWithConditional)
{
  const SmcParams p = robot_params();
  SmcLaw a, b;
  a.step(at(-0.6, 0, 0, 0.6), p, DT);              // first cycle: on the surface
  b.step(at(-0.6, 0, 0, 0.6), p, DT);
  const double s0 = a.sigma();
  SmcInput in = at(-0.6, 0, 0, 0.6);               // v far above v_max
  SmcOutput o = a.step(in, p, DT);
  ASSERT_TRUE(o.sat_v);
  EXPECT_DOUBLE_EQ(o.v, p.v_max);
  EXPECT_DOUBLE_EQ(a.sigma(), s0);
  in.conditional = false;
  b.step(in, p, DT);
  EXPECT_NEAR(b.sigma(), s0 - 0.6 * DT, 1e-15);
}

TEST(SmcLaw, LowSpeedModeWithHysteresis)
{
  SmcParams p = robot_params();
  p.ff_filter_tau = 0.0;                           // belt estimate used directly
  SmcLaw law;
  auto mode = [&](double vb) {return law.step(at(0, 0.005, 0, vb), p, DT).low_speed;};
  EXPECT_FALSE(mode(0.20));
  EXPECT_FALSE(mode(0.12));                        // run mode is left only below 0.15 - 0.05
  EXPECT_TRUE(mode(0.09));
  EXPECT_TRUE(mode(0.12));                         // and entered again only at 0.15
  EXPECT_FALSE(mode(0.16));
  // low speed: heading only, y does not enter
  law.step(at(0, 0.0, 0, 0.0), p, DT);
  const SmcOutput o = law.step(at(0, 0.02, 0, 0.0), p, DT);
  EXPECT_TRUE(o.low_speed);
  EXPECT_DOUBLE_EQ(o.s_l, 0.0);
  EXPECT_DOUBLE_EQ(o.w, 0.0);
}

TEST(SmcLaw, CommandsStayWithinTheLimits)
{
  const SmcParams p = robot_params();
  SmcLaw law;
  for (double e : {-1.0, -0.2, 0.2, 1.0}) {
    const SmcOutput o = law.step(at(e, e, e, 0.417), p, DT);
    EXPECT_LE(o.v, p.v_max);
    EXPECT_GE(o.v, p.v_min);
    EXPECT_LE(std::abs(o.w), p.w_max);
  }
}

TEST(SmcLaw, LinearInsideTheBoundaryLayer)
{
  // inside |s| < phi: w = w_eq - (q_w + k_w / phi_w) s_l (slope K_w = 1.1896 for the design values)
  SmcParams p = robot_params();
  p.ff_filter_tau = 0.0;
  SmcLaw law;
  const double vb = 0.278, ey = 0.002, eyaw = 0.001;
  const SmcOutput o = law.step(at(0, ey, eyaw, vb), p, DT);
  const double s = eyaw + p.lam_y / vb * ey;
  ASSERT_LT(std::abs(s), p.phi_w);
  const double K = p.q_w + p.k_w / p.phi_w;
  EXPECT_NEAR(K, 1.1896, 1e-3);
  EXPECT_NEAR(o.w, -(p.lam_y / vb) * vb * std::sin(eyaw) - K * s, 1e-12);
}

TEST(SmcLaw, ReentryRateLimitsTheFeedback)
{
  const SmcParams p = robot_params();
  SmcLaw law;
  SmcInput in = at(-0.05);
  in.reentry = true;
  const SmcOutput o = law.step(in, p, DT);
  EXPECT_NEAR(o.v - o.ff, p.reentry_rate_x * DT, 1e-12);   // starts from zero applied feedback
}

TEST(SmcLaw, HoldThenResumeStartsFromZeroFeedbackAndKeepsTheIntegral)
{
  // a supervisor hold: notify_hold() each cycle without compute, then the first cycles with re-entry
  const SmcParams p = robot_params();
  SmcLaw law;
  SmcOutput o;
  for (int i = 0; i < 100; ++i) o = law.step(at(-0.01), p, DT);         // feedback built up, integral moving
  const double sig = law.sigma();
  ASSERT_GT(std::abs(o.v - o.ff), 0.004);
  for (int i = 0; i < 15; ++i) law.notify_hold();                        // 0.3 s hold: no compute, integral untouched
  EXPECT_DOUBLE_EQ(law.sigma(), sig);
  SmcInput in = at(-0.01);
  in.reentry = true;
  double u_prev = 0.0;
  for (int i = 0; i < 10; ++i) {
    o = law.step(in, p, DT);
    const double u = o.v - o.ff;
    EXPECT_LE(std::abs(u - u_prev), p.reentry_rate_x * DT + 1e-12) << "cycle " << i;
    u_prev = u;
  }
  EXPECT_NEAR(u_prev, 10 * p.reentry_rate_x * DT, 1e-12);               // ramped from zero at the re-entry rate
}

TEST(SmcLaw, EstimateJumpIsRateLimited)
{
  const SmcParams p = robot_params();
  SmcLaw law;
  SmcOutput o;
  for (int i = 0; i < 100; ++i) o = law.step(at(0.0), p, DT);
  double u_prev = o.v - o.ff;
  SmcInput in = at(0.03);                                                // the estimate jumps by 30 mm
  in.reentry = true;
  for (int i = 0; i < 10; ++i) {
    o = law.step(in, p, DT);
    const double u = o.v - o.ff;
    EXPECT_LE(std::abs(u - u_prev), p.reentry_rate_x * DT + 1e-12) << "cycle " << i;
    u_prev = u;
  }
  in.reentry = false;                                                    // after the window the full law applies
  o = law.step(in, p, DT);
  EXPECT_GT(std::abs((o.v - o.ff) - u_prev), p.reentry_rate_x * DT);
}
