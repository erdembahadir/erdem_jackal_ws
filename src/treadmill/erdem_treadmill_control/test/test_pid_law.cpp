// PidLaw (pid_law.hpp): port equivalence with the MATLAB block (treadmill_matlab simulink/blocks/sk_pid_controller.m,
// vectors from design/pid_tuning_amax/pid_vectors.m) to 1e-9, for the D term on the measurement (d_mode 1, the tuned gains)
// and on the error (d_mode 0); plus the properties the design relies on.
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "erdem_treadmill_control/pid_law.hpp"

using erdem_treadmill_control::PidInput;
using erdem_treadmill_control::PidLaw;
using erdem_treadmill_control::PidOutput;
using erdem_treadmill_control::PidParams;

namespace
{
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

std::map<std::string, double> read_params(const std::string & path)
{
  std::map<std::string, double> pm;
  std::ifstream f(path);
  EXPECT_TRUE(f.good()) << "cannot open " << path;
  std::string line;
  std::getline(f, line);
  while (std::getline(f, line)) {
    const auto k = line.find(',');
    pm[line.substr(0, k)] = std::stod(line.substr(k + 1));
  }
  return pm;
}

void replay(const std::string & name)
{
  const std::string dir = PID_VECTOR_DIR;
  const auto pm = read_params(dir + "/" + name + "_params.csv");
  PidParams p;
  p.kp_x = pm.at("kp_x"); p.ki_x = pm.at("ki_x"); p.kd_x = pm.at("kd_x"); p.kt_x = pm.at("kt_x");
  p.wn = pm.at("wn"); p.zeta = pm.at("zeta"); p.v_min_sched = pm.at("v_min_sched"); p.v_sched_hyst = pm.at("v_sched_hyst");
  p.ki_y = pm.at("ki_y"); p.kt_y = pm.at("kt_y"); p.d_filter_tau = pm.at("d_filter_tau"); p.d_mode = pm.at("d_mode");
  p.d_N = pm.at("d_N"); p.reentry_rate_x = pm.at("reentry_rate_x"); p.reentry_rate_w = pm.at("reentry_rate_w");
  p.ff_filter_tau = pm.at("ff_filter_tau"); p.v_min = pm.at("v_min"); p.v_max = pm.at("v_max"); p.w_max = pm.at("w_max");
  const double dt = pm.at("dt");
  const auto rows = read_csv(dir + "/" + name + ".csv");
  ASSERT_GT(rows.size(), 1000u);
  PidLaw law;
  law.reset();
  double worst = 0;
  int n = 0, nsat = 0, nlow = 0;
  for (const auto & r : rows) {
    if (r.at("valid") == 0.0) {             // invalid estimate: the node holds and notifies the plugin
      law.notify_hold();
      continue;
    }
    PidInput in;
    in.ex = r.at("ex"); in.ey = r.at("ey"); in.eyaw = r.at("eyaw"); in.yaw = r.at("yaw"); in.v_b = r.at("vb");
    in.v_wheel = r.at("v_wheel"); in.reentry = r.at("reentry") != 0.0; in.conditional = pm.at("conditional") != 0.0;
    const PidOutput o = law.step(in, p, dt);
    for (const auto & [a, b] : std::vector<std::pair<double, double>>{{o.v, r.at("v")}, {o.w, r.at("w")}, {o.p_x, r.at("p_x")},
                                                                     {o.i_x, r.at("i_x")}, {o.d_x, r.at("d_x")}, {o.i_y, r.at("i_y")}}) {
      worst = std::max(worst, std::abs(a - b));
    }
    EXPECT_EQ(o.sat_v, r.at("sat_v") != 0.0) << name << " k " << r.at("k");
    EXPECT_EQ(o.sat_w, r.at("sat_w") != 0.0) << name << " k " << r.at("k");
    EXPECT_EQ(o.low_speed, r.at("mode") == 1.0) << name << " k " << r.at("k");
    ++n; nsat += o.sat_v; nlow += o.low_speed;
  }
  EXPECT_LT(worst, 1e-9) << name << ": largest difference to the MATLAB block " << worst;
  EXPECT_GT(nsat, 10) << "vectors do not exercise the saturation";
  EXPECT_GT(nlow, 10) << "vectors do not exercise the low-speed mode";
  std::printf("%s: %d cycles, largest difference %.2e\n", name.c_str(), n, worst);
}

PidParams tuned()
{
  PidParams p;
  p.kp_x = 2.5824; p.ki_x = 2.5824; p.kd_x = 0.1826; p.d_mode = 1.0; p.d_N = 3.0;
  p.ff_filter_tau = 0.3; p.v_min_sched = 0.15; p.v_sched_hyst = 0.05; p.v_max = 1.0; p.w_max = 0.5;
  return p;
}
}  // namespace

TEST(PidLaw, MatchesMatlabBlockDOnMeasurement) {replay("pid_vectors");}

TEST(PidLaw, MatchesMatlabBlockDOnError) {replay("pid_vectors_dmode0");}

TEST(PidLaw, NoSetpointKickWithDOnMeasurement)
{
  // a setpoint step is a step in ex with the robot (v_wheel, v_b) unchanged: the D term must not move
  PidLaw law;
  law.reset();
  const PidParams p = tuned();
  PidInput in;
  in.v_b = 0.278; in.v_wheel = 0.278;
  PidOutput o;
  for (int k = 0; k < 50; ++k) o = law.step(in, p, 0.02);
  const double d0 = o.d_x;
  in.ex = -0.05;                           // setpoint +50 mm
  o = law.step(in, p, 0.02);
  EXPECT_NEAR(o.d_x, d0, 1e-12);
  // the same step with D on the error kicks
  PidLaw old;
  old.reset();
  PidParams q = p;
  q.d_mode = 0.0;
  in.ex = 0.0;
  for (int k = 0; k < 50; ++k) o = old.step(in, q, 0.02);
  in.ex = -0.05;
  o = old.step(in, q, 0.02);
  EXPECT_GT(std::abs(o.d_x), 0.01);
}

TEST(PidLaw, FreezeKeepsTheIntegrators)
{
  PidLaw law;
  law.reset();
  const PidParams p = tuned();
  PidInput in;
  in.ex = 0.02; in.ey = 0.01; in.v_b = 0.278; in.v_wheel = 0.3;
  PidOutput o = law.step(in, p, 0.02);
  const double ix = o.i_x;
  in.freeze = true;
  for (int k = 0; k < 20; ++k) o = law.step(in, p, 0.02);
  EXPECT_EQ(o.i_x, ix);
}

TEST(PidLaw, KdZeroIsTheSameInBothModes)
{
  PidLaw a, b;
  a.reset(); b.reset();
  PidParams pa = tuned(), pb = tuned();
  pa.kd_x = pb.kd_x = 0.0;
  pb.d_mode = 0.0;
  PidInput in;
  for (int k = 0; k < 200; ++k) {
    in.ex = 0.03 * std::sin(0.05 * k); in.v_b = 0.278; in.v_wheel = 0.278 + 0.01 * std::cos(0.07 * k);
    const PidOutput oa = a.step(in, pa, 0.02), ob = b.step(in, pb, 0.02);
    EXPECT_EQ(oa.v, ob.v);
  }
}
