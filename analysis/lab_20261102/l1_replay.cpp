// Offline replay of the localizer's scan path (lidar_localizer_node.cpp prepare + on_scan, registration.hpp) for one bag, with no ROS graph and no network:
// l1_replay.py streams the scans on stdin.  Each scan is registered twice from the same guess: levelling as recorded (low-passed accelerometer) and frozen.
// Build: see l1_replay.py.  Output CSV on stdout.
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "erdem_treadmill_estimator/registration.hpp"

using Vec3 = Eigen::Vector3d;

static double P[15];   // laser_yaw, laser z, min_range, max_range, body min xyz, body max xyz, z_min, z_max, roi unused here

static std::vector<Vec3> prepare(const std::vector<float> & raw, const Vec3 & g)
{
  std::vector<Vec3> out;
  const Eigen::Matrix3d R_l = Eigen::AngleAxisd(P[0], Vec3::UnitZ()).toRotationMatrix();
  const double roll = std::atan2(g.y(), g.z()), pitch = std::atan2(-g.x(), std::hypot(g.y(), g.z()));
  const Eigen::Matrix3d R_lv = (Eigen::AngleAxisd(pitch, Vec3::UnitY()) * Eigen::AngleAxisd(roll, Vec3::UnitX())).toRotationMatrix();
  const Vec3 laser(0.0, 0.0, P[1]), bmin(P[4], P[5], P[6]), bmax(P[7], P[8], P[9]);
  for (size_t i = 0; i + 2 < raw.size(); i += 3) {
    if (!std::isfinite(raw[i]) || !std::isfinite(raw[i + 1]) || !std::isfinite(raw[i + 2])) continue;
    const Vec3 p(raw[i], raw[i + 1], raw[i + 2]);
    const double r = p.norm();
    if (r < P[2] || r > P[3]) continue;
    const Vec3 b = R_l * p + laser;
    if ((b.array() > bmin.array()).all() && (b.array() < bmax.array()).all()) continue;
    const Vec3 lv = R_lv * b;
    if (lv.z() < P[10] || lv.z() > P[11]) continue;
    out.push_back(lv);
  }
  return out;
}

int main(int argc, char ** argv)
{
  // argv: reference.pcd laser_yaw laser_z min_r max_r bmin3 bmax3 z_min z_max roi_min3 roi_max3 voxel knn_ref knn_src max_it c0 c1 huber inlier
  int a = 2;
  P[0] = atof(argv[a++]); P[1] = atof(argv[a++]); P[2] = atof(argv[a++]); P[3] = atof(argv[a++]);
  for (int i = 4; i < 12; i++) P[i] = atof(argv[a++]);
  Vec3 roi_min, roi_max;
  for (int i = 0; i < 3; i++) roi_min(i) = atof(argv[a++]);
  for (int i = 0; i < 3; i++) roi_max(i) = atof(argv[a++]);
  const double voxel = atof(argv[a++]);
  const int knn_ref = atoi(argv[a++]), knn_src = atoi(argv[a++]);
  erdem::IcpParams icp;
  icp.max_iterations = atoi(argv[a++]); icp.corr_dist_start = atof(argv[a++]); icp.corr_dist_end = atof(argv[a++]);
  icp.huber_delta = atof(argv[a++]); icp.inlier_dist = atof(argv[a++]);

  std::ifstream f(argv[1]);
  std::string line;
  std::vector<Vec3> pts;
  bool data = false;
  while (std::getline(f, line)) {
    if (!data) { data = line.rfind("DATA", 0) == 0; continue; }
    std::istringstream ss(line);
    double x, y, z;
    if (ss >> x >> y >> z) pts.emplace_back(x, y, z);
  }
  auto ref = erdem::make_reference(pts, knn_ref);
  std::fprintf(stderr, "reference %zu points\n", pts.size());

  double h[10];   // stamp, g live xyz, g frozen xyz, guess x y yaw
  uint64_t n;
  std::vector<float> raw;
  std::printf("stamp,x_live,y_live,yaw_live,fit_live,inl_live,conv_live,it_live,x_frozen,y_frozen,yaw_frozen,fit_frozen,inl_frozen,conv_frozen,it_frozen\n");
  while (std::fread(h, sizeof(double), 10, stdin) == 10 && std::fread(&n, 8, 1, stdin) == 1) {
    raw.resize(3 * n);
    if (std::fread(raw.data(), sizeof(float), 3 * n, stdin) != 3 * n) break;
    const erdem::Pose2 guess{h[7], h[8], h[9]};
    std::printf("%.9f", h[0]);
    for (int k = 0; k < 2; k++) {
      auto p = prepare(raw, Vec3(h[1 + 3 * k], h[2 + 3 * k], h[3 + 3 * k]));
      std::vector<Vec3> roi;
      const double c = std::cos(guess.yaw), s = std::sin(guess.yaw);
      for (const auto & q : p) {
        const Vec3 t(c * q.x() - s * q.y() + guess.x, s * q.x() + c * q.y() + guess.y, q.z());
        if ((t.array() > roi_min.array()).all() && (t.array() < roi_max.array()).all()) roi.push_back(q);
      }
      auto src = erdem::make_source(roi, voxel, knn_src);
      auto r = erdem::register_3dof(*src, ref, guess, icp);
      std::printf(",%.7f,%.7f,%.8f,%.5f,%.4f,%d,%d", r.pose.x, r.pose.y, r.pose.yaw, r.fitness, r.inlier_ratio, r.converged ? 1 : 0, r.iterations);
    }
    std::printf("\n");
    std::fflush(stdout);
  }
  return 0;
}
