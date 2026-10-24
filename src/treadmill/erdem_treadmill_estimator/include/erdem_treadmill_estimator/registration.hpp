// 3-DoF (x, y, yaw) point-cloud registration against a reference cloud, plus the cloud preparation
// shared by the lidar localizer. Built on small_gicp (voxel downsampling, kd-tree, covariances); the
// solver itself is ours: GICP cost with a Huber kernel, restricted to the ground-plane pose so that the
// 3x3 Hessian is available directly for the degeneracy analysis.
#pragma once

#include <Eigen/Dense>
#include <cmath>
#include <memory>
#include <unordered_map>
#include <vector>

#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/util/downsampling.hpp>
#include <small_gicp/util/normal_estimation.hpp>

namespace erdem
{

using Cloud = small_gicp::PointCloud;
using Tree = small_gicp::KdTree<Cloud>;

struct Pose2
{
  double x = 0, y = 0, yaw = 0;
};

inline double wrap_angle(double a)
{
  while (a > M_PI) a -= 2 * M_PI;
  while (a < -M_PI) a += 2 * M_PI;
  return a;
}

struct IcpParams
{
  int max_iterations = 30;
  double corr_dist_start = 0.6;   // [m] correspondence gate, shrinks linearly ...
  double corr_dist_end = 0.25;    // ... to this over the first `shrink_iterations`
  int shrink_iterations = 10;
  double huber_delta = 1.0;       // on sqrt(r' M r), the Mahalanobis residual of the GICP model
  double inlier_dist = 0.10;      // [m] Euclidean residual for the inlier count / fitness
  double convergence_trans = 1e-4;
  double convergence_rot = 1e-4;
  double damping = 1e-9;          // relative Tikhonov term, numerical safety only
};

struct IcpResult
{
  Pose2 pose;
  Eigen::Matrix3d hessian = Eigen::Matrix3d::Zero();  // sum w J' M J over (x, y, yaw)
  double mean_chi2 = 0;                               // weighted mean of r' M r over inliers
  double fitness = 1e9;                               // RMS Euclidean residual of inliers [m]
  double inlier_ratio = 0;
  size_t num_source = 0, num_inliers = 0;
  int iterations = 0;
  bool converged = false;
};

// Reference: treadmill-frame cloud with covariances and kd-tree.
struct Reference
{
  std::shared_ptr<Cloud> cloud;
  std::shared_ptr<Tree> tree;
  bool ready() const { return cloud && tree && cloud->size() > 10; }
};

inline void add_covariances(Cloud & cloud, int k)
{
  Tree tree(std::shared_ptr<const Cloud>(&cloud, [](const Cloud *) {}));
  small_gicp::estimate_covariances(cloud, tree, k);
}

inline Reference make_reference(const std::vector<Eigen::Vector3d> & pts, int knn)
{
  Reference r;
  r.cloud = std::make_shared<Cloud>();
  r.cloud->resize(pts.size());
  for (size_t i = 0; i < pts.size(); i++) r.cloud->point(i) << pts[i], 1.0;
  add_covariances(*r.cloud, knn);
  r.tree = std::make_shared<Tree>(r.cloud);
  return r;
}

// Voxel-downsampled source cloud with covariances (points are in the roll/pitch-levelled base frame).
// `dither` shifts the voxel grid (points are shifted before the sampling and the centroids shifted back): a random grid offset per scan turns the
// position-dependent aliasing bias of the voxel grid into zero-mean noise.
inline std::shared_ptr<Cloud> make_source(
  const std::vector<Eigen::Vector3d> & pts, double leaf, int knn, const Eigen::Vector3d & dither = Eigen::Vector3d::Zero())
{
  Cloud raw;
  raw.resize(pts.size());
  for (size_t i = 0; i < pts.size(); i++) raw.point(i) << pts[i] + dither, 1.0;
  auto ds = small_gicp::voxelgrid_sampling(raw, leaf);
  if (!dither.isZero())
    for (size_t i = 0; i < ds->size(); i++) ds->point(i).head<3>() -= dither;
  if (ds->size() > 10) add_covariances(*ds, knn);
  return ds;
}

// Accumulates scans (already in the treadmill frame) into voxels and keeps those seen in enough
// scans, which drops transient objects (people) from the reference.
class ReferenceBuilder
{
public:
  explicit ReferenceBuilder(double leaf) : leaf_(leaf) {}
  void add_scan(const std::vector<Eigen::Vector3d> & pts)
  {
    scan_++;
    for (const auto & p : pts) {
      auto & a = voxels_[key(p)];
      a.sum += p;
      a.count++;
      if (a.last_scan != scan_) {
        a.last_scan = scan_;
        a.scans++;
      }
    }
  }
  int scans() const { return scan_; }
  std::vector<Eigen::Vector3d> build(double min_scan_fraction) const
  {
    std::vector<Eigen::Vector3d> out;
    const double need = std::max(1.0, min_scan_fraction * scan_);
    for (const auto & kv : voxels_)
      if (kv.second.scans >= need) out.push_back(kv.second.sum / kv.second.count);
    return out;
  }

private:
  struct Acc
  {
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    int count = 0, scans = 0, last_scan = 0;
  };
  int64_t key(const Eigen::Vector3d & p) const
  {
    const int64_t ix = static_cast<int64_t>(std::floor(p.x() / leaf_)) + (1 << 20);
    const int64_t iy = static_cast<int64_t>(std::floor(p.y() / leaf_)) + (1 << 20);
    const int64_t iz = static_cast<int64_t>(std::floor(p.z() / leaf_)) + (1 << 20);
    return (ix << 42) ^ (iy << 21) ^ iz;
  }
  double leaf_;
  int scan_ = 0;
  std::unordered_map<int64_t, Acc> voxels_;
};

namespace detail
{
struct Stats
{
  Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
  Eigen::Vector3d b = Eigen::Vector3d::Zero();
  double chi2_sum = 0, w_sum = 0, rss = 0;
  size_t n_corr = 0, n_inl = 0;
};

inline void linearize(
  const Cloud & src, const Reference & ref, const Pose2 & pose, double max_dist, const IcpParams & p,
  Stats & s)
{
  s = Stats();
  const double c = std::cos(pose.yaw), sn = std::sin(pose.yaw);
  Eigen::Matrix3d R;
  R << c, -sn, 0, sn, c, 0, 0, 0, 1;
  const Eigen::Vector3d t(pose.x, pose.y, 0.0);
  const double max_sq = max_dist * max_dist;
  for (size_t i = 0; i < src.size(); i++) {
    const Eigen::Vector3d v = R * src.point(i).head<3>();
    const Eigen::Vector3d pt = v + t;
    size_t j;
    double d2;
    Eigen::Vector4d q4;
    q4 << pt, 1.0;
    if (ref.tree->nearest_neighbor_search(q4, &j, &d2) == 0 || d2 > max_sq) continue;
    const Eigen::Matrix3d Cs = R * src.cov(i).block<3, 3>(0, 0) * R.transpose();
    const Eigen::Matrix3d M = (ref.cloud->cov(j).block<3, 3>(0, 0) + Cs).inverse();
    const Eigen::Vector3d r = pt - ref.cloud->point(j).head<3>();
    const double chi2 = r.dot(M * r);
    const double chi = std::sqrt(chi2);
    const double w = chi <= p.huber_delta ? 1.0 : p.huber_delta / chi;
    Eigen::Matrix3d J;
    J << 1, 0, -v.y(), 0, 1, v.x(), 0, 0, 0;
    s.H += w * J.transpose() * M * J;
    s.b += w * J.transpose() * M * r;
    s.n_corr++;
    if (r.norm() < p.inlier_dist) {
      s.n_inl++;
      s.chi2_sum += w * chi2;
      s.w_sum += w;
      s.rss += r.squaredNorm();
    }
  }
}
}  // namespace detail

inline IcpResult register_3dof(const Cloud & src, const Reference & ref, Pose2 guess, const IcpParams & p)
{
  IcpResult res;
  res.num_source = src.size();
  res.pose = guess;
  if (src.size() < 20 || !ref.ready()) return res;
  detail::Stats s;
  Pose2 pose = guess;
  for (int it = 0; it < p.max_iterations; it++) {
    const double f = std::min(1.0, static_cast<double>(it) / std::max(1, p.shrink_iterations));
    const double max_dist = p.corr_dist_start + f * (p.corr_dist_end - p.corr_dist_start);
    detail::linearize(src, ref, pose, max_dist, p, s);
    res.iterations = it + 1;
    if (s.n_corr < 10) break;
    Eigen::Matrix3d A = s.H;
    A.diagonal().array() += p.damping * (1.0 + s.H.trace());
    const Eigen::Vector3d d = A.ldlt().solve(-s.b);
    pose.x += d(0);
    pose.y += d(1);
    pose.yaw = wrap_angle(pose.yaw + d(2));
    if (std::abs(d(0)) < p.convergence_trans && std::abs(d(1)) < p.convergence_trans &&
      std::abs(d(2)) < p.convergence_rot)
    {
      res.converged = true;
      break;
    }
  }
  detail::linearize(src, ref, pose, p.corr_dist_end, p, s);  // statistics at the final pose
  res.pose = pose;
  res.hessian = s.H;
  res.num_inliers = s.n_inl;
  res.inlier_ratio = static_cast<double>(s.n_inl) / std::max<size_t>(1, src.size());
  res.fitness = s.n_inl ? std::sqrt(s.rss / s.n_inl) : 1e9;
  res.mean_chi2 = s.w_sum > 0 ? s.chi2_sum / s.w_sum : 1e9;
  return res;
}

}  // namespace erdem
