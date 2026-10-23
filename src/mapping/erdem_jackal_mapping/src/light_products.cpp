// Light products for the PC over Wi-Fi, plus the map / trajectory files on the robot.  FAST-LIO publishes /cloud_registered (~1.5 MB per scan, world frame) and
// /Odometry at 10 Hz; none of that should cross the Wi-Fi.  This node publishes, all in the SLAM map frame:
//   /erdem_map/map       voxel-downsampled accumulated map (xyz float32, leaf map_leaf), every >= map_period s and slow
//                        enough to stay below map_bw_limit [bytes/s]
//   /erdem_map/scan      current scan, voxel-downsampled (leaf scan_leaf) at scan_rate Hz
//   /erdem_map/odom      SLAM odometry at odom_rate Hz
//   /erdem_map/path      trajectory thinned to one pose per path_step metres / path_yaw radians, at 1 Hz
// (the map -> body TF comes from FAST-LIO itself on /tf: camera_init -> body)
// On the robot (output_dir not empty) it also writes, from the same dense registered scans (FAST-LIO's own PCD saving
// would keep every dense scan in RAM, about 3 MB per scan):
//   trajectory_tum.txt   every odometry message in TUM format, flushed as it arrives
//   map_2cm.pcd, map_3cm.pcd  voxel-downsampled (first point per voxel) maps with intensity; autosaved every
//                        autosave_period s (atomic rename) and written at shutdown
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <unordered_set>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

using sensor_msgs::msg::PointCloud2;

namespace
{
using Pt = std::array<float, 3>;
using PtI = std::array<float, 4>;      // x y z intensity

inline uint64_t voxel_key(const float * p, float inv_leaf)
{
  const int64_t ix = static_cast<int64_t>(std::floor(p[0] * inv_leaf)) + (1 << 20);
  const int64_t iy = static_cast<int64_t>(std::floor(p[1] * inv_leaf)) + (1 << 20);
  const int64_t iz = static_cast<int64_t>(std::floor(p[2] * inv_leaf)) + (1 << 20);
  return (static_cast<uint64_t>(ix) & 0x1FFFFF) | ((static_cast<uint64_t>(iy) & 0x1FFFFF) << 21) |
         ((static_cast<uint64_t>(iz) & 0x1FFFFF) << 42);
}

void write_pcd(const std::string & path, const std::vector<PtI> & pts)
{
  const std::string tmp = path + ".tmp";
  FILE * f = std::fopen(tmp.c_str(), "wb");
  if (!f) return;
  std::fprintf(f,
    "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n"
    "COUNT 1 1 1 1\nWIDTH %zu\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %zu\nDATA binary\n", pts.size(), pts.size());
  if (!pts.empty()) std::fwrite(pts.data(), sizeof(PtI), pts.size(), f);
  std::fclose(f);
  std::rename(tmp.c_str(), path.c_str());
}

PointCloud2 xyz_cloud(const std::vector<Pt> & pts, const std_msgs::msg::Header & h)
{
  using F = sensor_msgs::msg::PointField;
  PointCloud2 c;
  c.header = h;
  c.height = 1;
  c.width = static_cast<uint32_t>(pts.size());
  c.is_bigendian = false;
  c.is_dense = true;
  for (int i = 0; i < 3; i++) {
    F f;
    f.name = std::string(1, "xyz"[i]); f.offset = 4 * i; f.datatype = F::FLOAT32; f.count = 1;
    c.fields.push_back(f);
  }
  c.point_step = 12;
  c.row_step = c.width * 12;
  c.data.resize(pts.size() * 12);
  if (!pts.empty()) std::memcpy(c.data.data(), pts.data(), pts.size() * 12);
  return c;
}
}  // namespace

class LightProducts : public rclcpp::Node
{
public:
  LightProducts() : Node("light_products")
  {
    cloud_topic_ = declare_parameter<std::string>("cloud_topic", "/erdem/cloud_registered");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/erdem/odometry");
    map_leaf_ = declare_parameter("map_leaf", 0.10);                 // [m]
    scan_leaf_ = declare_parameter("scan_leaf", 0.15);               // [m]
    scan_rate_ = declare_parameter("scan_rate", 3.0);                // [Hz]
    map_period_ = declare_parameter("map_period", 1.0);              // [s] minimum
    map_bw_limit_ = declare_parameter("map_bw_limit", 400e3);        // [bytes/s] budget for the map topic
    odom_rate_ = declare_parameter("odom_rate", 5.0);                // [Hz]
    path_step_ = declare_parameter("path_step", 0.25);               // [m]
    path_yaw_ = declare_parameter("path_yaw", 0.087);                // [rad]
    max_range_ = declare_parameter("max_range", 30.0);               // [m] from the sensor; farther points are not mapped
    output_dir_ = declare_parameter<std::string>("output_dir", "");  // empty: no files
    leaf_a_ = declare_parameter("save_leaf_a", 0.02);                // [m] fine map file
    leaf_b_ = declare_parameter("save_leaf_b", 0.03);                // [m] 3 cm copy
    autosave_period_ = declare_parameter("autosave_period", 30.0);   // [s]
    if (!output_dir_.empty()) {
      traj_ = std::fopen((output_dir_ + "/trajectory_tum.txt").c_str(), "w");
      if (!traj_) RCLCPP_ERROR(get_logger(), "cannot write %s/trajectory_tum.txt", output_dir_.c_str());
    }
    pub_map_ = create_publisher<PointCloud2>("/erdem_map/map", rclcpp::QoS(1).reliable().transient_local());
    pub_scan_ = create_publisher<PointCloud2>("/erdem_map/scan", rclcpp::SensorDataQoS());
    pub_odom_ = create_publisher<nav_msgs::msg::Odometry>("/erdem_map/odom", 10);
    pub_path_ = create_publisher<nav_msgs::msg::Path>("/erdem_map/path", rclcpp::QoS(1).reliable().transient_local());
    sub_cloud_ = create_subscription<PointCloud2>(
      cloud_topic_, rclcpp::SensorDataQoS(), [this](PointCloud2::ConstSharedPtr m) {on_cloud(*m);});
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_odom(*m);});
    // node clock (sim time on bag replay)
    timer_ = create_timer(std::chrono::milliseconds(100), [this]() {tick();});
    RCLCPP_INFO(get_logger(), "light_products: map leaf %.2f m, scan leaf %.2f m at %.1f Hz, map <= %.0f kB/s", map_leaf_,
      scan_leaf_, scan_rate_, map_bw_limit_ / 1e3);
  }

public:
  // map files + flush of the trajectory; called on a timer and once more at shutdown
  void save_files()
  {
    if (!traj_) return;
    std::fflush(traj_);
    write_pcd(output_dir_ + "/map_2cm.pcd", pts_a_);
    write_pcd(output_dir_ + "/map_3cm.pcd", pts_b_);
    RCLCPP_INFO(get_logger(), "saved %zu / %zu points (%.0f / %.0f mm voxels), %zu odometry lines", pts_a_.size(),
      pts_b_.size(), 1e3 * leaf_a_, 1e3 * leaf_b_, traj_lines_);
  }
  ~LightProducts()
  {
    if (traj_) std::fclose(traj_);
  }

private:
  void on_cloud(const PointCloud2 & m)
  {
    uint32_t ox = 0, oy = 4, oz = 8, oi = 0xFFFFFFFF;
    for (const auto & f : m.fields) {
      if (f.name == "intensity") oi = f.offset;
      if (f.name == "x") ox = f.offset;
      if (f.name == "y") oy = f.offset;
      if (f.name == "z") oz = f.offset;
    }
    const size_t n = static_cast<size_t>(m.width) * m.height;
    const float inv_map = static_cast<float>(1.0 / map_leaf_), inv_scan = static_cast<float>(1.0 / scan_leaf_);
    std::unordered_set<uint64_t> scan_seen;
    scan_pts_.clear();
    const float r2 = static_cast<float>(max_range_ * max_range_);
    for (size_t i = 0; i < n; i++) {
      const uint8_t * p = m.data.data() + i * m.point_step;
      Pt q;
      std::memcpy(&q[0], p + ox, 4); std::memcpy(&q[1], p + oy, 4); std::memcpy(&q[2], p + oz, 4);
      if (!std::isfinite(q[0]) || !std::isfinite(q[1]) || !std::isfinite(q[2])) continue;
      if (have_pos_) {                                                // range from the sensor position
        const float dx = q[0] - pos_[0], dy = q[1] - pos_[1], dz = q[2] - pos_[2];
        if (dx * dx + dy * dy + dz * dz > r2) continue;
      }
      if (map_set_.insert(voxel_key(q.data(), inv_map)).second) {map_pts_.push_back(q); map_dirty_ = true;}
      if (traj_) {
        float inten = 0.f;
        if (oi != 0xFFFFFFFF) std::memcpy(&inten, p + oi, 4);
        if (set_a_.insert(voxel_key(q.data(), static_cast<float>(1.0 / leaf_a_))).second) pts_a_.push_back({q[0], q[1], q[2], inten});
        if (set_b_.insert(voxel_key(q.data(), static_cast<float>(1.0 / leaf_b_))).second) pts_b_.push_back({q[0], q[1], q[2], inten});
      }
      if (scan_seen.insert(voxel_key(q.data(), inv_scan)).second) scan_pts_.push_back(q);
    }
    scan_header_ = m.header;
    have_scan_ = true;
  }

  void on_odom(const nav_msgs::msg::Odometry & o)
  {
    pos_ = {static_cast<float>(o.pose.pose.position.x), static_cast<float>(o.pose.pose.position.y),
      static_cast<float>(o.pose.pose.position.z)};
    have_pos_ = true;
    last_odom_ = o;
    have_odom_ = true;
    if (traj_) {
      const auto & p = o.pose.pose;
      std::fprintf(traj_, "%.9f %.6f %.6f %.6f %.7f %.7f %.7f %.7f\n", rclcpp::Time(o.header.stamp).seconds(), p.position.x,
        p.position.y, p.position.z, p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w);
      if (++traj_lines_ % 10 == 0) std::fflush(traj_);
    }
    // thinned path
    const auto & q = o.pose.pose.orientation;
    const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    const bool first = path_.poses.empty();
    const double d = first ? 1e9 : std::hypot(o.pose.pose.position.x - last_path_xy_[0], o.pose.pose.position.y - last_path_xy_[1]);
    const double dyaw = first ? 1e9 : std::abs(std::remainder(yaw - last_path_yaw_, 2 * M_PI));
    if (d >= path_step_ || dyaw >= path_yaw_) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = o.header;
      ps.pose = o.pose.pose;
      path_.poses.push_back(ps);
      last_path_xy_ = {o.pose.pose.position.x, o.pose.pose.position.y};
      last_path_yaw_ = yaw;
      path_dirty_ = true;
    }
  }

  void tick()
  {
    const double t = now().seconds();
    if (have_odom_ && t - t_odom_ >= 1.0 / odom_rate_ - 1e-3) {
      t_odom_ = t;
      pub_odom_->publish(last_odom_);
    }
    if (have_scan_ && t - t_scan_ >= 1.0 / scan_rate_ - 1e-3) {
      t_scan_ = t;
      pub_scan_->publish(xyz_cloud(scan_pts_, scan_header_));
    }
    // map: at most map_bw_limit bytes per second on average -> period = max(map_period, size / limit)
    const double period = std::max(map_period_, static_cast<double>(map_pts_.size()) * 12.0 / map_bw_limit_);
    if (map_dirty_ && have_scan_ && t - t_map_ >= period) {
      t_map_ = t;
      map_dirty_ = false;
      auto h = scan_header_;
      pub_map_->publish(xyz_cloud(map_pts_, h));
    }
    if (t_save_ < -1e8) t_save_ = t;
    if (traj_ && t - t_save_ >= autosave_period_) {
      t_save_ = t;
      save_files();
    }
    if (path_dirty_ && t - t_path_ >= 1.0) {
      t_path_ = t;
      path_dirty_ = false;
      path_.header = last_odom_.header;
      pub_path_->publish(path_);
    }
  }

  std::string cloud_topic_, odom_topic_;
  double map_leaf_, scan_leaf_, scan_rate_, map_period_, map_bw_limit_, odom_rate_, path_step_, path_yaw_, max_range_;
  std::string output_dir_;
  double leaf_a_, leaf_b_, autosave_period_, t_save_ = -1e9;
  FILE * traj_ = nullptr;
  size_t traj_lines_ = 0;
  std::unordered_set<uint64_t> set_a_, set_b_;
  std::vector<PtI> pts_a_, pts_b_;
  std::unordered_set<uint64_t> map_set_;
  std::vector<Pt> map_pts_, scan_pts_;
  std_msgs::msg::Header scan_header_;
  nav_msgs::msg::Odometry last_odom_;
  nav_msgs::msg::Path path_;
  std::array<double, 2> last_path_xy_{0, 0};
  double last_path_yaw_ = 0, t_map_ = -1e9, t_scan_ = -1e9, t_odom_ = -1e9, t_path_ = -1e9;
  std::array<float, 3> pos_{0, 0, 0};
  bool have_pos_ = false, have_scan_ = false, have_odom_ = false, map_dirty_ = false, path_dirty_ = false;
  rclcpp::Subscription<PointCloud2>::SharedPtr sub_cloud_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Publisher<PointCloud2>::SharedPtr pub_map_, pub_scan_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LightProducts>();
  rclcpp::spin(node);
  node->save_files();                  // final save after Ctrl-C / SIGTERM
  rclcpp::shutdown();
  return 0;
}
