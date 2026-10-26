// Lidar "teach & hold" localizer: registers each scan against a reference cloud captured at the target
// pose and publishes the base_link pose in the treadmill frame (see registration.hpp).
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <fstream>
#include <mutex>
#include <optional>
#include <random>
#include <sstream>

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "erdem_treadmill_estimator/registration.hpp"
#include "erdem_treadmill_msgs/msg/lidar_pose.hpp"
#include "erdem_treadmill_msgs/msg/treadmill_estimate.hpp"

using erdem::Pose2;
using Clock = std::chrono::steady_clock;

class LidarLocalizer : public rclcpp::Node
{
public:
  LidarLocalizer() : Node("lidar_localizer")
  {
    robot_ns_ = declare_parameter<std::string>("robot_ns", "j100_0000");
    const auto scan_topic = declare_parameter<std::string>("scan_topic", "sensors/lidar3d_0/points");
    const auto imu_topic = declare_parameter<std::string>("imu_topic", "sensors/imu_0/data");
    const auto estimate_topic = declare_parameter<std::string>("estimate_topic", "/treadmill/estimate");
    frame_ = declare_parameter<std::string>("treadmill_frame", "treadmill");
    laser_ = Eigen::Vector3d(
      declare_parameter("laser_x", 0.0), declare_parameter("laser_y", 0.0),
      declare_parameter("laser_z", 0.3445));
    laser_yaw_ = declare_parameter("laser_yaw", 1.57079);
    min_range_ = declare_parameter("min_range", 0.4);
    max_range_ = declare_parameter("max_range", 8.0);
    body_min_ = vec3("body_min", {-0.45, -0.32, -0.5});
    body_max_ = vec3("body_max", {0.45, 0.32, 0.6});
    z_min_ = declare_parameter("z_min", -0.02);
    z_max_ = declare_parameter("z_max", 3.2);
    roi_min_ = vec3("roi_min", {-2.0, -4.0, -1.0});
    roi_max_ = vec3("roi_max", {4.0, 4.0, 4.0});
    source_voxel_ = declare_parameter("source_voxel", 0.08);
    dither_ = declare_parameter("source_dither", false);              // random voxel-grid offset per scan (anti-aliasing), fixed seed
    rng_.seed(static_cast<uint32_t>(declare_parameter("source_dither_seed", 1)));
    ref_voxel_ = declare_parameter("reference_voxel", 0.05);
    knn_ref_ = declare_parameter("reference_knn", 20);
    knn_src_ = declare_parameter("source_knn", 10);
    persist_ = declare_parameter("reference_persistence", 0.5);
    icp_.max_iterations = declare_parameter("icp_max_iterations", 30);
    icp_.corr_dist_start = declare_parameter("icp_corr_dist_start", 0.6);
    icp_.corr_dist_end = declare_parameter("icp_corr_dist_end", 0.25);
    icp_.huber_delta = declare_parameter("huber_delta", 1.0);
    icp_.inlier_dist = declare_parameter("inlier_dist", 0.10);
    cov_scale_ = declare_parameter("cov_scale", 20.0);
    s_floor_ = declare_parameter("chi2_floor", 0.05);
    min_eig_ = declare_parameter("min_eig_per_point", 1.0);
    min_inlier_ratio_ = declare_parameter("min_inlier_ratio", 0.3);
    max_fitness_ = declare_parameter("max_fitness", 0.06);
    min_inliers_ = declare_parameter("min_inliers", 80);
    target_.x = declare_parameter("target_x", 0.0);
    target_.y = declare_parameter("target_y", 0.0);
    target_.yaw = declare_parameter("target_yaw", 0.0);
    capture_scans_ = declare_parameter("capture_scans", 20);
    display_z_ = declare_parameter("base_height", 0.0);   // [m] only shifts the published clouds (RViz) to the treadmill frame on the belt surface
    min_ref_points_ = declare_parameter("min_reference_points", 500);
    // the reference is only taught while the robot stands still relative to the LAB, decided from onboard signals only:
    // registration of every capture scan against the first one (a belt carries a robot whose wheels are still: wheel
    // odometry cannot tell) plus a quiet IMU.  No treadmill / belt data is used.  Net displacement, not summed scan-to-scan
    // motion: the sum integrates registration noise and grows with the number of scans.
    still_trans_ = declare_parameter("still_max_translation", 0.01);    // [m]   max |scan i - first scan| (see estimator.yaml)
    still_yaw_ = declare_parameter("still_max_yaw", 0.005);             // [rad]
    still_gyro_ = declare_parameter("still_max_gyro", 0.05);            // [rad/s] |angular velocity|
    still_acc_ = declare_parameter("still_max_accel_dev", 0.3);         // [m/s^2] | |a| - mean |a| |   // fewer = the scans do not agree (robot or belt moving)
    reference_file_ = expand(declare_parameter<std::string>("reference_file", "~/.ros/treadmill_reference.pcd"));
    auto_capture_delay_ = declare_parameter("auto_capture_delay", -1.0);
    use_est_guess_ = declare_parameter("use_estimate_guess", true);
    imu_tau_ = declare_parameter("gravity_filter_tau", 0.5);
    const bool load_at_start = declare_parameter("load_reference_at_start", false);

    group_scan_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    group_srv_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions so;
    so.callback_group = group_scan_;
    // best-effort matches a real driver; the sim bridge publishes reliable and best-effort loses ~25 % of the
    // 2 MB clouds over fastrtps, so the sim launch sets scan_reliable:=true (see README, Stage 3b)
    const bool scan_reliable = declare_parameter("scan_reliable", false);
    rclcpp::QoS scan_qos = rclcpp::SensorDataQoS().keep_last(2);
    if (scan_reliable) scan_qos.reliable();
    sub_scan_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/" + robot_ns_ + "/" + scan_topic, scan_qos,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {on_scan(m);}, so);
    rclcpp::SubscriptionOptions so2;
    so2.callback_group = group_srv_;
    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
      "/" + robot_ns_ + "/" + imu_topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {on_imu(*m);}, so2);
    sub_est_ = create_subscription<erdem_treadmill_msgs::msg::TreadmillEstimate>(
      estimate_topic, 10,
      [this](erdem_treadmill_msgs::msg::TreadmillEstimate::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l(mtx_);
        est_ = Pose2{m->x, m->y, m->yaw};
        est_valid_ = m->valid;
        est_stamp_ = rclcpp::Time(m->header.stamp, get_clock()->get_clock_type());
      }, so2);
    pub_pose_ = create_publisher<erdem_treadmill_msgs::msg::LidarPose>("/treadmill/lidar_pose", 10);
    pub_ref_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/treadmill/reference_cloud", rclcpp::QoS(1).transient_local());
    pub_src_ = create_publisher<sensor_msgs::msg::PointCloud2>("/treadmill/icp_source", 1);
    srv_capture_ = create_service<std_srvs::srv::Trigger>(
      "~/capture_reference",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {capture_blocking(*res);},
      rmw_qos_profile_services_default, group_srv_);
    srv_load_ = create_service<std_srvs::srv::Trigger>(
      "~/load_reference",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        res->success = load_reference(reference_file_);
        res->message = res->success ? "loaded " + reference_file_ : "failed to load " + reference_file_;
      }, rmw_qos_profile_services_default, group_srv_);
    // node clock (sim time / bag replay / system time); the auto-capture delay is measured on the same clock
    timer_ = create_timer(std::chrono::milliseconds(500), [this]() {auto_capture_tick();}, group_srv_);
    rcl_jump_threshold_t th;
    th.on_clock_change = true;
    th.min_forward.nanoseconds = 500000000;       // +0.5 s
    th.min_backward.nanoseconds = -500000000;     // -0.5 s
    jump_handler_ = get_clock()->create_jump_callback(
      nullptr, [this](const rcl_time_jump_t & j) {on_clock_jump(j);}, th);
    if (load_at_start) load_reference(reference_file_);
    RCLCPP_INFO(get_logger(), "lidar_localizer: scan %s, reference file %s",
      sub_scan_->get_topic_name(), reference_file_.c_str());
  }

private:
  using Vec3 = Eigen::Vector3d;

  Vec3 vec3(const std::string & name, const std::vector<double> & def)
  {
    const auto v = declare_parameter<std::vector<double>>(name, def);
    return Vec3(v[0], v[1], v[2]);
  }
  static std::string expand(const std::string & p)
  {
    if (!p.empty() && p[0] == '~') {
      const char * h = std::getenv("HOME");
      return std::string(h ? h : "") + p.substr(1);
    }
    return p;
  }

  void on_imu(const sensor_msgs::msg::Imu & m)
  {
    const Vec3 a(m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z);
    if (a.norm() < 1.0) return;
    const double t = rclcpp::Time(m.header.stamp).seconds();
    std::lock_guard<std::mutex> l(mtx_);
    if (capturing_) {
      const Vec3 w(m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z);
      imu_max_gyro_ = std::max(imu_max_gyro_, w.norm());
      imu_acc_.push_back(a.norm());
    }
    if (!have_g_) {
      g_ = a;
      have_g_ = true;
    } else {
      const double alpha = std::min(1.0, std::max(0.0, (t - g_t_) / imu_tau_));
      g_ = (1 - alpha) * g_ + alpha * a;
    }
    g_t_ = t;
  }

  // roll/pitch of base_link from the low-passed accelerometer (gravity): R_level = Ry(pitch) Rx(roll)
  Eigen::Matrix3d level_rotation()
  {
    Vec3 a;
    {
      std::lock_guard<std::mutex> l(mtx_);
      if (!have_g_) return Eigen::Matrix3d::Identity();
      a = g_;
    }
    const double roll = std::atan2(a.y(), a.z());
    const double pitch = std::atan2(-a.x(), std::hypot(a.y(), a.z()));
    return (Eigen::AngleAxisd(pitch, Vec3::UnitY()) * Eigen::AngleAxisd(roll, Vec3::UnitX())).toRotationMatrix();
  }

  // laser frame -> crop -> levelled base frame
  std::vector<Vec3> prepare(const sensor_msgs::msg::PointCloud2 & m)
  {
    std::vector<Vec3> out;
    out.reserve(m.width * m.height / 4);
    const Eigen::Matrix3d R_l = Eigen::AngleAxisd(laser_yaw_, Vec3::UnitZ()).toRotationMatrix();
    const Eigen::Matrix3d R_lv = level_rotation();
    sensor_msgs::PointCloud2ConstIterator<float> ix(m, "x"), iy(m, "y"), iz(m, "z");
    for (; ix != ix.end(); ++ix, ++iy, ++iz) {
      if (!std::isfinite(*ix) || !std::isfinite(*iy) || !std::isfinite(*iz)) continue;
      const Vec3 p(*ix, *iy, *iz);
      const double r = p.norm();
      if (r < min_range_ || r > max_range_) continue;
      const Vec3 b = R_l * p + laser_;
      if ((b.array() > body_min_.array()).all() && (b.array() < body_max_.array()).all()) continue;
      const Vec3 lv = R_lv * b;
      if (lv.z() < z_min_ || lv.z() > z_max_) continue;
      out.push_back(lv);
    }
    return out;
  }

  static Vec3 to_tm(const Pose2 & g, const Vec3 & p)
  {
    const double c = std::cos(g.yaw), s = std::sin(g.yaw);
    return Vec3(c * p.x() - s * p.y() + g.x, s * p.x() + c * p.y() + g.y, p.z());
  }

  void on_scan(sensor_msgs::msg::PointCloud2::ConstSharedPtr m)
  {
    const auto t0 = Clock::now();
    auto pts = prepare(*m);
    if (!first_scan_) first_scan_ = now();
    if (capturing_) {
      std::vector<Vec3> tm;
      tm.reserve(pts.size());
      for (const auto & p : pts) {
        const Vec3 q = to_tm(target_, p);
        if ((q.head<2>().array() > roi_min_.head<2>().array()).all() &&
          (q.head<2>().array() < roi_max_.head<2>().array()).all())
          tm.push_back(q);
      }
      check_still(pts);
      builder_->add_scan(tm);
      if (builder_->scans() >= capture_scans_) finish_capture();
      return;
    }
    if (!ref_.ready()) return;
    const Pose2 guess = initial_guess();
    std::vector<Vec3> roi;
    roi.reserve(pts.size());
    for (const auto & p : pts) {
      const Vec3 q = to_tm(guess, p);
      if ((q.array() > roi_min_.array()).all() && (q.array() < roi_max_.array()).all()) roi.push_back(p);
    }
    Vec3 off = Vec3::Zero();
    if (dither_) {
      std::uniform_real_distribution<double> u(0.0, source_voxel_);
      off = Vec3(u(rng_), u(rng_), u(rng_));
    }
    auto src = erdem::make_source(roi, source_voxel_, knn_src_, off);
    const auto t1 = Clock::now();
    auto res = erdem::register_3dof(*src, ref_, guess, icp_);
    const auto t2 = Clock::now();
    publish(*m, res, src, std::chrono::duration<double, std::milli>(t2 - t1).count(), t0);
    last_pose_ = res.pose;
    have_last_ = res.converged && res.inlier_ratio > min_inlier_ratio_;
    (void)t1;
  }

  Pose2 initial_guess()
  {
    {
      std::lock_guard<std::mutex> l(mtx_);
      // message stamp vs node clock (same time base; wall time is only used for the processing-time statistics)
      const double age = (now() - est_stamp_).seconds();
      if (use_est_guess_ && est_valid_ && age >= 0.0 && age < 0.5) return est_;
    }
    return have_last_ ? last_pose_ : target_;
  }

  void publish(
    const sensor_msgs::msg::PointCloud2 & scan, const erdem::IcpResult & r,
    const std::shared_ptr<erdem::Cloud> & src, double proc_ms, Clock::time_point t_receive)
  {
    erdem_treadmill_msgs::msg::LidarPose o;
    o.header.stamp = scan.header.stamp;
    o.header.frame_id = frame_;
    o.x = r.pose.x;
    o.y = r.pose.y;
    o.yaw = r.pose.yaw;
    const double N = std::max<size_t>(1, r.num_inliers);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(r.hessian);
    const Eigen::Vector3d lam = es.eigenvalues();
    const Eigen::Matrix3d V = es.eigenvectors();
    const double s = std::max(r.mean_chi2, s_floor_) * cov_scale_;
    Eigen::Vector3d var;
    for (int i = 0; i < 3; i++) var(i) = s / std::max(lam(i), min_eig_ * N);
    const Eigen::Matrix3d cov = V * var.asDiagonal() * V.transpose();
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) o.covariance[3 * i + j] = cov(i, j);
      o.eigenvalues[i] = lam(i) / N;
      for (int j = 0; j < 3; j++) o.eigenvectors[3 * i + j] = V(j, i);
    }
    o.fitness = r.fitness;
    o.inlier_ratio = r.inlier_ratio;
    o.num_source = r.num_source;
    o.num_inliers = r.num_inliers;
    o.iterations = r.iterations;
    o.processing_ms = proc_ms;
    o.converged = r.converged;
    o.valid = r.converged && r.inlier_ratio >= min_inlier_ratio_ && r.fitness <= max_fitness_ &&
      r.num_inliers >= static_cast<size_t>(min_inliers_);
    o.latency_ms = std::chrono::duration<double, std::milli>(Clock::now() - t_receive).count();
    pub_pose_->publish(o);
    if (pub_src_->get_subscription_count() > 0) {
      std::vector<Vec3> pts;
      for (size_t i = 0; i < src->size(); i++) pts.push_back(to_tm(r.pose, src->point(i).head<3>()));
      pub_src_->publish(cloud_msg(pts, scan.header.stamp));
    }
  }

  sensor_msgs::msg::PointCloud2 cloud_msg(const std::vector<Vec3> & pts, const builtin_interfaces::msg::Time & t)
  {
    sensor_msgs::msg::PointCloud2 m;
    m.header.stamp = t;
    m.header.frame_id = frame_;
    sensor_msgs::PointCloud2Modifier mod(m);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(pts.size());
    sensor_msgs::PointCloud2Iterator<float> x(m, "x"), y(m, "y"), z(m, "z");
    for (const auto & p : pts) {
      *x = p.x(); *y = p.y(); *z = p.z() + display_z_;
      ++x; ++y; ++z;
    }
    return m;
  }

  // ---- reference capture / storage
  // Motion during the capture: every capture scan registered against the FIRST capture scan (base_link-levelled frame),
  // warm-started from the previous scan's result so a belt-carried robot (>= 28 mm per scan) is tracked; still_max_* is
  // the largest net displacement (translation, yaw) from the first scan.
  void check_still(const std::vector<Vec3> & pts)
  {
    auto src = erdem::make_source(pts, 0.05, knn_src_, Vec3::Zero());
    if (!still_ref_.ready()) {
      still_ref_.cloud = src;
      still_ref_.tree = std::make_shared<erdem::Tree>(src);
      return;
    }
    const auto r = erdem::register_3dof(*src, still_ref_, still_cum_, icp_);
    if (!r.converged) {
      still_failed_++;
      return;
    }
    still_cum_ = r.pose;
    still_max_t_ = std::max(still_max_t_, std::hypot(r.pose.x, r.pose.y));
    still_max_yaw_ = std::max(still_max_yaw_, std::abs(r.pose.yaw));
  }

  // empty = the robot stood still during the capture, otherwise why not
  std::string still_violation()
  {
    char buf[300];
    if (still_failed_ > capture_scans_ / 4) {
      std::snprintf(buf, sizeof buf, "scan-to-scan registration failed on %d capture scans (robot moving relative to "
        "the lab?; motion seen on the others: %.0f mm)", still_failed_, 1e3 * still_max_t_);
      return buf;
    }
    if (still_max_t_ > still_trans_ || still_max_yaw_ > still_yaw_) {
      std::snprintf(buf, sizeof buf, "robot moved relative to the lab during the capture (lidar: %.1f mm, %.2f deg; "
        "limits %.1f mm, %.2f deg)", 1e3 * still_max_t_, still_max_yaw_ * 180.0 / M_PI, 1e3 * still_trans_,
        still_yaw_ * 180.0 / M_PI);
      return buf;
    }
    std::lock_guard<std::mutex> l(mtx_);
    double mean = 0.0, dev = 0.0;
    for (double v : imu_acc_) mean += v;
    if (!imu_acc_.empty()) mean /= imu_acc_.size();
    for (double v : imu_acc_) dev = std::max(dev, std::abs(v - mean));
    if (imu_max_gyro_ > still_gyro_ || dev > still_acc_) {
      std::snprintf(buf, sizeof buf, "IMU not quiet during the capture (gyro %.3f rad/s, accel deviation %.2f m/s^2; "
        "limits %.3f, %.2f)", imu_max_gyro_, dev, still_gyro_, still_acc_);
      return buf;
    }
    return "";
  }

  void reject_capture(const std::string & why)
  {
    RCLCPP_ERROR(get_logger(), "reference rejected: %s. Previous reference kept.", why.c_str());
    capturing_ = false;
    auto_done_ = false;          // an automatic capture tries again
    {
      std::lock_guard<std::mutex> l(cv_mtx_);
      capture_ok_ = false;
      capture_msg_ = "reference rejected: " + why + "; previous reference kept";
      done_ = true;
    }
    cv_.notify_all();
  }

  void start_capture()
  {
    still_ref_ = erdem::Reference();
    still_max_t_ = still_max_yaw_ = 0.0;
    still_cum_ = erdem::Pose2{};
    still_failed_ = 0;
    {
      std::lock_guard<std::mutex> l(mtx_);
      imu_max_gyro_ = 0.0;
      imu_acc_.clear();
    }
    builder_ = std::make_unique<erdem::ReferenceBuilder>(ref_voxel_);
    done_ = false;
    capturing_ = true;
    RCLCPP_INFO(get_logger(), "capturing reference: %d scans at target (%.3f, %.3f, %.3f rad)",
      capture_scans_, target_.x, target_.y, target_.yaw);
  }

  void finish_capture()
  {
    auto pts = builder_->build(persist_);
    const std::string still = still_violation();
    if (!still.empty()) {
      reject_capture(still);
      return;
    }
    if (static_cast<int>(pts.size()) < min_ref_points_) {
      // scans of a moving robot do not agree: keep the previous reference
      reject_capture("only " + std::to_string(pts.size()) + " points (minimum " + std::to_string(min_ref_points_) +
        "): the capture scans do not agree");
      return;
    }
    ref_ = erdem::make_reference(pts, knn_ref_);
    save_reference(pts);
    pub_ref_->publish(cloud_msg(pts, now()));
    have_last_ = false;
    capturing_ = false;
    char buf[300];
    std::snprintf(buf, sizeof buf, "reference captured: %zu points (voxel %.2f m, kept voxels seen in >= %.0f%% of %d scans); "
      "still: lidar %.1f mm / %.2f deg (limits %.1f mm / %.2f deg), gyro max %.3f rad/s",
      pts.size(), ref_voxel_, 100 * persist_, builder_->scans(), 1e3 * still_max_t_, still_max_yaw_ * 180.0 / M_PI,
      1e3 * still_trans_, still_yaw_ * 180.0 / M_PI, imu_max_gyro_);
    RCLCPP_INFO(get_logger(), "%s", buf);
    {
      std::lock_guard<std::mutex> l(cv_mtx_);
      capture_msg_ = std::string(buf) + "; saved to " + reference_file_;
      capture_ok_ = true;
      done_ = true;
    }
    cv_.notify_all();
  }

  void capture_blocking(std_srvs::srv::Trigger::Response & res)
  {
    start_capture();
    std::unique_lock<std::mutex> l(cv_mtx_);
    if (!cv_.wait_for(l, std::chrono::seconds(120), [this] {return done_;})) {
      capturing_ = false;
      res.success = false;
      res.message = "timeout: no scans received";
      return;
    }
    res.success = capture_ok_;
    res.message = capture_msg_;
  }

  // Clock jump: a held estimate stamp is meaningless afterwards.  Backward: also restart the auto-capture delay.
  void on_clock_jump(const rcl_time_jump_t & j)
  {
    const double delta = 1e-9 * static_cast<double>(j.delta.nanoseconds);
    if (j.clock_change != RCL_ROS_TIME_NO_CHANGE) return;      // time source switched
    {
      std::lock_guard<std::mutex> l(mtx_);
      est_valid_ = false;
    }
    if (delta < 0.0 && !auto_done_) first_scan_.reset();
    RCLCPP_WARN(get_logger(), "clock jumped %s by %.3f s: estimate guess dropped", delta < 0 ? "back" : "forward", std::abs(delta));
  }

  void auto_capture_tick()
  {
    if (auto_capture_delay_ < 0 || auto_done_ || capturing_ || !first_scan_) return;
    if ((now() - *first_scan_).seconds() >= auto_capture_delay_) {
      auto_done_ = true;
      start_capture();
    }
  }

  void save_reference(const std::vector<Vec3> & pts)
  {
    std::ofstream f(reference_file_);
    if (!f) {
      RCLCPP_WARN(get_logger(), "cannot write %s", reference_file_.c_str());
      return;
    }
    f << "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
      << "WIDTH " << pts.size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << pts.size() << "\nDATA ascii\n";
    for (const auto & p : pts) f << p.x() << " " << p.y() << " " << p.z() << "\n";
  }

  bool load_reference(const std::string & path)
  {
    std::ifstream f(path);
    if (!f) return false;
    std::string line;
    std::vector<Vec3> pts;
    bool data = false;
    while (std::getline(f, line)) {
      if (!data) {
        data = line.rfind("DATA", 0) == 0;
        continue;
      }
      std::istringstream ss(line);
      double x, y, z;
      if (ss >> x >> y >> z) pts.emplace_back(x, y, z);
    }
    if (pts.size() < 10) return false;
    ref_ = erdem::make_reference(pts, knn_ref_);
    have_last_ = false;
    pub_ref_->publish(cloud_msg(pts, now()));
    RCLCPP_INFO(get_logger(), "reference loaded from %s: %zu points", path.c_str(), pts.size());
    return true;
  }

  std::string robot_ns_, frame_, reference_file_;
  Vec3 laser_, body_min_, body_max_, roi_min_, roi_max_;
  double laser_yaw_, min_range_, max_range_, z_min_, z_max_, source_voxel_, ref_voxel_, persist_;
  double cov_scale_, s_floor_, min_eig_, min_inlier_ratio_, max_fitness_, imu_tau_, auto_capture_delay_;
  int knn_ref_, knn_src_, capture_scans_, min_inliers_;
  bool use_est_guess_, dither_ = false;
  std::mt19937 rng_;
  erdem::IcpParams icp_;
  Pose2 target_, last_pose_, est_;
  bool have_last_ = false, est_valid_ = false, have_g_ = false;
  rclcpp::Time est_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::JumpHandler::SharedPtr jump_handler_;
  Vec3 g_ = Vec3(0, 0, 9.81);
  double g_t_ = 0;
  std::mutex mtx_, cv_mtx_;
  std::condition_variable cv_;
  bool done_ = false, auto_done_ = false, capture_ok_ = false;
  int min_ref_points_ = 500;
  double display_z_ = 0.0;
  double still_trans_, still_yaw_, still_gyro_, still_acc_;
  erdem::Reference still_ref_;
  erdem::Pose2 still_cum_;
  double still_max_t_ = 0.0, still_max_yaw_ = 0.0, imu_max_gyro_ = 0.0;
  int still_failed_ = 0;
  std::vector<double> imu_acc_;
  std::string capture_msg_;
  std::atomic<bool> capturing_{false};
  std::optional<rclcpp::Time> first_scan_;
  std::unique_ptr<erdem::ReferenceBuilder> builder_;
  erdem::Reference ref_;
  rclcpp::CallbackGroup::SharedPtr group_scan_, group_srv_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_scan_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<erdem_treadmill_msgs::msg::TreadmillEstimate>::SharedPtr sub_est_;
  rclcpp::Publisher<erdem_treadmill_msgs::msg::LidarPose>::SharedPtr pub_pose_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_ref_, pub_src_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_capture_, srv_load_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LidarLocalizer>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
